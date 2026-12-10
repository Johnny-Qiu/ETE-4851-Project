"""Fast LiDAR safety reflex: the highest forward speed that can still stop before the nearest obstacle in the
driving corridor. Runs on every scan (10 Hz) inside the base node, independent of Nav2. Pure Python.

Stopping model = measured coast-to-stop after throttle release (J7), interpolated by speed, plus the reaction
distance (latency x speed) and a margin. Only the forward direction is covered: the LiDAR is used for the
front only (INTERFACES.md), so reverse gets a fixed speed cap instead.

Creep (2026-12-09, Event 4): the stop margin (0.10 m) is larger than the Trader's beep window (back wall 0.03-0.07 m
from the bumper), so with the reflex on no dock could finish. creep_mps > 0 lets a slow forward request
(0 < v <= creep_mps) through while anything is more than creep_min_m ahead. 0 (the default) = the old behaviour.
"""
import math

from .drive_model import interp

# J7 coast-to-stop (speed m/s, distance m), 2026-11-30/12-01.
STOP_TABLES = {
    'pavement': [(0.0, 0.0), (0.39, 0.06), (0.83, 0.14), (1.26, 0.25), (1.67, 0.37)],
    'grass': [(0.0, 0.0), (0.72, 0.13), (1.51, 0.23)],
}


def to_base(mount, r, angle):
    """Same maths as johnny/lidar_mount.py and the static TF: p_base = t + Rz(yaw) Rx(roll) p_laser."""
    lx, ly = r * math.cos(angle), r * math.sin(angle)
    if mount['roll']:
        ly = -ly
    c, s = math.cos(mount['yaw']), math.sin(mount['yaw'])
    return mount['x'] + c * lx - s * ly, mount['y'] + s * lx + c * ly


class SafetyReflex:
    def __init__(self, mount, surface='pavement', front_x=0.17, half_width=0.17, margin=0.10,
                 latency_s=0.25, reverse_cap=0.4, stale_s=0.3, max_range=12.0, creep_mps=0.0, creep_min_m=0.02):
        """front_x: base_link -> front bumper (m). half_width: half the car width + side clearance.
        latency_s: scan age + processing + one 40 ms command + steering/drive response (J6 unmeasured).
        creep_mps: forward requests up to this speed pass while the corridor is clear beyond creep_min_m
        (Event 4 docking: 0.10; 0 = off)."""
        self.creep_mps, self.creep_min_m = creep_mps, creep_min_m
        self.mount = mount
        self.stop_table = STOP_TABLES[surface]
        self.front_x, self.half_width, self.margin = front_x, half_width, margin
        self.latency, self.reverse_cap, self.stale_s, self.max_range = latency_s, reverse_cap, stale_s, max_range
        self.clear_distance = math.inf  # free distance ahead of the bumper in the corridor
        self.scan_time = None
        self.points = []                # last scan in base_link (x, y)
        self.beta = 0.0                 # direction of travel the corridor is checked along (crab)

    def required_distance(self, v):
        v = abs(v)
        return v * self.latency + interp(self.stop_table, v) * (1 if v <= self.stop_table[-1][0] else
                                                                 (v / self.stop_table[-1][0]) ** 2) + self.margin

    def update_scan(self, t, ranges, angle_min, increment, range_min=0.05):
        pts = []
        for i, r in enumerate(ranges):
            if not math.isfinite(r) or r < range_min or r > self.max_range:
                continue
            pts.append(to_base(self.mount, r, angle_min + i * increment))
        self.points = pts
        self.clear_distance = self.clear_along(self.beta)
        self.scan_time = t
        return self.clear_distance

    def clear_along(self, beta):
        """Free distance ahead of the bumper in the corridor along the direction of travel beta (rad off the
        heading, + left; crab). beta = 0: the straight corridor. Else the obstacle points are turned into the travel
        frame and the car's box seen from that direction: front = front_x cos + half_width sin, half width =
        half_width cos + front_x sin (crab at the 15.8 deg lock: 0.21 m / 0.21 m)."""
        if beta == 0:
            front, half, c, s = self.front_x, self.half_width, 1.0, 0.0
        else:
            c, s = math.cos(beta), math.sin(beta)
            front = self.front_x * c + self.half_width * abs(s)
            half = self.half_width * c + self.front_x * abs(s)
        best = math.inf
        for x, y in self.points:
            xr, yr = x * c + y * s, -x * s + y * c
            if xr > front and abs(yr) <= half:
                best = min(best, xr - front)
        return best

    def speed_limit(self, t, v_cmd, beta=0.0):
        """Largest allowed |v| in the commanded direction (m/s). Forward: from the scan; a missing or
        stale scan allows nothing. Reverse: fixed cap (no rear coverage). beta: crab travel direction (rad); the
        limit then applies to the path speed."""
        if beta != self.beta:
            self.beta = beta
            self.clear_distance = self.clear_along(beta)
        if v_cmd < 0:
            return self.reverse_cap
        if self.scan_time is None or t - self.scan_time > self.stale_s:
            return 0.0
        d = self.clear_distance
        creep = min(v_cmd, self.creep_mps) if self.creep_mps > 0 and v_cmd <= self.creep_mps and d > self.creep_min_m else 0.0
        if d <= self.margin:
            return creep
        lo, hi = 0.0, 3.0
        if self.required_distance(hi) <= d:
            return hi
        if creep and self.required_distance(creep) > d:
            return creep
        for _ in range(40):  # required_distance is increasing in v
            mid = (lo + hi) / 2
            if self.required_distance(mid) <= d:
                lo = mid
            else:
                hi = mid
        return lo
