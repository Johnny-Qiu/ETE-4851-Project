"""LiDAR grass-noise filter (2026-12-11, Johnny): keep clumps, drop sporadic dots. Pure Python, no ROS.

On sloped grass the scan plane grazes the ground and returns scattered dots: single beams or short broken runs
with big range jumps between neighbours, often along a loose "line" (the ground ring), that blink in and out
from scan to scan. Real objects (robots, posts, blocks, people, walls) give a run of consecutive beams with smooth
ranges that is there again in the next scan.

Per scan, in beam order (the 360 deg scan wraps around):
1. segment: neighbouring valid returns join one segment while at most `max_gap_beams` beams are missing between
   them and the range step is <= jump_abs_m + jump_rel * range.
2. clump test: a segment is a clump when it has >= need(r) points and fills >= min_fill of the beams it spans.
   need(r) = the points an object `min_width_m` wide gives at range r, clamped to [min_points_far, min_points].
3. persistence (`persist`): a clump smaller than `keep_points` must overlap (beams within persist_beams, range within
   persist_tol_m + persist_tol_rel * r) a clump of the previous scan; big clumps (walls, long curves) always stay.
   Give filter() the car's heading (`yaw`, any fixed frame, e.g. odom) and the previous clumps are first shifted by
   the car's turn since then, so a real object does not "blink" just because the car turned. `beam_sign` = +1 for an
   upside-down LiDAR (roll 180 deg: a left turn moves objects to higher beam angles), -1 for an upright one.
   Note (J36c/J30 bags 12-10): with the car still, the grass ring is NOT sporadic (smooth 2-27 point runs at
   4-7 m, same place every scan); it only blinks while the car moves. This filter cannot tell a still ring from an
   object; tracking.GroundRing (tracker ground cut) removes the ring by its cone shape.
4. ground ring with the IMU (`ground_cut`, 2026-12-11): the upside-down LiDAR's scan is a cone tilted with the car,
   meeting the grass in a ring 3-6 m out. Each scan, tracking.GroundRing's fit gives the beam down-angle
   d(b) = c + p cos b + q sin b (b = bearing in base_link, p = nose down, q = left side down). The car's own tilt
   from the IMU (roll/pitch, /imu/tilt) is split off: the rest (mount + terrain) is smoothed over scans, the IMU part
   is added back at once, so a bump moves the predicted ring in the same scan. Returns at or beyond the ground range
   h / tan d(b) minus ring_margin_m + ring_margin_rel * range are grass: removed.
5. near_keep_m: nothing nearer than this is ever removed by any rule (the U posts / bricks stay at full detail).
Everything else that fails is removed (range set to inf, i.e. "no return"). enabled=False passes the scan unchanged.
"""
import math

from .tracking import GroundRing

DEFAULTS = dict(
    enabled=True,
    max_gap_beams=1,        # missing beams allowed inside one segment (one dropped beam on a dark object)
    jump_abs_m=0.12,        # range step between neighbours that still counts as the same surface ...
    jump_rel=0.04,          # ... plus this fraction of the range
    min_points=5,           # clump size near the car ...
    min_points_far=2,       # ... and far away (an Evader 0.3 m wide at 10 m is ~3 beams)
    min_width_m=0.12,       # smallest object to keep; sets need(r) between the two limits above
    min_fill=0.75,          # valid returns / beams spanned (sparse "dotted lines" fail)
    keep_points=12,         # clumps this big skip the persistence test
    persist=True,
    persist_beams=6,        # how far (beams) a clump may shift between scans and still be "the same"
    persist_tol_m=0.25,
    persist_tol_rel=0.03,
    beam_sign=1,            # +1 upside-down LiDAR (this car), -1 upright
    near_keep_m=3.0,        # never remove anything nearer (posts, bricks, a robot next to us)
    ground_cut=True,        # IMU-aided ground ring cut (step 4)
    height_m=0.163,         # scan plane height above the grass (lidar_mount.json z_m)
    ring_margin_m=0.3,      # remove returns beyond (ground range - margin - rel * ground range)
    ring_margin_rel=0.18,   # 0.10 left grass bumps 5.6-5.9 m out green (field check 12-11: 5 -> 1 blob at 0.18; box at 5 m 100 -> 72 %)
    ring_smooth=0.3,        # smoothing of the mount+terrain part of the fit per scan (IMU part is instant)
    min_tilt_deg=0.4,       # bearings whose beam points down less than this never meet the grass: untouched
    imu_tilt=True,          # use /imu/tilt (roll/pitch) for the fast part
    # Lift test 2026-12-11 (concrete, 2.5 cm under both wheels of a side): the BNO055 sits turned 90 deg on the car.
    # Left wheels up: P 3.9 -> 11.8, R unchanged, LiDAR fit left-down 0.99 -> -2.46. Front wheels up: R 0.3 -> 7.1,
    # P unchanged, LiDAR fit nose-down -0.25 -> -3.07. So nose down = -R, left side down = -P.
    imu_swap=True,          # True: nose down from R, left down from P (this car); False: nose from P, left from R
    imu_pitch_sign=-1.0,    # nose down = imu_pitch_sign * (R if imu_swap else P), deg
    imu_roll_sign=-1.0,     # left side down = imu_roll_sign * (P if imu_swap else R), deg
)


def _segments(ranges, rmin, rmax, max_gap, jump_abs, jump_rel):
    """[(first_beam, last_beam, [beam indices])] in beam order; the last segment is joined to the first across the
    wrap when they connect (360 deg scans)."""
    n = len(ranges)
    valid = [i for i, r in enumerate(ranges) if math.isfinite(r) and rmin < r < rmax]
    segs = []
    for i in valid:
        if segs:
            last = segs[-1][-1]
            r0, r1 = ranges[last], ranges[i]
            if i - last - 1 <= max_gap and abs(r1 - r0) <= jump_abs + jump_rel * max(r0, r1):
                segs[-1].append(i)
                continue
        segs.append([i])
    if len(segs) > 1:
        a, b = segs[0], segs[-1]
        gap = a[0] + n - b[-1] - 1
        r0, r1 = ranges[b[-1]], ranges[a[0]]
        if gap <= max_gap and abs(r1 - r0) <= jump_abs + jump_rel * max(r0, r1):
            segs[0] = b + a
            segs.pop()
    return segs


class ScanFilter:
    def __init__(self, **params):
        self.p = dict(DEFAULTS)
        self.set(**params)
        self.prev = []           # previous scan's clumps: (first, last, mean range) with first/last unwrapped
        self.prev_yaw = None
        self.n = 0
        self.ring = GroundRing(height_m=self.p['height_m'])
        self.ground = None       # smoothed (c, p, q) rad with the IMU tilt taken out (mount + terrain)
        self.last_fit = None     # this scan's raw fit (c, p, q) rad or None
        self.last_ring = None    # (c, p, q) rad used for the cut this scan

    def set(self, **params):
        bad = set(params) - set(DEFAULTS)
        if bad:
            raise KeyError(f'unknown scan filter parameter(s): {sorted(bad)}')
        self.p.update(params)
        if hasattr(self, 'ring'):
            self.ring.h = self.p['height_m']

    def imu_part(self, tilt):
        """(roll_deg, pitch_deg) from the IMU -> (0, nose down, left down) in rad; zeros without IMU."""
        if tilt is None or not self.p['imu_tilt']:
            return (0., 0., 0.)
        roll, pitch = tilt
        if self.p['imu_swap']:
            roll, pitch = pitch, roll
        return (0., math.radians(self.p['imu_pitch_sign'] * pitch), math.radians(self.p['imu_roll_sign'] * roll))

    def ground_keep(self, bearings, ranges, tilt):
        """Step 4: bools per return (False = grass). bearings in base_link, rad."""
        p = self.p
        fit_b = [b for b, r in zip(bearings, ranges) if math.isfinite(r)]
        fit_r = [r for r in ranges if math.isfinite(r)]
        fit = self.ring.fit(fit_b, fit_r)
        imu = self.imu_part(tilt)
        self.last_fit = fit
        if fit is not None:
            g = tuple(f - i for f, i in zip(fit, imu))
            self.ground = g if self.ground is None else tuple(a + p['ring_smooth'] * (b - a) for a, b in zip(self.ground, g))
        if self.ground is None:
            self.last_ring = None
            return [True] * len(ranges)
        c, pp, q = (g + i for g, i in zip(self.ground, imu))
        self.last_ring = (c, pp, q)
        tilt_min = math.radians(p['min_tilt_deg'])
        out = []
        for b, r in zip(bearings, ranges):
            d = c + pp * math.cos(b) + q * math.sin(b)
            if d <= tilt_min or not math.isfinite(r):
                out.append(True)
                continue
            ground = p['height_m'] / math.tan(d)
            out.append(r < ground - p['ring_margin_m'] - p['ring_margin_rel'] * ground)
        return out

    def ring_deg(self):
        """(cone down, nose down, left down) of the ring used last scan, degrees, or None."""
        return None if self.last_ring is None else tuple(round(math.degrees(v), 2) for v in self.last_ring)

    def need(self, r, inc):
        p = self.p
        want = math.ceil(p['min_width_m'] / max(r * inc, 1e-6))
        return int(max(p['min_points_far'], min(p['min_points'], want)))

    def _persists(self, first, last, r, n, turn):
        p = self.p
        tol = p['persist_tol_m'] + p['persist_tol_rel'] * r
        for f, l, pr in self.prev:
            for shift in (turn, turn - n, turn + n):     # the car's turn, and across the wrap
                if f + shift - p['persist_beams'] <= last and first <= l + shift + p['persist_beams'] and abs(pr - r) <= tol:
                    return True
        return False

    def filter(self, ranges, angle_increment, range_min=0.0, range_max=float('inf'), yaw=None, bearings=None, tilt=None):
        """ranges -> (filtered list, stats dict). Removed returns become inf. yaw = car heading (rad) or None.
        bearings = each beam's bearing in base_link (rad; needed for the ground cut, else it is skipped);
        tilt = (roll_deg, pitch_deg) from the IMU or None."""
        p = self.p
        ranges = list(ranges)
        n = len(ranges)
        if not p['enabled'] or n == 0:
            return ranges, dict(raw=n, kept=n, removed=0, segments=0, clumps=0, dropped_flicker=0, ground_removed=0)
        inc = abs(angle_increment) or 2 * math.pi / n
        turn = 0
        if yaw is not None and self.prev_yaw is not None:
            d = math.atan2(math.sin(yaw - self.prev_yaw), math.cos(yaw - self.prev_yaw))
            turn = int(round(p['beam_sign'] * d / inc))
        self.prev_yaw = yaw
        segs = _segments(ranges, range_min, range_max, p['max_gap_beams'], p['jump_abs_m'], p['jump_rel'])
        keep, clumps, flicker = set(), [], 0
        self.last_dropped = []   # (first beam, last beam, mean range, points) of clumps dropped as flicker
        for s in segs:
            first, last = s[0], s[-1]
            if last < first:              # wrapped segment: unwrap so last > first
                last += n
            span = last - first + 1
            r = sum(ranges[i] for i in s) / len(s)
            if len(s) < self.need(r, inc) or len(s) / span < p['min_fill']:
                continue
            clumps.append((first, last, r))
            if p['persist'] and len(s) < p['keep_points'] and not self._persists(first, last, r, n, turn):
                flicker += 1
                self.last_dropped.append((first, last, r, len(s)))
                continue
            keep.update(s)
        self.prev = clumps
        self.n += 1
        ground_removed = 0
        if p['ground_cut'] and bearings is not None and len(bearings) == n:
            valid = [r if math.isfinite(r) and range_min < r < range_max else float('inf') for r in ranges]
            gk = self.ground_keep(bearings, valid, tilt)
            for i in list(keep):
                if not gk[i]:
                    keep.discard(i)
                    ground_removed += 1
        near = p['near_keep_m']
        if near > 0:
            keep.update(i for i, r in enumerate(ranges) if math.isfinite(r) and range_min < r < min(near, range_max))
        raw = sum(1 for r in ranges if math.isfinite(r) and range_min < r < range_max)
        out = [r if i in keep else float('inf') for i, r in enumerate(ranges)]
        return out, dict(raw=raw, kept=len(keep), removed=raw - len(keep), segments=len(segs), clumps=len(clumps),
                         dropped_flicker=flicker, ground_removed=ground_removed)
