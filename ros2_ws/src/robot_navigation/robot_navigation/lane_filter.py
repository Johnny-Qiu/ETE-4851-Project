"""Event 2 lane filter: where the car is across the lane, from wheels + IMU + both cameras (no ROS).

Lane frame: uphill along the lane, y + = car LEFT of the lane centre (facing uphill). State [y, b]: b is the lane
direction in the IMU yaw frame, so the car's angle to the lane is psi = wrap(yaw - b) (+ = CCW, ROS yaw).
Wheels + IMU predict (y += v sin(psi) dt); each valid camera frame corrects. Wheels and IMU cannot see sideways
crab, so the y variance grows with distance travelled until a camera frame arrives.
Design: docs/superpowers/specs/2026-12-08-race-lane-filter-design.md.
"""

import math


LANE_WIDTH_M = 1.524      # Event 2 lane (robot_perception.lane.LANE_WIDTH_M, race_geometry)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def to_lane_frame(camera, offset_m, heading_rad):
    """Detector output (+ = car left / pointing left as THAT camera faces) -> lane frame (y at the lens, psi).
    The rear camera faces backward: its left is the car's right, so the offset flips; turning the car CCW turns
    the rear view toward its own left too, so the heading keeps its sign."""
    if camera == 'rear':
        return -offset_m, heading_rad
    return offset_m, heading_rad


class LaneFilter:
    """Extended Kalman filter on [y, b]. Process noise: sigma_crab^2 per metre travelled on y (unseen sideways
    drift) and gyro_drift_rad_s^2 per second on b. Camera R from confidence. Frames whose normalised innovation
    exceeds gate_chi2 are rejected. Re-lock (no lock-in on a wrong estimate): reacquire_n consecutive rejected frames
    within reacquire_window_s, from BOTH cameras, agreeing to reacquire_spread_m, reset the estimate. One camera
    alone never re-locks: a camera on a neighbouring seam gives consistent wrong readings (night J23, sim seed 4).
    Any accepted frame clears the run. After long coasting the y variance is large, so good frames pass the gate
    normally; re-lock only covers an overconfident wrong estimate.

    Lane-width unwrap (2026-12-08 C5 sim): a camera that sees the NEIGHBOURING lane reports our offset +- one lane
    width. While sigma_y < lane_width / 4, each measurement is first moved by whole lane widths to the value nearest
    the estimate (wheels + IMU cannot drift half a lane between frames), so neighbour-lane frames correct the
    estimate instead of being rejected, and a re-lock can never jump to the next lane (native sim: 4 re-locks
    landed exactly one lane off). The heading measurement is the same for every lane, so it needs no unwrap."""

    # 2026-12-10 J32 daylight (race_20261210_151034): after a 2 s front dropout the filter was so sure (sigma_y
    # 0.02-0.05 m) that it rejected 110+ frames from BOTH cameras (car really 0.3-0.5 m left) and never re-locked
    # (spread 0.10 m too tight for real frames). Process noise now matches the FW10 gyro-only IMU and the ramp.
    def __init__(self, sigma_crab=.08, gyro_drift_rad_s=math.radians(.3), gate_chi2=11.8, reacquire_n=5,
                 reacquire_window_s=1.5, reacquire_spread_m=.25, lane_width_m=LANE_WIDTH_M):
        self.lane_width = lane_width_m
        self.sigma_crab, self.gyro_drift = sigma_crab, gyro_drift_rad_s
        self.gate, self.reacquire_n = gate_chi2, reacquire_n
        self.reacquire_window_s, self.reacquire_spread_m = reacquire_window_s, reacquire_spread_m
        self.started = False
        self.y = self.b = 0.
        self.P = [[0., 0.], [0., 0.]]
        self.accepted = self.rejected = self.reacquired = self.unwrapped = 0
        self.gated = []          # (stamp, y_base, b_meas, camera) of consecutive rejected frames

    def start(self, yaw, y0=None, psi0=None):
        self.y = 0. if y0 is None else y0
        self.b = wrap(yaw - (psi0 or 0.))
        self.P = [[(.3 if y0 is None else .1) ** 2, 0.], [0., math.radians(3.) ** 2]]
        self.gated = []
        self.started = True

    @property
    def sigma_y(self):
        return math.sqrt(max(self.P[0][0], 0.))

    def psi(self, yaw):
        return wrap(yaw - self.b)

    def predict(self, v, yaw, dt):
        if not self.started or dt <= 0:
            return
        psi = self.psi(yaw)
        self.y += v * math.sin(psi) * dt
        f = -v * math.cos(psi) * dt          # dy/db
        p = self.P
        p00 = p[0][0] + 2 * f * p[0][1] + f * f * p[1][1]
        p01 = p[0][1] + f * p[1][1]
        self.P = [[p00 + self.sigma_crab ** 2 * abs(v) * dt, p01],
                  [p01, p[1][1] + self.gyro_drift ** 2 * dt]]

    def update(self, camera, offset_m, heading_rad, confidence, x_cam, yaw, stamp):
        y_cam, psi_m = to_lane_frame(camera, offset_m, heading_rad)
        y_m = y_cam - x_cam * math.sin(psi_m)        # lens -> base_link
        if self.lane_width and self.sigma_y < self.lane_width / 4:
            lanes = round((self.y - y_m) / self.lane_width)
            if lanes:
                y_m += lanes * self.lane_width       # a neighbouring lane's frame, in our lane
                self.unwrapped += 1
        b_m = wrap(yaw - psi_m)
        nu = [y_m - self.y, wrap(b_m - self.b)]
        c = min(max(confidence, 0.), 1.)
        r_y, r_b = (.05 + .10 * (1 - c)) ** 2, math.radians(2. + 4. * (1 - c)) ** 2
        s00, s01, s11 = self.P[0][0] + r_y, self.P[0][1], self.P[1][1] + r_b
        det = s00 * s11 - s01 * s01
        d2 = (nu[0] * nu[0] * s11 - 2 * nu[0] * nu[1] * s01 + nu[1] * nu[1] * s00) / det
        if d2 > self.gate:
            self.rejected += 1
            self.gated = [g for g in self.gated if stamp - g[0] <= self.reacquire_window_s] + [(stamp, y_m, b_m, camera)]
            ys = [g[1] for g in self.gated]
            if (len(self.gated) >= self.reacquire_n and max(ys) - min(ys) <= self.reacquire_spread_m
                    and len({g[3] for g in self.gated}) > 1):
                self.y = sum(ys) / len(ys)
                self.b = math.atan2(sum(math.sin(g[2]) for g in self.gated), sum(math.cos(g[2]) for g in self.gated))
                self.P = [[.1 ** 2, 0.], [0., math.radians(3.) ** 2]]
                self.gated = []
                self.reacquired += 1
                return 'reacquired'
            return 'rejected'
        inv = [[s11 / det, -s01 / det], [-s01 / det, s00 / det]]
        p = self.P
        k = [[p[i][0] * inv[0][j] + p[i][1] * inv[1][j] for j in range(2)] for i in range(2)]   # K = P S^-1
        self.y += k[0][0] * nu[0] + k[0][1] * nu[1]
        self.b = wrap(self.b + k[1][0] * nu[0] + k[1][1] * nu[1])
        self.P = [[p[i][j] - (k[i][0] * p[0][j] + k[i][1] * p[1][j]) for j in range(2)] for i in range(2)]
        self.gated = []
        self.accepted += 1
        return 'accepted'



LOOKAHEAD_PER_MPS = 1.4    # 2026-12-08 night lane runs weaved at 0.9 (real IMU->wheels delay ~0.4-0.6 s); 1.4 stays
                           # calm to 0.6 s in the sim (test_stable_with_long_loop_delay)
KI_CURVATURE = .2          # integral curvature rate per metre of lead-point error, scaled by 1/v^2 so the loop
                           # behaves the same in time at every speed (the pull reaches y through v^2)
MAX_INTEGRAL_AXLE_RAD = math.radians(2.)   # integral may trim at most 2 deg of virtual axle (measured pull ~0.5 deg)


def lookahead(v):
    return max(.65, LOOKAHEAD_PER_MPS * abs(v))


def lane_steer(y, psi, v, wheelbase, integral_k=0., max_axle_rad=math.radians(6.)):
    """Yaw-rate command toward the lane centre, both directions of travel (v signed, - = reversing downhill).

    Error on a lead point L ahead in the direction of travel: e = y + sign(v) L sin(psi); curvature
    k = -2 e / L^2 + integral_k (pure-pursuit form; HeadingRace.steering_trim uses -e/L^2), wz = v k. Reversing,
    the car's left is the travel direction's right; the signed v in wz = v k turns the reversing car back toward
    the centre. Capped at max_axle_rad of virtual 4WS axle angle (|wz| <= |v| 2 tan(cap) / wheelbase); 0 below
    0.05 m/s."""
    if abs(v) < .05:
        return 0.
    look = lookahead(v)
    e = y + math.copysign(look, v) * math.sin(psi)
    wz = v * (-2. * e / look ** 2 + integral_k)
    limit = abs(v) * 2 * math.tan(max_axle_rad) / wheelbase
    return max(-limit, min(limit, wz))


class LaneSteer:
    """lane_steer with an integral on CURVATURE, which cancels a steady steering pull the same way at every speed
    and on both legs (a wheel-angle pull is a curvature offset). Its rate is KI_CURVATURE * e / v^2: a curvature
    reaches the lateral position through v^2, so this keeps the integral's time response independent of speed (a
    per-metre rate destabilised it at full speed with the real loop delay). Frozen below 0.05 m/s (no wind-up at
    the turnaround); clamped to MAX_INTEGRAL_AXLE_RAD of virtual axle angle."""

    def __init__(self, max_axle_rad=math.radians(6.)):
        self.max_axle_rad = max_axle_rad
        self.integral = 0.        # curvature, 1/m

    def reset(self):
        self.integral = 0.

    def step(self, y, psi, v, wheelbase, dt):
        if abs(v) >= .05:
            e = y + math.copysign(lookahead(v), v) * math.sin(psi)
            limit = 2 * math.tan(MAX_INTEGRAL_AXLE_RAD) / wheelbase
            self.integral = max(-limit, min(limit, self.integral - KI_CURVATURE * e * dt / max(v * v, .25)))
        return lane_steer(y, psi, v, wheelbase, self.integral, self.max_axle_rad)
