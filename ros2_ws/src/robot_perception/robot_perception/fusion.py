"""Opponent fusion: LiDAR tracks + camera robot detections -> one opponent estimate (Events 3 & 4). Pure Python.

What each sensor gives (our car):
- LiDAR (robot_perception.tracking): position to a few cm, front 180 deg only, scan plane 0.163 m (6.4 in, lowered 1 in on 2026-12-08). A
  cinder block or U post (both 8 in) hides anything behind it.
- Cameras (johnny/perception YOLO detector), front and rear, 72 deg wide, lens 0.205 m up: bearing to ~0.5 deg; range
  from the box bottom on the ground plane (when the robot's base is in view) or from the box height and the team's
  known robot height (when only its top shows above cover). Range error grows with range squared (~0.09 m per pixel
  row at 3 m). A robot taller than 8 in shows above blocks and posts, so the cameras keep it where the LiDAR cannot,
  and the rear camera covers the half the LiDAR cannot see.

Fusion = one constant-velocity Kalman filter in the field frame:
- A camera detection is a polar measurement from its lens (range sigma along the ray, bearing sigma across it).
- Association: the LiDAR opponent candidates are the tracks that are not known posts or grey blocks. With an estimate
  the candidate inside the gate (Mahalanobis) wins; without one, a candidate the camera confirms (bearing within
  `confirm_deg`, range within 3 sigma) wins, else the nearest moving one, else the nearest.
- When both see it, both update the filter: the LiDAR fixes the range, the camera confirms it is a robot (`confirmed`)
  and tightens the bearing. Camera only: the filter carries on with the wider range error (`source` 'camera').
- The estimate is reported while a measurement is younger than `max_age_s`; it restarts from scratch after `reset_s`
  without one.

Output: a robot_navigation Track field dict (id 'opponent', x, y, vx, vy, seen, ...) plus `sigma_m` (1-sigma position
error, the larger axis) and `source` ('lidar', 'camera', 'both').
"""
import math


def _mat_add(a, b):
    return [[a[i][j] + b[i][j] for j in range(len(a[0]))] for i in range(len(a))]


def _mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def _transpose(a):
    return [list(r) for r in zip(*a)]


def _inv2(m):
    a, b, c, d = m[0][0], m[0][1], m[1][0], m[1][1]
    det = a * d - b * c
    return [[d / det, -b / det], [-c / det, a / det]]


def polar_cov(bearing, range_m, sigma_r, sigma_b):
    """2x2 field-frame covariance of a point measured at range_m along `bearing` (world angle)."""
    c, s = math.cos(bearing), math.sin(bearing)
    sr2, sc2 = sigma_r ** 2, (max(range_m, .1) * sigma_b) ** 2
    return [[c * c * sr2 + s * s * sc2, c * s * (sr2 - sc2)], [c * s * (sr2 - sc2), s * s * sr2 + c * c * sc2]]


class OpponentFusion:
    def __init__(self, accel_sigma=1.5, lidar_sigma=.05, gate_chi2=13.8, confirm_deg=5., max_age_s=.3, reset_s=2.,
                 moving_speed=.15):
        self.accel_sigma, self.lidar_sigma, self.gate_chi2 = accel_sigma, lidar_sigma, gate_chi2
        self.confirm = math.radians(confirm_deg)
        self.max_age_s, self.reset_s, self.moving_speed = max_age_s, reset_s, moving_speed
        self.s = None            # [x, y, vx, vy]
        self.P = None
        self.t = None            # filter time
        self.seen = {'lidar': -math.inf, 'camera': -math.inf}
        self.moving_since = None
        self.confirmed = False   # a camera detection matched the LiDAR track it follows
        self.lidar_id = None

    # ---------------------------------------------------------------- filter
    def _init(self, z, R, t):
        self.s = [z[0], z[1], 0., 0.]
        self.P = [[R[0][0], R[0][1], 0., 0.], [R[1][0], R[1][1], 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]]
        self.t = t
        self.moving_since = None

    def predict(self, t):
        if self.s is None or t <= self.t:
            return
        dt = t - self.t
        x, y, vx, vy = self.s
        self.s = [x + vx * dt, y + vy * dt, vx, vy]
        F = [[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]]
        q = self.accel_sigma ** 2
        a, b, c = dt ** 4 / 4 * q, dt ** 3 / 2 * q, dt ** 2 * q
        Q = [[a, 0, b, 0], [0, a, 0, b], [b, 0, c, 0], [0, b, 0, c]]
        self.P = _mat_add(_mat_mul(_mat_mul(F, self.P), _transpose(F)), Q)
        self.t = t

    def mahalanobis2(self, z, R):
        S = [[self.P[0][0] + R[0][0], self.P[0][1] + R[0][1]], [self.P[1][0] + R[1][0], self.P[1][1] + R[1][1]]]
        Si = _inv2(S)
        dx, dy = z[0] - self.s[0], z[1] - self.s[1]
        return dx * (Si[0][0] * dx + Si[0][1] * dy) + dy * (Si[1][0] * dx + Si[1][1] * dy)

    def _update(self, z, R):
        S = _inv2([[self.P[0][0] + R[0][0], self.P[0][1] + R[0][1]], [self.P[1][0] + R[1][0], self.P[1][1] + R[1][1]]])
        PHt = [[self.P[i][0], self.P[i][1]] for i in range(4)]
        K = _mat_mul(PHt, S)
        dx, dy = z[0] - self.s[0], z[1] - self.s[1]
        self.s = [self.s[i] + K[i][0] * dx + K[i][1] * dy for i in range(4)]
        KH = [[K[i][0], K[i][1], 0., 0.] for i in range(4)]
        I_KH = [[(1. if i == j else 0.) - KH[i][j] for j in range(4)] for i in range(4)]
        self.P = _mat_mul(I_KH, self.P)

    def _measure(self, z, R, t, source):
        """Gate against the estimate (restart it if stale or the gate fails for a LiDAR fix)."""
        stale = self.s is None or t - max(self.seen.values()) > self.reset_s
        if not stale:
            self.predict(t)
            if self.mahalanobis2(z, R) > self.gate_chi2:
                if source != 'lidar':
                    return False          # a camera outlier does not move a track
                stale = True              # the LiDAR says it is elsewhere: trust the LiDAR
        if stale:
            self._init(z, R, t)
        else:
            self._update(z, R)
        self.seen[source] = t
        return True

    # ---------------------------------------------------------------- sensors
    def camera_point(self, pose, det):
        """(z, R, bearing_world) of a detection dict: lens_x (m ahead of centre), cam_yaw (rad, 0 front / pi rear),
        bearing (rad in the camera, + left), range_m, sigma_r, sigma_b."""
        x, y, yaw = pose
        lx, ly = x + det['lens_x'] * math.cos(yaw), y + det['lens_x'] * math.sin(yaw)
        b = yaw + det['cam_yaw'] + det['bearing']
        z = (lx + det['range_m'] * math.cos(b), ly + det['range_m'] * math.sin(b))
        return z, polar_cov(b, det['range_m'], det['sigma_r'], det['sigma_b']), b

    def update(self, now, pose, lidar_tracks, detections=()):
        """lidar_tracks: Track-like objects or dicts (x, y, seen, known_post, grey_block, vx, vy).
        detections: camera dicts (see camera_point) with 't' = capture time. Returns the fused Track dict or None."""
        get = lambda tr, k, d=None: tr.get(k, d) if isinstance(tr, dict) else getattr(tr, k, d)  # noqa: E731
        cands = [tr for tr in lidar_tracks if not get(tr, 'known_post', False) and not get(tr, 'grey_block', False)
                 and now - get(tr, 'seen', now) < .15]
        cams = [(self.camera_point(pose, d), d) for d in detections]
        R_l = [[self.lidar_sigma ** 2, 0.], [0., self.lidar_sigma ** 2]]
        # camera detections that match a LiDAR candidate (same object in both)
        matched = {}
        for (z, R, b), d in cams:
            for i, tr in enumerate(cands):
                lb = math.atan2(get(tr, 'y') - pose[1], get(tr, 'x') - pose[0])
                dr = math.hypot(get(tr, 'x') - pose[0], get(tr, 'y') - pose[1]) - math.hypot(z[0] - pose[0], z[1] - pose[1])
                if abs(math.remainder(lb - b, 2 * math.pi)) < self.confirm and abs(dr) < 3 * d['sigma_r'] + .3:
                    matched[i] = True
        # pick the LiDAR candidate
        pick = None
        if cands:
            if self.s is not None and now - max(self.seen.values()) <= self.reset_s:
                self.predict(now)
                scored = [(self.mahalanobis2((get(tr, 'x'), get(tr, 'y')), R_l), i) for i, tr in enumerate(cands)]
                inside = [s for s in scored if s[0] <= self.gate_chi2 or s[1] in matched]
                if inside:
                    pick = min(inside, key=lambda s: (s[1] not in matched, s[0]))[1]
            if pick is None:
                order = sorted(range(len(cands)), key=lambda i: (
                    i not in matched, math.hypot(get(cands[i], 'vx', 0.), get(cands[i], 'vy', 0.)) < self.moving_speed,
                    math.hypot(get(cands[i], 'x') - pose[0], get(cands[i], 'y') - pose[1])))
                pick = order[0]
        if pick is not None:
            tr = cands[pick]
            ts = get(tr, 'seen', now)
            if ts > self.seen['lidar'] + 1e-6:     # a new scan only (callers may pass the same tracks every tick)
                self._measure((get(tr, 'x'), get(tr, 'y')), R_l, ts, 'lidar')
            self.confirmed = pick in matched or (self.confirmed and get(tr, 'id') == self.lidar_id)
            self.lidar_id = get(tr, 'id')
        for (z, R, b), d in sorted(cams, key=lambda c: c[1].get('t', now)):
            t = d.get('t', now)
            if self.s is not None and t < self.t:     # late frame: apply at filter time with the motion since
                lag = self.t - t
                v2 = self.s[2] ** 2 + self.s[3] ** 2
                R = [[R[0][0] + v2 * lag ** 2, R[0][1]], [R[1][0], R[1][1] + v2 * lag ** 2]]
                t = self.t
            self._measure(z, R, t, 'camera')
        return self.output(now)

    # ---------------------------------------------------------------- output
    @property
    def source(self):
        fresh = [k for k, v in self.seen.items() if self.t is not None and self.t - v <= self.max_age_s]
        return 'both' if len(fresh) == 2 else (fresh[0] if fresh else None)

    def sigma_m(self):
        if self.P is None:
            return math.inf
        a, b, d = self.P[0][0], self.P[0][1], self.P[1][1]
        return math.sqrt((a + d) / 2 + math.sqrt(((a - d) / 2) ** 2 + b * b))

    def output(self, now):
        last = max(self.seen.values())
        if self.s is None or now - last >= self.max_age_s:
            self.moving_since = None
            return None
        self.predict(now)
        x, y, vx, vy = self.s
        speed = math.hypot(vx, vy)
        if speed > self.moving_speed:
            self.moving_since = last if self.moving_since is None else self.moving_since
        else:
            self.moving_since = None
        return dict(id='opponent', x=round(x, 3), y=round(y, 3), vx=round(vx, 3), vy=round(vy, 3), seen=round(last, 3),
                    yaw=round(math.atan2(vy, vx), 3) if speed > .05 else 0., length=.3, width=.3,
                    moving_for=round(now - self.moving_since, 2) if self.moving_since is not None else 0.,
                    known_post=False, grey_block=False, sigma_m=round(self.sigma_m(), 3), source=self.source)
