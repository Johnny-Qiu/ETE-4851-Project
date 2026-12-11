"""Event 4 docking sensor without tags: fit the known U-post outline to one LiDAR scan. Pure Python + numpy, no ROS.

Why: the Trader (robot_navigation/trader.py) docks on `tags` = {post_id: {seen, back_wall_distance_m, lateral_m,
yaw_error_rad, lidar_clear}}. In simulation an oracle (simulation_fixtures.oracle_tags) fills them; on the real car
nothing did (game_core sent tags={}), so the car could never dock. The tag family is still unknown, but every post is
the same U of known size at a known place, and our LiDAR (0.16 m scan plane) sees it. One scan near a post gives the
post's pose relative to the car to ~1 cm / ~1 deg, which is all the tag fields are.

The same fit gives our pose in the map (the post is fixed), so PostLocalizer also corrects odometry drift: the
Trader's "two wheels inside" check and its staging test both use the map pose.

Post frame (all U geometry from config/event_posts.json): origin = opening midpoint, x = into the pocket (= the
post's `yaw`, the heading of a docked car), y = left. Pocket: 0 <= x <= pocket_depth, |y| <= pocket_width / 2;
back wall: pocket_depth <= x <= depth; arms: 0 <= x <= pocket_depth, pocket_width / 2 <= |y| <= width / 2.
"""
import collections
import math

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """Pose a then pose b expressed in a's frame: (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def invert(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def post_pose(post):
    """The post frame in the map: opening midpoint, heading into the pocket."""
    return (post['opening'][0], post['opening'][1], post['yaw'])


def post_outline(post):
    """The U's outer boundary as 8 segments in the post frame, shape (8, 2, 2). Segment 2 is the pocket back wall."""
    pd, pw, d, w = post['pocket_depth_m'], post['pocket_width_m'], post['depth_m'], post['width_m']
    v = [(0., w / 2), (0., pw / 2), (pd, pw / 2), (pd, -pw / 2), (0., -pw / 2), (0., -w / 2), (d, -w / 2), (d, w / 2)]
    return np.array([(v[i], v[(i + 1) % 8]) for i in range(8)], dtype=float)


BACK_WALL, POCKET_LEFT, POCKET_RIGHT = 2, 1, 3


def segment_distance(q, segs):
    """Distance from each point q (N, 2) to the nearest segment, and that segment's index."""
    a, b = segs[:, 0], segs[:, 1]
    ab = b - a
    t = np.clip(((q[:, None, :] - a[None]) * ab[None]).sum(-1) / (ab * ab).sum(-1)[None], 0., 1.)
    d = np.linalg.norm(q[:, None, :] - (a[None] + t[..., None] * ab[None]), axis=-1)
    i = d.argmin(1)
    return d[np.arange(len(q)), i], i


def to_post_frame(points, pose):
    """Points (N, 2) in the car frame -> post frame, given the post's pose (x, y, yaw) in the car frame."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = points - np.array(pose[:2])
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)


def post_rects(post):
    """The U as three axis-aligned rectangles in the post frame: (x0, x1, y0, y1) for the back wall and two arms."""
    pd, pw, d, w = post['pocket_depth_m'], post['pocket_width_m'], post['depth_m'], post['width_m']
    return np.array([(pd, d, -w / 2, w / 2), (0., pd, pw / 2, w / 2), (0., pd, -w / 2, -pw / 2)], dtype=float)


def model_ranges(poses, origin, dirs, rects):
    """Ranges along rays (origin (2,), dirs (M, 2) unit, car frame) to the U at each candidate post pose
    (P, 3) in the car frame: (P, M), inf where a ray misses."""
    poses = np.atleast_2d(poses)
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    dx, dy = origin[0] - poses[:, 0:1], origin[1] - poses[:, 1:2]
    ox, oy = c * dx + s * dy, -s * dx + c * dy                 # (P, 1) ray origin in the post frame
    ux = c * dirs[None, :, 0] + s * dirs[None, :, 1]           # (P, M)
    uy = -s * dirs[None, :, 0] + c * dirs[None, :, 1]
    ux = np.where(np.abs(ux) < 1e-12, 1e-12, ux)
    uy = np.where(np.abs(uy) < 1e-12, 1e-12, uy)
    best = np.full(ux.shape, np.inf)
    for x0, x1, y0, y1 in rects:
        ax, bx = (x0 - ox) / ux, (x1 - ox) / ux
        ay, by = (y0 - oy) / uy, (y1 - oy) / uy
        t0 = np.maximum(np.minimum(ax, bx), np.minimum(ay, by))
        t1 = np.minimum(np.maximum(ax, bx), np.maximum(ay, by))
        hit = (t1 >= t0) & (t0 > 0)
        best = np.where(hit & (t0 < best), t0, best)
    return best


class FitResult:
    def __init__(self, pose, rms, inliers, through, rays, back_wall):
        self.pose = pose                  # the post's pose (x, y, yaw) in the car (base_link) frame
        self.rms = rms                    # m, range residual over inliers
        self.inliers = inliers            # rays hitting the model within inlier_m of the measured range
        self.through = through            # rays measured clearly BEYOND the model (the U cannot be there)
        self.rays = rays                  # rays looking at the predicted post
        self.back_wall = back_wall        # inliers on the pocket back wall (inside the pocket)

    ran_off = False
    needs_back_wall = False

    def good(self, min_inliers=15, max_rms=.025, max_through=3):
        return self.inliers >= min_inliers and self.rms <= max_rms and self.through <= max_through and not self.ran_off \
            and (self.back_wall >= 5 or not self.needs_back_wall)

    def __repr__(self):
        x, y, a = self.pose
        return (f'FitResult(pose=({x:.3f}, {y:.3f}, {math.degrees(a):.1f} deg), rms={self.rms:.4f}, '
                f'inliers={self.inliers}/{self.rays}, through={self.through}, back_wall={self.back_wall})')


def fit_post(angles, ranges, prior, post, lidar=(.1397, 0.), search_m=.5, search_rad=math.radians(12),
             inlier_m=.03, cap_m=.1):
    # The coarse grid has at most 21 x 21 positions x 9 yaws whatever the window (step 0.05 m / 3 deg up to +-0.5 m /
    # +-12 deg, coarser beyond); Gauss-Newton refines from there.
    """Fit the U to one scan. angles (M,) in the car frame (rad), ranges (M,) from the LiDAR at `lidar` (car frame);
    inf = no return, nan = unusable (self-hit). prior = the post's predicted pose in the car frame (odometry).

    Score per ray = (measured - model range)^2 capped at cap_m: a ray that passed through where the model puts the
    U counts against that pose, so a U shifted by one pocket depth (0.2 m, same edges) no longer fits. Coarse grid
    over +-search_m / +-search_rad (all poses at once), then Gauss-Newton on the inlier rays. None if the post is
    not in view."""
    with np.errstate(invalid='ignore', over='ignore', divide='ignore'):
        return _fit_post(angles, ranges, prior, post, lidar, search_m, search_rad, inlier_m, cap_m)


def _fit_post(angles, ranges, prior, post, lidar, search_m, search_rad, inlier_m, cap_m):
    angles = np.asarray(angles, dtype=float)
    ranges = np.asarray(ranges, dtype=float)
    origin = np.array(lidar, dtype=float)
    rects = post_rects(post)
    half = math.hypot(post['depth_m'], post['width_m']) / 2
    c, s = math.cos(prior[2]), math.sin(prior[2])
    centre = np.array(prior[:2]) + post['depth_m'] / 2 * np.array([c, s])
    rel = centre - origin
    dist = float(np.hypot(*rel))
    span = math.asin(min(1., (half + search_m) / max(dist, 1e-6)))
    keep = (np.abs(np.angle(np.exp(1j * (angles - math.atan2(rel[1], rel[0]))))) <= span) & ~np.isnan(ranges)
    if keep.sum() < 8:
        return None
    a, r = angles[keep], ranges[keep]
    dirs = np.stack([np.cos(a), np.sin(a)], 1)

    def scores(poses):
        m = model_ranges(poses, origin, dirs, rects)
        both_inf = np.isinf(m) & np.isinf(r)[None]
        e = np.where(both_inf, 0., np.minimum(np.abs(np.nan_to_num(r[None] - m, nan=cap_m, posinf=cap_m, neginf=cap_m)), cap_m))
        return (e ** 2).sum(1)

    # coarse grid, yaw turning about the predicted post centre
    cands = []
    step_m, step_rad = max(.05, search_m / 10), max(math.radians(3), search_rad / 4)
    for dyaw in np.arange(-search_rad, search_rad + 1e-9, step_rad):
        yaw = prior[2] + dyaw
        base = centre - post['depth_m'] / 2 * np.array([math.cos(yaw), math.sin(yaw)])
        for dx in np.arange(-search_m, search_m + 1e-9, step_m):
            for dy in np.arange(-search_m, search_m + 1e-9, step_m):
                cands.append((base[0] + dx, base[1] + dy, yaw))
    cands = np.array(cands)
    sc = np.concatenate([scores(cands[i:i + 2000]) for i in range(0, len(cands), 2000)])
    pose = cands[int(sc.argmin())].copy()
    coarse = pose.copy()

    def resid(p):
        m = model_ranges(p[None], origin, dirs, rects)[0]
        return r - m

    for it in range(15):
        e = resid(pose)
        use = np.isfinite(e) & (np.abs(e) < cap_m)
        if use.sum() < 6:
            break
        J = np.zeros((int(use.sum()), 3))
        for k in range(3):
            dp = np.zeros(3)
            dp[k] = 1e-4
            J[:, k] = (resid(pose + dp)[use] - e[use]) / 1e-4
        w = np.minimum(1., .02 / np.maximum(np.abs(e[use]), 1e-9))     # Huber
        J = np.where(np.isfinite(J), J, 0.)
        step = -np.linalg.solve(J.T @ (J * w[:, None]) + 1e-6 * np.eye(3), J.T @ (w * e[use]))
        pose = pose + step
        if np.abs(step).max() < 1e-4:
            break
    # Gauss-Newton ran far from the grid's best (few rays, grazing faces) or out of the search window: not trusted
    ran_off = bool(np.hypot(*(pose[:2] - coarse[:2])) > max(.1, 1.5 * step_m) or
                   abs(wrap(pose[2] - coarse[2])) > max(math.radians(5), 1.5 * step_rad))
    e = resid(pose)
    inl = np.isfinite(e) & (np.abs(e) < inlier_m)
    through = int((np.isfinite(e) & (e > cap_m)).sum() + (np.isinf(r) & np.isfinite(r - e)).sum())
    pose_t = (float(pose[0]), float(pose[1]), wrap(float(pose[2])))
    # rays ending on the back wall: model hit point inside the pocket's back face band
    m = r - e
    q = to_post_frame(origin + dirs * np.where(np.isfinite(m), m, 0.)[:, None], pose_t)
    on_back = inl & (np.abs(q[:, 0] - post['pocket_depth_m']) < .01) & (np.abs(q[:, 1]) < post['pocket_width_m'] / 2)
    rms = float(np.sqrt((e[inl] ** 2).mean())) if inl.any() else math.inf
    res = FitResult(pose_t, rms, int(inl.sum()), through, int(len(r)), int(on_back.sum()))
    res.ran_off = ran_off
    # close in front of the pocket and facing it, the LiDAR must see the pocket's back wall
    car = invert(pose_t)
    res.needs_back_wall = bool(car[0] > -.6 and abs(car[1]) < post['pocket_width_m'] / 2 and abs(car[2]) < math.radians(30))
    return res


def _rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w) (as tracker_node.rotate)."""
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)


def scan_to_rays(angle_min, angle_increment, ranges, range_min, range_max, mount_xyz, mount_q,
                 self_box=(-.30, .22, -.20, .20)):
    """A LaserScan in its own frame -> (angles, ranges, lidar_xy) as fit_post wants them: rays in base_link from the
    LiDAR's position there. mount = base_link <- laser (translation, quaternion), so the upside-down C1 (roll pi)
    comes out mirrored correctly, as in tracker_node. No return (inf / beyond range_max) = inf; too short, NaN, or a
    return inside self_box (the car itself, base_link x0, x1, y0, y1) = nan (unusable)."""
    n = len(ranges)
    a = angle_min + angle_increment * np.arange(n)
    ex = _rotate(mount_q, (1., 0., 0.))
    ey = _rotate(mount_q, (0., 1., 0.))
    ux = np.cos(a) * ex[0] + np.sin(a) * ey[0]     # ray direction in base_link (projected on the ground plane)
    uy = np.cos(a) * ex[1] + np.sin(a) * ey[1]
    norm = np.hypot(ux, uy)
    r = np.asarray(ranges, dtype=float)
    out = np.where(np.isnan(r) | (r < range_min), np.nan, np.where(np.isinf(r) | (r > range_max), np.inf, r * norm))
    px, py = mount_xyz[0] + ux * np.nan_to_num(r), mount_xyz[1] + uy * np.nan_to_num(r)
    x0, x1, y0, y1 = self_box
    out = np.where(np.isfinite(out) & (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1), np.nan, out)
    return np.arctan2(uy, ux), out, (float(mount_xyz[0]), float(mount_xyz[1]))


def points_to_rays(points, lidar=(.1397, 0.)):
    """(N, 2) car-frame points -> (angles, ranges) from the LiDAR (for tests and point-only inputs)."""
    p = np.asarray(points, dtype=float).reshape(-1, 2) - np.array(lidar)
    return np.arctan2(p[:, 1], p[:, 0]), np.hypot(p[:, 0], p[:, 1])


def tag_fields(pose, post, nose_offset):
    """The Trader's tag fields for a car at map pose `pose`: the same formulas as simulation_fixtures.oracle_tags
    (distance along the nose axis from the nose to the pocket back wall; lateral = car centre from the pocket
    centreline; yaw error = post yaw - car yaw). None when the car does not face the pocket."""
    x, y, yaw = pose
    hx, hy = math.cos(yaw), math.sin(yaw)
    nx, ny = post['outward']
    ox, oy = post['opening']
    bx, by = ox - nx * post['pocket_depth_m'], oy - ny * post['pocket_depth_m']
    facing = -(hx * nx + hy * ny)
    if facing <= 0:
        return None
    centre_distance = (x - bx) * nx + (y - by) * ny
    return dict(back_wall_distance_m=centre_distance / facing - nose_offset,
                lateral_m=-(x - ox) * ny + (y - oy) * nx, yaw_error_rad=wrap(post['yaw'] - yaw))


def tag_visible(pose, post, hfov_rad, max_range_m):
    """The oracle's gating (what the Trader was tuned with): pocket ahead within hfov and range, car centre within
    the pocket's width of the centreline (the arms hide the inside of the pocket otherwise)."""
    x, y, yaw = pose
    hx, hy = math.cos(yaw), math.sin(yaw)
    nx, ny = post['outward']
    ox, oy = post['opening']
    bx, by = ox - nx * post['pocket_depth_m'], oy - ny * post['pocket_depth_m']
    forward = (bx - x) * hx + (by - y) * hy
    lateral = -(bx - x) * hy + (by - y) * hx
    if -(hx * nx + hy * ny) <= 0 or forward <= 0 or forward > max_range_m or abs(math.atan2(lateral, forward)) > hfov_rad / 2:
        return False
    return abs(-(x - ox) * ny + (y - oy) * nx) <= post['pocket_width_m'] / 2


class PostLocalizer:
    """Per scan: fit every post near our predicted position, correct map <- odom, and give the Trader its tags.

    correction = the map <- odom transform (starts at the start pose, as game_car.launch.py's static one). A good fit
    of a post within fit_range_m gives the car's true map pose; the correction moves toward it by `gain` per scan
    (1 = jump). Tags are reported for posts passing the oracle's gating, computed from the corrected pose, with
    lidar_clear = the fit was good this scan.

    The search window and the jump limit grow with the odometry travelled since the last accepted fit
    (drift_per_m, drift_rad_per_m; trader2d realcar.py 2026-12-08: with a fixed +-0.5 m window / 0.6 m limit, the
    3 % odometry and gyro error over the ~15 m between posts left the next post outside them, every later fit was
    rejected and 8/20 heats timed out).

    Map-correction guards (2026-12-09, all off by default = the behaviour before): a fit still gives tags, but only
    corrects map <- odom if
    - fix_min_inliers: it has at least this many inliers (a post sliding out past the scan edge during a departure
      turn kept good() on 15-23 inliers and pulled the heading 7 deg off; trader2d car_creep seed 20);
    - fix_max_turn_rad_s: odometry turns slower than this between scans (a real 10 Hz scan is smeared by the turn);
    - fix_gate_m / fix_gate_rad: the pose it implies is within this of the current map pose, plus the odometry drift
      allowance (drift_per_m, drift_rad_per_m) for the distance since the map pose last agreed with a fit."""

    def __init__(self, posts, start_correction=(0., 0., 0.), nose_offset=.17, fit_range_m=3.5, gain=.5,
                 hfov_rad=math.radians(72), tag_range_m=1.5, max_jump_m=.6, max_jump_rad=math.radians(15),
                 lidar=(.1397, 0.), drift_per_m=.06, drift_rad_per_m=math.radians(1.), max_search_m=2.,
                 max_search_rad=math.radians(35), fix_min_inliers=0, fix_max_turn_rad_s=None, fix_gate_m=None,
                 fix_gate_rad=None):
        self.posts = {p['id']: p for p in posts}
        self.fix_min_inliers, self.fix_max_turn_rad_s = fix_min_inliers, fix_max_turn_rad_s
        self.fix_gate_m, self.fix_gate_rad = fix_gate_m, fix_gate_rad
        self.settled_travel = 0.  # odometry path length since a fit last agreed with the map pose (fix_gate_*)
        self.last_stamp = None
        self.skipped = collections.Counter()   # fits that gave tags but no map correction, by guard
        self.drift_per_m, self.drift_rad_per_m = drift_per_m, drift_rad_per_m
        self.max_search_m, self.max_search_rad = max_search_m, max_search_rad
        self.travel = 0.          # odometry path length since the last accepted fit
        self.last_odom = None
        self.lidar = lidar
        self.correction = tuple(start_correction)
        self.nose_offset, self.fit_range_m, self.gain = nose_offset, fit_range_m, gain
        self.hfov_rad, self.tag_range_m = hfov_rad, tag_range_m
        self.max_jump_m, self.max_jump_rad = max_jump_m, max_jump_rad
        self.last = {}            # post id -> (stamp, FitResult, odom pose at stamp)
        self.track_s = .5         # a fit this recent: small coarse search (+-0.1 m, +-3 deg), ~40x cheaper
        self.rejected = 0
        # Camera seed (2026-12-11, default off = None): (stamp, [(x, y), ...]) = post tags the front camera sees, as the
        # tag centre (pocket back wall) in base_link (johnny/event4/post_tag_node.py -> game_adapter). Used only when
        # the normal fit of a post fails: the fit is retried around the camera's tag position (+-camera_search_m,
        # +-camera_search_rad), and it must still pass fit.good() and a jump gate. The camera never moves the map or the
        # tags by itself, so a wrong camera tag can only cost the retry.
        self.camera_tags = None
        self.camera_max_age_s, self.camera_assoc_m = .35, 1.
        self.camera_search_m, self.camera_search_rad = .3, math.radians(20)
        self.camera_seeded = collections.Counter()   # 'tried' / 'fit' / 'rejected'

    def map_pose(self, odom_pose):
        return compose(self.correction, odom_pose)

    def update(self, stamp, odom_pose, angles, ranges):
        """One scan as rays from the LiDAR in the car frame: angles (rad, base_link), ranges (m; inf = no return,
        nan = self-hit / unusable). Returns the Trader's tags dict."""
        turn = 0.
        if self.last_odom is not None:
            step = math.hypot(odom_pose[0] - self.last_odom[0], odom_pose[1] - self.last_odom[1])
            self.travel += step
            self.settled_travel += step
            if self.last_stamp is not None and stamp > self.last_stamp:
                turn = abs(wrap(odom_pose[2] - self.last_odom[2])) / (stamp - self.last_stamp)
        self.last_odom, self.last_stamp = odom_pose, stamp
        win_m = min(self.max_search_m, .5 + self.drift_per_m * self.travel)
        win_rad = min(self.max_search_rad, math.radians(12) + self.drift_rad_per_m * self.travel)
        jump_m = max(self.max_jump_m, win_m + .1)
        jump_rad = max(self.max_jump_rad, win_rad + math.radians(3))
        pose = self.map_pose(odom_pose)
        fixes = []
        for pid, post in self.posts.items():
            pp = post_pose(post)
            if math.hypot(pp[0] - pose[0], pp[1] - pose[1]) > self.fit_range_m:
                continue
            prior = compose(invert(pose), pp)          # post in the car frame, predicted
            tracking = pid in self.last and stamp - self.last[pid][0] <= self.track_s
            if tracking:
                # predict from the last fit moved on by odometry, not from the map correction (which closes only
                # `gain` of the gap per scan: its prior can sit outside the small tracking window)
                _, last_fit, last_odom = self.last[pid]
                prior = compose(invert(odom_pose), compose(last_odom, last_fit.pose))
            fit = fit_post(angles, ranges, prior, post, self.lidar,
                           *((.1, math.radians(3)) if tracking else (win_m, win_rad)))
            jm, jr = jump_m, jump_rad
            if fit is None or not fit.good():
                fit = self._camera_fit(stamp, angles, ranges, compose(invert(pose), pp), post)
                if fit is None:
                    continue
                jm, jr = max(jump_m, self.camera_assoc_m + self.camera_search_m), \
                    max(jump_rad, self.camera_search_rad + math.radians(5))
            true_pose = compose(pp, invert(fit.pose))  # car in the map, from this post
            if math.hypot(true_pose[0] - pose[0], true_pose[1] - pose[1]) > jm or \
                    abs(wrap(true_pose[2] - pose[2])) > jr:
                self.rejected += 1
                continue
            self.last[pid] = (stamp, fit, tuple(odom_pose))
            if fit.inliers < self.fix_min_inliers:
                self.skipped['inliers'] += 1
                continue
            fixes.append((fit.inliers, true_pose))
        if fixes and self.fix_max_turn_rad_s is not None and turn > self.fix_max_turn_rad_s:
            self.skipped['turning'] += 1
            fixes = []
        if fixes and (self.fix_gate_m is not None or self.fix_gate_rad is not None):
            target = max(fixes)[1]
            gap_m = math.hypot(target[0] - pose[0], target[1] - pose[1])
            gap_rad = abs(wrap(target[2] - pose[2]))
            floor_m = math.inf if self.fix_gate_m is None else self.fix_gate_m
            floor_rad = math.inf if self.fix_gate_rad is None else self.fix_gate_rad
            if (gap_m > floor_m + self.drift_per_m * self.settled_travel or
                    gap_rad > floor_rad + self.drift_rad_per_m * self.settled_travel):
                self.skipped['gate'] += 1
                fixes = []
            elif gap_m <= floor_m and gap_rad <= floor_rad:
                self.settled_travel = 0.
        if fixes:
            self.travel = 0.
            target = max(fixes)[1]                     # the best-supported post this scan
            want = compose(target, invert(odom_pose))  # map <- odom that puts us there
            g = self.gain
            c = self.correction
            self.correction = (c[0] + g * (want[0] - c[0]), c[1] + g * (want[1] - c[1]), wrap(c[2] + g * wrap(want[2] - c[2])))
            pose = self.map_pose(odom_pose)
        return self.tags(stamp, odom_pose)

    def _camera_fit(self, stamp, angles, ranges, prior, post):
        """Retry a failed fit around the camera's tag. prior = the post in the car frame from the map pose. The tag
        nearest the predicted back-wall centre (within camera_assoc_m) moves the prior's position; its heading stays
        the map's (the wider camera_search_rad covers a crooked car). None = no fresh tag nearby or no good fit."""
        if self.camera_tags is None:
            return None
        cam_stamp, cam = self.camera_tags
        if not cam or abs(stamp - cam_stamp) > self.camera_max_age_s:
            return None
        pd = post['pocket_depth_m']
        wx, wy, _ = compose(prior, (pd, 0., 0.))       # predicted back-wall centre in the car frame
        tx, ty = min(cam, key=lambda t: math.hypot(t[0] - wx, t[1] - wy))
        if math.hypot(tx - wx, ty - wy) > self.camera_assoc_m:
            return None
        yaw = prior[2]
        seed = (tx - math.cos(yaw) * pd, ty - math.sin(yaw) * pd, yaw)
        self.camera_seeded['tried'] += 1
        fit = fit_post(angles, ranges, seed, post, self.lidar, self.camera_search_m, self.camera_search_rad)
        if fit is None or not fit.good():
            return None
        self.camera_seeded['fit'] += 1
        return fit

    def tags(self, now, odom_pose, max_age_s=.25):
        """Tags for the Trader at time `now` from the current odometry pose (moved on since the last scan by
        odometry, so a 0.1 s old scan does not put the car 2 cm behind where it is). `seen` = the stamp of the last
        good fit of that post; posts without a good fit in max_age_s, or outside the oracle's gating, are left out."""
        pose = self.map_pose(odom_pose)
        out = {}
        for pid, post in self.posts.items():
            if pid not in self.last or now - self.last[pid][0] > max_age_s or \
                    not tag_visible(pose, post, self.hfov_rad, self.tag_range_m):
                continue
            f = tag_fields(pose, post, self.nose_offset)
            if f is not None:
                stamp, fit = self.last[pid][:2]
                out[pid] = dict(seen=stamp, lidar_clear=True, fit_rms_m=round(fit.rms, 4), fit_inliers=fit.inliers, **f)
        return out


def post_boxes(post):
    """The U as three boxes (cx, cy, yaw, length along the post x, width along y) in the map."""
    pd, pw, d, w = post['pocket_depth_m'], post['pocket_width_m'], post['depth_m'], post['width_m']
    pp = post_pose(post)
    arm = (w - pw) / 2
    local = [((pd + d) / 2, 0., d - pd, w)] + [(pd / 2, sgn * (pw + arm) / 2, pd, arm) for sgn in (1, -1)]
    return [(*compose(pp, (x, y, 0.))[:2], pp[2], L, W) for x, y, L, W in local]


def _ray_box(o, u, box):
    cx, cy, yaw, L, W = box
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy = o[0] - cx, o[1] - cy
    p = (ox * c + oy * s, -ox * s + oy * c)
    d = (u[0] * c + u[1] * s, -u[0] * s + u[1] * c)
    t0, t1 = -math.inf, math.inf
    for k, h in ((0, L / 2), (1, W / 2)):
        if abs(d[k]) < 1e-12:
            if abs(p[k]) > h:
                return None
            continue
        a, b = (-h - p[k]) / d[k], (h - p[k]) / d[k]
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    return t0 if t1 >= t0 > 0 else None


def simulate_scan(car_pose, boxes, rng=None, lidar_x=.1397, fov_deg=180., step_deg=.72, noise_m=.015,
                  min_range=.05, max_range=12.):
    """Test helper: an RPLIDAR C1-like scan (front fov_deg, step_deg, Gaussian range noise) of boxes
    (cx, cy, yaw, length, width) in the map, from a car at car_pose. Returns (angles, ranges) in the car frame
    from the LiDAR: one entry per ray, inf = no return."""
    x, y, yaw = car_pose
    o = (x + lidar_x * math.cos(yaw), y + lidar_x * math.sin(yaw))
    near = [b for b in boxes if math.hypot(b[0] - o[0], b[1] - o[1]) - math.hypot(b[3], b[4]) / 2 <= max_range]
    angles, ranges = [], []
    n = int(round(fov_deg / step_deg))
    for k in range(n + 1):
        a = math.radians(-fov_deg / 2 + k * step_deg)
        u = (math.cos(yaw + a), math.sin(yaw + a))
        best = min((t for t in (_ray_box(o, u, b) for b in near) if t is not None), default=None)
        r = math.inf if best is None else best + (rng.gauss(0, noise_m) if rng is not None else 0.)
        angles.append(a)
        ranges.append(r if min_range <= r <= max_range else (math.nan if r < min_range else math.inf))
    return np.array(angles), np.array(ranges)
