"""Camera gate: which camera robot detections the event code may believe (Johnny 2026-12-09). Pure Python.

Rates: the Pi CPU detector may give only ~1-2 frames/s per camera, so the triangulation window is 4 s (4 rays).

Our LiDAR scans at 0.163 m, below the 8 in (0.203 m) cinder blocks and U posts; the cameras (lens 0.205 m) see a tall
robot's top over them. The field is open grass with people standing around, so the rules are:

- **LiDAR confirms (high):** a detection whose bearing/range matches a LiDAR candidate track. The LiDAR track already
  reaches the event code; nothing is added.
- **Open line of sight inside LiDAR range, no LiDAR (dropped):** nothing known stands between the lens and the
  detection and it is within `lidar_range_m`, so the LiDAR should see it too: a false positive (a person).
- **Beyond LiDAR range (medium):** an open-line box further than `lidar_range_m`: two consistent frames -> track
  `cam_far` (Johnny 2026-12-09: the camera's value is seeing past the LiDAR; the Hunter drives toward it and the
  LiDAR confirms it on the way in, or the box falls inside LiDAR range unseen and is dropped).
- **Outside the field:** a box whose estimate lies outside the 100 x 100 ft play area (`field_half_m` + margin) is
  ignored: every other robot stands outside it during Event 3.
- **Two robots (low):** Event 3 has exactly ONE other robot in the play area. When the camera sees two in-field robots
  more than `two_apart_m` apart within `confirm_s`, every camera-only track is dropped for `ambiguous_s` (LiDAR only).
- **Behind a known block or post (high):** the ray from the lens to the detection crosses a known block/post before
  the detection, so the LiDAR cannot see it. Two detections within `confirm_s` with bearings within `bearing_deg`
  -> track `cam_occluded` at the camera estimate.
- **Stationary behind a block (high, better range):** the camera range of a robot whose base is hidden comes from its
  box top and an assumed height (noisy). While we move, the bearings to a robot that does not move cross at one
  point; `min_rays` occluded rays over >= `min_baseline_m` of lens travel whose least-squares crossing has an rms miss
  under `max_miss_m` and lies within `behind_m` behind that block -> track `cam_hidden` there (vx = vy = 0). A far
  background object (tree) gives near-parallel bearings and fails the conditioning / behind-the-block test; a
  walking person fails the miss test.

Output: Track-field dicts (robot_navigation event_common.Track) with `seen` in the same clock as the detections, held
`hold_s` after the last supporting detection. The point is kept at least `face_gap_m` off the block so the
Hunter/Evader block-footprint filter (block_margin_m 0.1) does not drop it as a block face.
"""
import math


def box_from_post(post):
    """event_posts.json entry -> (cx, cy, yaw, length, width): the U post's long side across its outward axis."""
    ox, oy = post['outward']
    return (post['center'][0], post['center'][1], math.atan2(oy, ox) + math.pi / 2, post['width_m'], post['depth_m'])


def box_gap(p, box):
    cx, cy, yaw, length, width = box[:5]
    dx, dy = p[0] - cx, p[1] - cy
    c, s = math.cos(yaw), math.sin(yaw)
    return math.hypot(max(abs(dx * c + dy * s) - length / 2, 0.), max(abs(-dx * s + dy * c) - width / 2, 0.))


def ray_box_entry(o, u, box, inflate=0.):
    """Distance along the unit ray (o, u) where it enters the oriented box (inflated), or None if it misses."""
    cx, cy, yaw, length, width = box[:5]
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy = o[0] - cx, o[1] - cy
    p = (ox * c + oy * s, -ox * s + oy * c)
    d = (u[0] * c + u[1] * s, -u[0] * s + u[1] * c)
    lo, hi = -math.inf, math.inf
    for pi, di, half in ((p[0], d[0], length / 2 + inflate), (p[1], d[1], width / 2 + inflate)):
        if abs(di) < 1e-12:
            if abs(pi) > half:
                return None
            continue
        a, b = (-half - pi) / di, (half - pi) / di
        lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
    if hi < max(lo, 0.):
        return None
    return max(lo, 0.)


def crossing(rays):
    """Least-squares point closest to all rays (o, u): solve sum (I - u u^T) p = sum (I - u u^T) o.
    Returns (point, rms miss, conditioning = smaller eigenvalue / count) or None."""
    a = b = d = e = f = 0.
    for (ox, oy), (ux, uy) in rays:
        m00, m01, m11 = 1 - ux * ux, -ux * uy, 1 - uy * uy
        a += m00; b += m01; d += m11
        e += m00 * ox + m01 * oy; f += m01 * ox + m11 * oy
    det = a * d - b * b
    if det <= 1e-12:
        return None
    p = ((d * e - b * f) / det, (a * f - b * e) / det)
    tr = a + d
    lam = tr / 2 - math.sqrt(max(tr * tr / 4 - det, 0.))
    miss = math.sqrt(sum(((p[0] - ox) * uy - (p[1] - oy) * ux) ** 2 for (ox, oy), (ux, uy) in rays) / len(rays))
    return p, miss, lam / len(rays)


class CameraGate:
    def __init__(self, boxes, confirm_deg=5., confirm_s=2.5, pair_s=.5, bearing_deg=5., window_s=4., min_rays=4,
                 min_baseline_m=.3, max_miss_m=.12, min_condition=2e-3, behind_m=1., face_gap_m=.25, hold_s=1.,
                 inflate_m=.03, front_margin_m=.15, lidar_range_m=8., field_half_m=15.24, field_margin_m=.3,
                 two_apart_m=1.5, ambiguous_s=1.):
        self.boxes = [tuple(float(v) for v in b[:5]) for b in boxes]
        self.confirm = math.radians(confirm_deg)
        # confirm_s: two consistent frames within it confirm a camera-only track. It must span at least two frames
        # of the Pi detector (1-2 Hz): 0.5 s never confirmed anything in match2d (fuzzy-dahl 1b6826e). pair_s: the
        # two-robot rule compares boxes this close in time (the same moment, not 2.5 s of one robot moving).
        self.confirm_s, self.pair_s, self.bearing = confirm_s, pair_s, math.radians(bearing_deg)
        self.window_s, self.min_rays, self.min_baseline_m = window_s, min_rays, min_baseline_m
        self.max_miss_m, self.min_condition, self.behind_m = max_miss_m, min_condition, behind_m
        self.face_gap_m, self.hold_s, self.inflate_m, self.front_margin_m = face_gap_m, hold_s, inflate_m, front_margin_m
        self.lidar_range_m, self.field_limit = lidar_range_m, field_half_m + field_margin_m
        self.two_apart_m, self.ambiguous_s = two_apart_m, ambiguous_s
        self.occluded = []            # (t, lens xy, unit ray, estimate xy, box index)
        self.far = []                 # (t, lens xy, unit ray, estimate xy)
        self.in_field = []            # (t, estimate xy) of every in-field box, for the two-robot rule
        self.ambiguous_until = -math.inf
        self.out = {}                 # track id -> dict
        self.counts = dict(lidar=0, open_dropped=0, occluded=0, hidden=0, far=0, outside=0, two_robots=0)

    def occluder(self, lens, u, rng):
        """Index of the first known box the ray enters before the detection (range - front_margin), or None."""
        best = None
        for i, box in enumerate(self.boxes):
            if box_gap(lens, box) < 1e-6:
                continue                      # we are touching / inside it: no use as an occluder
            s = ray_box_entry(lens, u, box, self.inflate_m)
            if s is not None and s < rng - self.front_margin_m and (best is None or s < best[0]):
                best = (s, i)
        return None if best is None else best[1]

    def update(self, now, pose, lidar_tracks, detections):
        """pose: (x, y, yaw) in the map frame at about the detections' time. lidar_tracks: Track-like dicts/objects
        (x, y, seen, known_post, grey_block). detections: robot_perception.opponent_detector dicts (t, bearing,
        range_m, sigma_r, lens_x, cam_yaw). Returns the camera tracks to add."""
        get = lambda tr, k, d=None: tr.get(k, d) if isinstance(tr, dict) else getattr(tr, k, d)  # noqa: E731
        cands = [tr for tr in lidar_tracks if not get(tr, 'known_post', False) and not get(tr, 'grey_block', False)
                 and now - get(tr, 'seen', now) < .3]
        x, y, yaw = pose
        for det in detections:
            lens = (x + det['lens_x'] * math.cos(yaw), y + det['lens_x'] * math.sin(yaw))
            b = yaw + det['cam_yaw'] + det['bearing']
            u = (math.cos(b), math.sin(b))
            rng = det['range_m']
            est = (lens[0] + rng * u[0], lens[1] + rng * u[1])
            t = det.get('t', now)
            if max(abs(est[0]), abs(est[1])) > self.field_limit:
                self.counts['outside'] += 1
                continue
            self.in_field.append((t, est))
            matched = False
            for tr in cands:
                tx, ty = get(tr, 'x'), get(tr, 'y')
                tb = math.atan2(ty - lens[1], tx - lens[0])
                dr = math.hypot(tx - lens[0], ty - lens[1]) - rng
                if abs(math.remainder(tb - b, 2 * math.pi)) < self.confirm and abs(dr) < 3 * det.get('sigma_r', .5) + .3:
                    matched = True
                    break
            if matched:
                self.counts['lidar'] += 1
                continue
            i = self.occluder(lens, u, rng)
            if i is None:
                if rng > self.lidar_range_m:
                    self.counts['far'] += 1
                    self.far.append((t, lens, u, est))
                else:
                    self.counts['open_dropped'] += 1
                continue
            self.counts['occluded'] += 1
            self.occluded.append((t, lens, u, est, i))
        self.occluded = [r for r in self.occluded if now - r[0] <= self.window_s]
        self.far = [r for r in self.far if now - r[0] <= self.confirm_s]
        self.in_field = [r for r in self.in_field if now - r[0] <= self.pair_s]
        pts = [p for _, p in self.in_field]
        if any(math.hypot(a[0] - b[0], a[1] - b[1]) > self.two_apart_m for a in pts for b in pts):
            if now >= self.ambiguous_until:
                self.counts['two_robots'] += 1
            self.ambiguous_until = now + self.ambiguous_s
        if now < self.ambiguous_until:
            self.out = {}
            return []
        self._occluded_track(now)
        self._hidden_track(now)
        self._far_track(now)
        self.out = {k: v for k, v in self.out.items() if now - v['seen'] <= self.hold_s}
        # Reported as fresh while held: the Pi detector runs at ~1-2 Hz and the Hunter/Evader only take tracks seen
        # in the last 0.3 s. The position is the last detection's (v = 0); the hold (1 s) bounds how stale it gets.
        return [dict(v, seen=round(now, 3)) for v in self.out.values()]

    def _far_track(self, now):
        if len(self.far) < 2:
            return
        last = self.far[-1]
        lb = math.atan2(last[2][1], last[2][0])
        if any(abs(math.remainder(math.atan2(r[2][1], r[2][0]) - lb, 2 * math.pi)) < self.bearing for r in self.far[:-1]):
            self._track('cam_far', last[3], last[0])

    def _track(self, tid, p, t, vx=0., vy=0.):
        self.out[tid] = dict(id=tid, x=round(p[0], 3), y=round(p[1], 3), vx=vx, vy=vy, seen=round(t, 3),
                             length=.4, width=.3, moving_for=0.)

    def _off_face(self, p, lens, i):
        """Push p along the line of sight until it is face_gap_m off box i (behind it)."""
        box = self.boxes[i]
        if box_gap(p, box) >= self.face_gap_m:
            return p
        dx, dy = p[0] - lens[0], p[1] - lens[1]
        n = math.hypot(dx, dy) or 1.
        ux, uy = dx / n, dy / n
        q = p
        for _ in range(40):
            q = (q[0] + .02 * ux, q[1] + .02 * uy)
            if box_gap(q, box) >= self.face_gap_m:
                break
        return q

    def _occluded_track(self, now):
        recent = [r for r in self.occluded if now - r[0] <= self.confirm_s]
        if len(recent) < 2:
            return
        last = recent[-1]
        lb = math.atan2(last[2][1], last[2][0])
        support = [r for r in recent[:-1] if abs(math.remainder(math.atan2(r[2][1], r[2][0]) - lb, 2 * math.pi)) < self.bearing]
        if support:
            self._track('cam_occluded', self._off_face(last[3], last[1], last[4]), last[0])

    def _hidden_track(self, now):
        by_box = {}
        for r in self.occluded:
            by_box.setdefault(r[4], []).append(r)
        for i, rays in by_box.items():
            if len(rays) < self.min_rays:
                continue
            lenses = [r[1] for r in rays]
            if max(math.hypot(a[0] - b[0], a[1] - b[1]) for a in lenses for b in lenses) < self.min_baseline_m:
                continue
            res = crossing([(r[1], r[2]) for r in rays])
            if res is None:
                continue
            p, miss, cond = res
            if miss > self.max_miss_m or cond < self.min_condition:
                continue
            box = self.boxes[i]
            last = rays[-1]
            ahead = (p[0] - last[1][0]) * last[2][0] + (p[1] - last[1][1]) * last[2][1]
            entry = ray_box_entry(last[1], last[2], box, self.inflate_m)
            if entry is None or ahead <= entry or box_gap(p, box) > self.behind_m:
                continue
            self.counts['hidden'] += 1
            self._track(f'cam_hidden_{i}', self._off_face(p, last[1], i), last[0])
