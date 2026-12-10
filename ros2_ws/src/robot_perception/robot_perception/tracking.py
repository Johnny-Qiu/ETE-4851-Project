"""LiDAR object tracker core (STRATEGY.md building block 2). Pure Python, no ROS.

1. cluster(): split one scan (points already in the tracking frame, in scan order) into blobs where consecutive
   points are further apart than max(min_gap, gap_factor x r x angle increment).
2. Tracker.update(): constant-velocity Kalman filter per blob (state x, y, vx, vy), greedy nearest-neighbour
   association with a gate, new tracks for unmatched blobs, tracks dropped after max_unseen_s.
Output per track = the Track fields of robot_navigation/events.py (id, x, y, vx, vy, seen, yaw, length, width,
moving_for, known_post, grey_block) and nothing else, because the event code builds Track(**fields).
grey_block stays False: it needs the camera (not wired yet). The LiDAR sees one side of an object, so length/width
are lower bounds.
"""
import math


def cluster(points, ranges, increment, min_gap=0.12, gap_factor=3.0, min_points=3, max_size=1.2,
            far_min_points=None, far_range=math.inf):
    """points: [(x, y)] in scan order; ranges: matching ranges (m). Returns [dict(x, y, yaw, length, width, n)].

    A blob whose mean range is beyond far_range needs only far_min_points (default min_points): at 1 deg a 0.25 m
    car face 10-12 m out is 1-2 rays, so min_points 3 hides it until ~8 m (CoppeliaSim C8 ray audit, 2026-12-09).
    The Tracker's min_hits still needs the blob on consecutive scans before a track is reported.
    """
    blobs, cur, brs, cur_r = [], [], [], []
    for i, p in enumerate(points):
        if cur:
            q = cur[-1]
            gap = max(min_gap, gap_factor * ranges[i] * abs(increment))
            if math.hypot(p[0] - q[0], p[1] - q[1]) > gap:
                blobs.append(cur)
                brs.append(cur_r)
                cur, cur_r = [], []
        cur.append(p)
        cur_r.append(ranges[i])
    if cur:
        blobs.append(cur)
        brs.append(cur_r)
    far_min = min_points if far_min_points is None else far_min_points
    out = []
    for b, br in zip(blobs, brs):
        need = far_min if sum(br) / len(br) > far_range else min_points
        if len(b) < need:
            continue
        f = shape(b)
        if max(f['length'], f['width']) <= max_size:
            out.append(f)
    return out


def shape(pts):
    """Centroid + principal-axis extent (yaw of the long side)."""
    n = len(pts)
    cx = sum(p[0] for p in pts) / n
    cy = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - cx) ** 2 for p in pts) / n
    syy = sum((p[1] - cy) ** 2 for p in pts) / n
    sxy = sum((p[0] - cx) * (p[1] - cy) for p in pts) / n
    yaw = 0.5 * math.atan2(2 * sxy, sxx - syy)
    c, s = math.cos(yaw), math.sin(yaw)
    u = [(p[0] - cx) * c + (p[1] - cy) * s for p in pts]
    v = [-(p[0] - cx) * s + (p[1] - cy) * c for p in pts]
    return dict(x=cx, y=cy, yaw=yaw, length=max(u) - min(u), width=max(v) - min(v), n=n)


class Track:
    def __init__(self, tid, blob, t, pos_var):
        self.id = tid
        self.s = [blob['x'], blob['y'], 0.0, 0.0]
        self.P = [[pos_var, 0, 0, 0], [0, pos_var, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]
        self.t = self.seen = self.first = t
        self.hits = 1
        self.moving_for = 0.0
        self.blob = blob

    def predict(self, t, accel_sigma):
        dt = t - self.t
        if dt <= 0:
            return
        self.t = t
        s, P = self.s, self.P
        s[0] += s[2] * dt
        s[1] += s[3] * dt
        F = [[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]]
        q = accel_sigma ** 2
        Q = [[q * dt ** 4 / 4, 0, q * dt ** 3 / 2, 0], [0, q * dt ** 4 / 4, 0, q * dt ** 3 / 2],
             [q * dt ** 3 / 2, 0, q * dt ** 2, 0], [0, q * dt ** 3 / 2, 0, q * dt ** 2]]
        FP = [[sum(F[i][k] * P[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
        self.P = [[sum(FP[i][k] * F[j][k] for k in range(4)) + Q[i][j] for j in range(4)] for i in range(4)]

    def correct(self, blob, t, meas_var):
        s, P = self.s, self.P
        S = [[P[0][0] + meas_var, P[0][1]], [P[1][0], P[1][1] + meas_var]]
        det = S[0][0] * S[1][1] - S[0][1] * S[1][0]
        Si = [[S[1][1] / det, -S[0][1] / det], [-S[1][0] / det, S[0][0] / det]]
        K = [[P[i][0] * Si[0][0] + P[i][1] * Si[1][0], P[i][0] * Si[0][1] + P[i][1] * Si[1][1]] for i in range(4)]
        r = [blob['x'] - s[0], blob['y'] - s[1]]
        for i in range(4):
            s[i] += K[i][0] * r[0] + K[i][1] * r[1]
        self.P = [[P[i][j] - K[i][0] * P[0][j] - K[i][1] * P[1][j] for j in range(4)] for i in range(4)]
        self.seen = t
        self.hits += 1
        self.blob = blob

    @property
    def speed(self):
        return math.hypot(self.s[2], self.s[3])


class Tracker:
    def __init__(self, posts=(), gate=0.6, meas_sigma=0.05, accel_sigma=2.0, max_unseen_s=1.0,
                 moving_speed=0.15, min_hits=3, post_margin=0.3, field_half_m=0.0, field_margin_m=0.3):
        self.posts = list(posts)  # [{'id', 'center': [x, y], 'width_m', 'depth_m'}] in the tracking frame
        self.gate, self.meas_var, self.accel_sigma = gate, meas_sigma ** 2, accel_sigma
        self.max_unseen, self.moving_speed, self.min_hits = max_unseen_s, moving_speed, min_hits
        self.post_margin = post_margin
        # Field gate (0: off): blobs whose centre is outside the square field (half-size field_half_m, centred on the
        # tracking-frame origin) + field_margin_m are ignored, so bystanders and objects past the boundary never
        # become tracks. Needs a field-centred frame (map on the car). Safety for 12 m / 2-point clusters.
        self.field_half, self.field_margin = field_half_m, field_margin_m
        self.tracks = []
        self.next_id = 1
        self.last_t = None

    def known_post(self, x, y):
        for p in self.posts:
            r = 0.5 * math.hypot(p.get('width_m', 0.8), p.get('depth_m', 0.4)) + self.post_margin
            if math.hypot(x - p['center'][0], y - p['center'][1]) <= r:
                return True
        return False

    def in_field(self, x, y):
        return self.field_half <= 0 or max(abs(x), abs(y)) <= self.field_half + self.field_margin

    def update(self, t, blobs):
        blobs = [b for b in blobs if self.in_field(b['x'], b['y'])]
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        for tr in self.tracks:
            tr.predict(t, self.accel_sigma)
        pairs = sorted(((math.hypot(b['x'] - tr.s[0], b['y'] - tr.s[1]), i, j)
                        for i, tr in enumerate(self.tracks) for j, b in enumerate(blobs)))
        used_t, used_b = set(), set()
        for d, i, j in pairs:
            tr = self.tracks[i]
            gate = self.gate + tr.speed * max(dt, 0.1)
            if d > gate or i in used_t or j in used_b:
                continue
            tr.correct(blobs[j], t, self.meas_var)
            used_t.add(i)
            used_b.add(j)
        for j, b in enumerate(blobs):
            if j not in used_b:
                self.tracks.append(Track(f't{self.next_id}', b, t, self.meas_var))
                self.next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr.seen <= self.max_unseen]
        for tr in self.tracks:
            if tr.hits >= self.min_hits and tr.speed > self.moving_speed and tr.seen == t:
                tr.moving_for += dt
            elif tr.speed <= self.moving_speed:
                tr.moving_for = 0.0
        return self.outputs()

    def outputs(self):
        out = []
        for tr in self.tracks:
            if tr.hits < self.min_hits:
                continue
            b = tr.blob
            out.append(dict(id=tr.id, x=round(tr.s[0], 3), y=round(tr.s[1], 3), vx=round(tr.s[2], 3),
                            vy=round(tr.s[3], 3), seen=round(tr.seen, 3), yaw=round(b['yaw'], 3),
                            length=round(max(b['length'], 0.05), 3), width=round(max(b['width'], 0.05), 3),
                            moving_for=round(tr.moving_for, 2), known_post=self.known_post(tr.s[0], tr.s[1]),
                            grey_block=False))
        return out

    def predicted_points(self, horizons=(0.5, 1.0, 1.5), min_moving_s=0.5):
        """Where moving tracks will be (for a costmap layer): [(x, y)] including the current position."""
        pts = []
        for tr in self.tracks:
            if tr.hits < self.min_hits or tr.moving_for < min_moving_s:
                continue
            pts.append((tr.s[0], tr.s[1]))
            pts.extend((tr.s[0] + tr.s[2] * h, tr.s[1] + tr.s[3] * h) for h in horizons)
        return pts


class ClutterFilter:
    """Ground-clutter filter on the Tracker's output (2026-12-09, J30/J36 on grass; default OFF in tracker_node).

    On uneven grass the 16 cm scan plane meets the ground: with the car still, J36 gave ~200 short-lived ids in a
    band at ~10 m and the same few spots at 2.4-3.4 m re-born every few seconds, and J30's Hunter chased them (336
    goal changes in 63 s). Driving, J29's Evader kept a phantom 'Hunter' ~2.5 m ahead. Rules (each can be off):

    - **births** (`birth_k`): every new id adds 1 to its map cell (`cell_m`), decaying with `birth_half_life_s`.
      A track born where the 3x3 cells already hold >= `birth_k` births is clutter until it gets `escape_m` away
      from where it was born AND into a cell below `birth_k`. Ground returns re-appear in place or slide along
      their arc; a robot that drives in leaves the spot.
    - **background** (`background_s`): a track born in the first `background_s` s, while we have not moved
      `still_m`, and still within `static_m` of where it was born, is background (it was there before the match
      moved); it is dropped until it moves `static_m`. Its spot is remembered: a later track that appears there and
      stays put is background too.
    - **small near** (`near_m`, `near_min_extent_m`): inside `near_m` a robot face is many points wide; a blob
      whose median extent over its last 10 reports is below `near_min_extent_m` is ground.
    - **ego lock** (`ego_lock_s`, default 0 = off): while we drive > `ego_min_mps`, a track within `ego_range_m`
      ahead (+-`ego_bearing_deg`) whose velocity matches ours within `ego_match_mps` for `ego_lock_s` is the scan
      plane meeting the ground at a fixed distance (the J29 phantom). Off by default: a robot fleeing at our speed
      looks the same.

    filter(t, pose, tracks) takes and returns tracker output dicts; known posts always pass. `counts` per rule.
    """

    def __init__(self, cell_m=.5, birth_k=3, birth_half_life_s=60., escape_m=1., background_s=60., still_m=.3,
                 static_m=.3, background_r_m=.4, near_m=4., near_min_extent_m=.18, ego_lock_s=0., ego_min_mps=.3,
                 ego_match_mps=.25, ego_range_m=4., ego_bearing_deg=40.):
        self.cell_m, self.birth_k, self.half_life = cell_m, birth_k, birth_half_life_s
        self.escape_m, self.background_s, self.still_m = escape_m, background_s, still_m
        self.static_m, self.background_r, self.near_m, self.near_min = static_m, background_r_m, near_m, near_min_extent_m
        self.ego_lock_s, self.ego_min, self.ego_match = ego_lock_s, ego_min_mps, ego_match_mps
        self.ego_range, self.ego_bearing = ego_range_m, math.radians(ego_bearing_deg)
        self.births = {}          # cell -> (count, t of last update)
        self.info = {}            # id -> dict(born, at, clutter, ext, lock)
        self.background = []      # (x, y)
        self.t0 = self.start = self.last_pose = None
        self.ego_v = (0., 0.)
        self.counts = dict(births=0, background=0, small=0, ego=0)

    def _cell(self, x, y):
        return (math.floor(x / self.cell_m), math.floor(y / self.cell_m))

    def _births_near(self, t, x, y):
        cx, cy = self._cell(x, y)
        total = 0.
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                c, tc = self.births.get((cx + dx, cy + dy), (0., t))
                total += c * 0.5 ** ((t - tc) / self.half_life)
        return total

    def _add_birth(self, t, x, y):
        k = self._cell(x, y)
        c, tc = self.births.get(k, (0., t))
        self.births[k] = (c * 0.5 ** ((t - tc) / self.half_life) + 1., t)

    def filter(self, t, pose, tracks):
        x0, y0, yaw = pose
        if self.t0 is None:
            self.t0, self.start = t, (x0, y0)
        if self.last_pose is not None and t > self.last_pose[0]:
            dt = t - self.last_pose[0]
            v = ((x0 - self.last_pose[1]) / dt, (y0 - self.last_pose[2]) / dt)
            a = min(1., dt / .5)                  # ~0.5 s smoothing of our own velocity
            self.ego_v = (self.ego_v[0] + a * (v[0] - self.ego_v[0]), self.ego_v[1] + a * (v[1] - self.ego_v[1]))
        self.last_pose = (t, x0, y0)
        still = math.hypot(x0 - self.start[0], y0 - self.start[1]) < self.still_m
        ego_speed = math.hypot(*self.ego_v)
        out, live = [], set()
        for tr in tracks:
            if tr.get('known_post') or tr.get('grey_block'):
                out.append(tr)
                continue
            tid, x, y = tr['id'], tr['x'], tr['y']
            live.add(tid)
            e = self.info.get(tid)
            if e is None:
                busy = self.birth_k > 0 and self._births_near(t, x, y) >= self.birth_k
                bg_spot = any(math.hypot(x - bx, y - by) < self.background_r for bx, by in self.background)
                bg_now = self.background_s > 0 and still and t - self.t0 <= self.background_s
                e = self.info[tid] = dict(born=t, at=(x, y), clutter=busy, background=bg_now or bg_spot, ext=[], lock=0.,
                                          last=t)
                if self.birth_k > 0:
                    self._add_birth(t, x, y)
                if bg_now:
                    self.background.append((x, y))
            moved = math.hypot(x - e['at'][0], y - e['at'][1])
            e['ext'] = (e['ext'] + [max(tr.get('length', 0.), tr.get('width', 0.))])[-10:]
            dt, e['last'] = t - e['last'], t
            if e['clutter'] and moved >= self.escape_m and self._births_near(t, x, y) < self.birth_k:
                e['clutter'] = False
            if e['background'] and moved >= self.static_m:
                e['background'] = False
            r = math.hypot(x - x0, y - y0)
            small = self.near_m > 0 and r < self.near_m and sorted(e['ext'])[len(e['ext']) // 2] < self.near_min
            if self.ego_lock_s > 0:
                brg = abs(math.remainder(math.atan2(y - y0, x - x0) - yaw, 2 * math.pi))
                match = math.hypot(tr.get('vx', 0.) - self.ego_v[0], tr.get('vy', 0.) - self.ego_v[1]) < self.ego_match
                if ego_speed > self.ego_min and r < self.ego_range and brg < self.ego_bearing and match:
                    e['lock'] += dt
                else:
                    e['lock'] = 0.
            why = ('births' if e['clutter'] else 'background' if e['background'] else 'small' if small else
                   'ego' if self.ego_lock_s > 0 and e['lock'] >= self.ego_lock_s else None)
            if why is None:
                out.append(tr)
            else:
                self.counts[why] += 1
        for tid in [k for k, v in self.info.items() if k not in live and t - v['last'] > 5.]:
            del self.info[tid]
        return out
