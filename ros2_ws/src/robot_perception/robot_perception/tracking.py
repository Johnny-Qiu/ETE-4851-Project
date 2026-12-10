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


class ClutterFilter:
    """Hide tracks that are ground clutter (scan plane meeting uneven grass, J30 / J36 2026-12-09).

    Clutter tracks live for many seconds and "move" at up to 1 m/s as blobs swap along the arc, so age and speed do
    not separate them from a robot. Company does: ground returns come as chains of separate blobs side by side, a
    robot (or a person's two legs) stands alone.
    - chain: tracks linked by steps <= link_r; >= chain_n objects (blobs within merge_r count once) = clutter. The
      place stays marked for mark_s. Neighbours count for fresh_s after their last return (clutter flickers).
    - confirm: a track is shown after confirm_s clear of chains and marks; at once when no mark is within calm_r
      (clean ground: no delay).
    - keep: a confirmed track stays shown inside clutter, for keep_s after it was last clear (a chase must not lose its
      target at the clutter band). When its id dies, a new track within rejoin_m of where it should be, within
      rejoin_s, takes over.
    There is no "was here from the start" rule on purpose: that would hide an Evader parked in the open.
    Known posts neither count nor get hidden. Tuned on the J36 recording (car still) + match2d clutter_bench.
    """

    def __init__(self, chain_n=3, link_r=1.3, merge_r=0.4, mark_r=0.6, mark_s=3.0, fresh_s=0.3, confirm_s=1.0,
                 keep_s=15.0, rejoin_m=0.8, rejoin_s=1.0, calm_r=3.0):
        self.chain_n, self.link_r, self.merge_r = chain_n, link_r, merge_r
        self.mark_r, self.mark_s, self.fresh_s = mark_r, mark_s, fresh_s
        self.confirm_s, self.keep_s, self.rejoin_m, self.rejoin_s = confirm_s, keep_s, rejoin_m, rejoin_s
        self.calm_r = calm_r
        self.marks = []    # (x, y, t)
        self.info = {}     # id -> dict(since = clear since, ok_until, last = newest track dict)

    def _chained(self, fresh):
        """Tracks in chains of >= chain_n objects."""
        todo, out = list(fresh), []
        while todo:
            group = [todo.pop()]
            for k in group:    # grows while we walk it
                near = [q for q in todo if math.hypot(q['x'] - k['x'], q['y'] - k['y']) <= self.link_r]
                todo = [q for q in todo if q not in near]
                group.extend(near)
            objects = []
            for k in group:
                if all(math.hypot(k['x'] - o['x'], k['y'] - o['y']) > self.merge_r for o in objects):
                    objects.append(k)
            if len(objects) >= self.chain_n:
                out.extend(group)
        return out

    def filter(self, t, tracks):
        """tracks: Tracker output dicts of the scan at t. Returns the visible ones, unchanged."""
        live = {k['id'] for k in tracks}
        fresh = [k for k in tracks if not k['known_post'] and t - k['seen'] <= self.fresh_s]
        self.marks = [m for m in self.marks if t - m[2] <= self.mark_s]
        # A confirmed robot driving through a chain must not mark its own path.
        self.marks += [(k['x'], k['y'], t) for k in self._chained(fresh)
                       if t > self.info.get(k['id'], {}).get('ok_until', -math.inf)]
        out = []
        for k in tracks:
            if k['known_post']:
                out.append(k)
                continue
            v = self.info.get(k['id'])
            if v is None:
                v = self.info[k['id']] = dict(since=None, ok_until=self._inherit(t, k, live), last=k)
            v['last'] = k
            near = min((math.hypot(m[0] - k['x'], m[1] - k['y']) for m in self.marks), default=math.inf)
            if near <= self.mark_r:
                v['since'] = None
            else:
                v['since'] = t if v['since'] is None else v['since']
                if t - v['since'] >= self.confirm_s:
                    v['ok_until'] = t + self.keep_s
            if t <= v['ok_until'] or near > self.calm_r:
                out.append(k)
        self.info = {i: v for i, v in self.info.items() if i in live or t - v['last']['seen'] <= 1. + self.rejoin_s}
        return out

    def _inherit(self, t, k, live):
        for i, v in self.info.items():
            q = v['last']
            dt = t - q['seen']
            if t <= v['ok_until'] and (i not in live or dt > 0.1) and dt <= self.rejoin_s and math.hypot(
                    q['x'] + q['vx'] * dt - k['x'], q['y'] + q['vy'] * dt - k['y']) <= self.rejoin_m:
                return v['ok_until']
        return -math.inf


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
