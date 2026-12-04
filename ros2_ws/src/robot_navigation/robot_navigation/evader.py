"""Event 3 Evader strategy core. See event_common.py for shared types and geometry.

States: DEPLOY (DEPLOY_ALIGN / DEPLOY_APPROACH for forward-only starts) -> HIDE -> FLEE -> DONE.

Rules this follows (STRATEGY.md section 1): whole robot inside one zone; stationary for 1 min from arrival unless
discovered; if undiscovered, leave within 1 min after the stationary minute; win by breaking the plane of the
diagonally opposite zone before 3:00.

Decisions, all tunable in the constructor:
- SCAN (first scan_s at the origin, match start only): collect the cinder blocks the LiDAR tracker reports
  (grey_block tracks with yaw/length/width) and add them to the covers given at construction.
- Hide pose ('shadow' mode): behind each cover, a grid of parking poses (distance behind, lateral offset, heading),
  at least hide_gap from the cover. Each is scored by the fraction of our body (corners plus a 3x3 grid) hidden from
  the Hunter's spawn (spawn_views: the origin and a 1 m ring around it, i.e. its first moves) by the covers, worst
  case over parking
  errors (park_error: 7 cm sideways, 0.1 rad). The last 1.2 m of the approach must be clear, so the car parks
  nose toward the cover; FLEE then starts with FLEE_BACKOUT, reversing straight out backout_m. The best hidden fraction wins;
  distance from the origin and a straight exit only break ties. A cinder block hides us best when its long
  (16 in) face points at the origin. Assumes the Hunter's LiDAR is below the 8 in block height.
- HIDE -> FLEE: in the stationary minute only when discovered (Hunter approaching us for >= 1 s, or within
  close_radius). After it: when discovered, when the best escape route has a time margin over the Hunter of at
  least go_margin_s, when the Hunter has not been seen for unseen_go_s after 1:00 + its start delay, or at the
  leave deadline.
- FLEE route: straight routes, direct or via a side-zone point, to goals inside the safe zone. Each is scored by
  its worst time margin: Hunter time to a route point (minus capture radius) minus our time to it. Worst-case
  pursuit, so it needs no Hunter velocity. Replanned every replan_s, with hysteresis.
"""
import math

from .event_common import Decision, distance, inside, wrap, zone


def _box(cover, default_size):
    """Cover as (x, y, yaw, length, width); bare (x, y) gets a conservative square of default_size."""
    if len(cover) >= 5:
        return tuple(float(v) for v in cover[:5])
    return (float(cover[0]), float(cover[1]), 0., default_size, default_size)


def _box_corners(b):
    x, y, yaw, L, W = b
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * d, y + s * a + c * d) for a, d in ((L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2), (L / 2, -W / 2))]


def _seg_hits_box(a, b, box, inflate=0.):
    cx, cy, yaw, L, W = box
    c, s = math.cos(-yaw), math.sin(-yaw)
    x0, y0 = (a[0] - cx) * c - (a[1] - cy) * s, (a[0] - cx) * s + (a[1] - cy) * c
    x1, y1 = (b[0] - cx) * c - (b[1] - cy) * s, (b[0] - cx) * s + (b[1] - cy) * c
    hx, hy = L / 2 + inflate, W / 2 + inflate
    t0, t1 = 0., 1.
    for p, q in ((x0 - x1, x0 + hx), (x1 - x0, hx - x0), (y0 - y1, y0 + hy), (y1 - y0, hy - y0)):
        if p == 0:
            if q < 0:
                return False
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return False
    return True


class Evader:
    def __init__(self, covers=(), speed=1.5, align_radius=None, straight_approach=False,
                 hide_mode='shadow', hide_gap=.15, hide_offset=1.0, unknown_cover_size=.45,
                 scan_s=1.0, spawn_views=((0., 0.),) + tuple((math.cos(i * math.pi / 4), math.sin(i * math.pi / 4)) for i in range(8)),
                 park_error=(.07, .10),
                 car_length=.40, car_width=.30, max_escape=11., escape_weight=-.8,
                 sensor_range=10., threat_radius=4., close_radius=2., go_margin_s=1.5, unseen_go_s=0.,
                 leave_margin_s=5., capture_radius=.8, hunter_speed=None, replan_s=.5, hysteresis_s=.3):
        # hide_mode 'shadow' (scored poses behind covers, see module doc) or 'radial' (original: hide_offset m
        # beyond the cover centre, facing the origin). hide_gap: min footprint-to-cover clearance (Nav2 inflation
        # 0.45 m makes the cost high this close, not lethal). unknown_cover_size: square assumed for bare (x, y).
        self.speed = speed
        self.hunter_speed = hunter_speed or speed
        self.car = (car_length, car_width)
        self.sensor_range, self.threat_radius, self.close_radius = sensor_range, threat_radius, close_radius
        self.go_margin_s, self.unseen_go_s, self.leave_margin_s = go_margin_s, unseen_go_s, leave_margin_s
        self.capture_radius, self.replan_s, self.hysteresis_s = capture_radius, replan_s, hysteresis_s
        self.max_escape, self.escape_weight = max_escape, escape_weight
        self.boxes = [_box(c, unknown_cover_size) for c in covers]
        self.spawn_views, self.scan_s, self.scan_until, self.scanned = tuple(spawn_views), scan_s, None, {}
        self.park_error = park_error  # (lateral m, yaw rad) the hide must tolerate: Nav2 goal tolerance
        self.backout_m, self.backout_speed, self.backout_from = .7, .5, None
        self.hide_mode, self.hide_gap, self.hide_offset = hide_mode, hide_gap, hide_offset
        self.hide, self.hide_yaw = self._choose_hide(hide_mode, hide_gap, hide_offset)
        self.hidden = self.hidden_fraction(*self.hide, self.hide_yaw)
        self.home = zone(self.hide)
        self.state = 'DEPLOY'
        self.arrive = None
        self.last_route = -math.inf
        self.route = []
        self.route_score = -math.inf
        self.discovery_since = None
        self.approach_s = 0.
        self.flee_reason = None
        self.last_hunter = None   # (time, x, y)
        self.align_radius = align_radius
        self.align_goal = None
        self.align_active = False
        self.align_done = align_radius is None
        self.approach_done = align_radius is None or not straight_approach
        self.deploy_speed_limit = .4 if straight_approach else None

    # ------------------------------------------------------------------ hide spot
    def _pose_ok(self, x, y, yaw):
        fp = _box_corners((x, y, yaw, *self.car))
        if any(not inside(p, .5) for p in fp):
            return False
        if len({(p[0] > 0, p[1] > 0) for p in fp}) != 1 or min(min(abs(p[0]), abs(p[1])) for p in fp) < .25:
            return False  # whole robot inside one zone, with margin
        if abs(x) + abs(y) + .6 > self.max_escape:
            return False
        return not any(_seg_hits_box(fp[i], fp[(i + 1) % 4], b, .05) for b in self.boxes for i in range(4))

    def body_points(self, x, y, yaw):
        L, W = self.car
        c, s_ = math.cos(yaw), math.sin(yaw)
        local = [(a * L / 2, d * W / 2) for a in (-1, 0, 1) for d in (-1, 0, 1)]
        local += [(a * L / 2 * .999, d * W / 2 * .999) for a in (-1, 1) for d in (-1, 1)]
        return [(x + c * a - s_ * d, y + s_ * a + c * d) for a, d in local]

    def hidden_fraction(self, x, y, yaw, views=None):
        """Share of (spawn viewpoint, body point) rays blocked by a cover."""
        views = views or self.spawn_views
        pts = self.body_points(x, y, yaw)
        blocked = sum(any(_seg_hits_box(v, p, b) for b in self.boxes) for v in views for p in pts)
        return blocked / (len(views) * len(pts))

    def robust_hidden(self, x, y, yaw):
        """Worst hidden fraction over parking errors (sideways to the origin ray, and heading)."""
        dl, dy = self.park_error
        r = math.hypot(x, y) or 1.
        nx, ny = -y / r, x / r
        poses = [(x, y, yaw), (x + nx * dl, y + ny * dl, yaw), (x - nx * dl, y - ny * dl, yaw),
                 (x, y, yaw + dy), (x, y, yaw - dy)]
        return min(self.hidden_fraction(*p) for p in poses)

    def approach_clear(self, x, y, yaw, length=1.2, inflate=.25):
        """The last `length` m of a forward approach to this pose (straight along its heading) misses every cover."""
        start = (x - length * math.cos(yaw), y - length * math.sin(yaw))
        return not any(_seg_hits_box(start, (x, y), b, inflate) for b in self.boxes)

    def nose_blocked(self, pose, length=.8, inflate=.2):
        ahead = (pose[0] + length * math.cos(pose[2]), pose[1] + length * math.sin(pose[2]))
        return any(_seg_hits_box(pose[:2], ahead, b, inflate) for b in self.boxes)

    def _clear_of_covers(self, x, y, yaw, gap):
        fp = _box_corners((x, y, yaw, *self.car))
        return not any(_seg_hits_box(fp[i], fp[(i + 1) % 4], b, gap) for b in self.boxes for i in range(4))

    def _shadow_candidates(self, b, gap):
        x, y, yaw, bl, bw = b
        r = math.hypot(x, y)
        if r < 1.:
            return []
        ux, uy = x / r, y / r                       # ray from the origin through the cover
        ray = math.atan2(uy, ux)
        yaws = {round(wrap(a), 4) for a in (ray, ray + math.pi, ray + math.pi / 2, ray - math.pi / 2,
                                            yaw, yaw + math.pi, yaw + math.pi / 2, yaw - math.pi / 2)}
        out = []
        for hy in yaws:
            for lat in (-.15, -.075, 0., .075, .15):
                for back in [.2 + .05 * i for i in range(17)]:   # first clear pose behind the cover, then two more
                    px, py = x + ux * back - uy * lat, y + uy * back + ux * lat
                    if self._clear_of_covers(px, py, hy, gap):
                        out += [(px + ux * k, py + uy * k, hy) for k in (0., .1, .2)]
                        break
        return out

    def _choose_hide(self, mode, gap, offset):
        cands = []
        for b in self.boxes:
            x, y = b[0], b[1]
            if mode == 'radial':
                n = math.hypot(x, y)
                if n:
                    cands.append((x + offset * x / n, y + offset * y / n, math.atan2(-y, -x)))
            else:
                cands += self._shadow_candidates(b, gap)
        best = None
        for x, y, yaw in cands:
            if not self._pose_ok(x, y, yaw) or (mode != 'radial' and not self.approach_clear(x, y, yaw)):
                continue
            hidden = 1. if mode == 'radial' else self.robust_hidden(x, y, yaw)
            # Tie-breaks only: a little for distance (Hunter arrives later), a little for a heading that leaves
            # sideways or toward the safe zone instead of straight back into the cover.
            out = math.atan2(y, x)
            exit_ok = 1. - abs(math.cos(wrap(yaw - out)))
            # escape_weight -0.8 -> +0.08 per m from the origin: a farther shadow survives more Hunter movement
            # (sim: 11.7 % -> 19-21 % Evader wins); hidden fraction still decides between near-equal distances.
            score = round(hidden, 2) - self.escape_weight * .1 * (abs(x) + abs(y)) + .01 * exit_ok
            if best is None or score > best[0]:
                best = (score, (x, y), yaw)
        if best is None:  # no usable cover: explicit exposed fallback in the inner half, facing the origin
            return (3.5, 3.5), math.atan2(-3.5, -3.5)
        return best[1], best[2]

    def add_scanned_covers(self, tracks):
        """Grey-block tracks seen during SCAN become covers (replacing any given cover within 0.3 m)."""
        for t in tracks:
            if t.grey_block:
                self.scanned[t.id] = (t.x, t.y, t.yaw, t.length, t.width)

    def _finish_scan(self):
        if not self.scanned:
            return
        new = list(self.scanned.values())
        self.boxes = [b for b in self.boxes if all(math.hypot(b[0] - n[0], b[1] - n[1]) > .3 for n in new)] + new
        self.hide, self.hide_yaw = self._choose_hide(self.hide_mode, self.hide_gap, self.hide_offset)
        self.hidden = self.hidden_fraction(*self.hide, self.hide_yaw)
        self.home = zone(self.hide)

    # ------------------------------------------------------------------ deployment (forward-only starts)
    def deployment_alignment(self, o):
        """Short forward arc goals warm-start a backwards-facing deployment.

        Nav2 plans/collision-checks every waypoint; no direct blind arc command.
        Complete each at measured rest before handing off the next goal.
        """
        if self.align_done:
            return None
        if self.align_goal is not None:
            if not (distance(o.pose, self.align_goal) < .15 and abs(wrap(o.pose[2] - self.align_goal[2])) < .15
                    and abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05):
                return self.align_goal
            self.align_goal = None
        bearing = math.atan2(self.hide[1] - o.pose[1], self.hide[0] - o.pose[0])
        error = wrap(bearing - o.pose[2])
        if abs(error) <= (math.pi / 4 if self.align_active else math.pi / 2):
            self.align_done = True
            return None
        self.align_active = True
        sign = 1 if error > 0 else -1
        sweep = sign * min(math.pi / 2, abs(error) - math.pi / 6)
        radius = 1.5 * self.align_radius
        yaw = wrap(o.pose[2] + sweep)
        self.align_goal = (o.pose[0] + sign * radius * (math.sin(yaw) - math.sin(o.pose[2])),
                           o.pose[1] - sign * radius * (math.cos(yaw) - math.cos(o.pose[2])), yaw)
        return self.align_goal

    def deployment_approach(self, o):
        if self.approach_done:
            return None
        yaw = self.hide_yaw
        # Approach the hide in its final forward direction. Intermediate heading
        # capture is broader; the original final hide tolerances stay unchanged.
        goal = (self.hide[0] - 2 * self.align_radius * math.cos(yaw), self.hide[1] - 2 * self.align_radius * math.sin(yaw), yaw)
        if distance(o.pose, goal) < .15 and abs(wrap(o.pose[2] - yaw)) < math.pi / 3 and abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05:
            self.approach_done = True
            return None
        return goal

    # ------------------------------------------------------------------ escape routes
    def _routes(self, pose):
        sx, sy = self.home
        goals = [(-sx * a, -sy * b) for a in (.6, 1.5, 3., 5.) for b in (.6, 1.5, 3., 5.)]
        vias = [(-sx * a, sy * b) for a in (1., 3.) for b in (1.5, 4.)] + [(sx * a, -sy * b) for a in (1.5, 4.) for b in (1., 3.)]
        routes = [[g] for g in goals]
        for v in vias:
            routes += [[v, g] for g in goals if (g[0] * v[0] > 0) or (g[1] * v[1] > 0)]
        return routes

    def score_route(self, pose, route, hunter_xy):
        """(worst time margin over the route until we are in the safe zone, -travel)."""
        sx, sy = self.home
        heading = math.atan2(route[0][1] - pose[1], route[0][0] - pose[0])
        turn = abs(wrap(heading - pose[2])) * .6 / max(.3, self.speed)  # time lost turning onto the route
        worst = math.inf
        elapsed = turn
        previous = pose[:2]
        travel = 0.
        penalty = 0.
        for target in route:
            length = distance(previous, target)
            if any(_seg_hits_box(previous, target, b, .3) for b in self.boxes):
                penalty += 3.
            steps = max(1, int(length / .25))
            for i in range(1, steps + 1):
                f = i / steps
                q = (previous[0] + f * (target[0] - previous[0]), previous[1] + f * (target[1] - previous[1]))
                t_us = elapsed + f * length / self.speed
                if hunter_xy is not None:
                    worst = min(worst, max(0., distance(q, hunter_xy) - self.capture_radius) / self.hunter_speed - t_us)
                if q[0] * sx < -.2 and q[1] * sy < -.2:  # safely across: the rest of the route does not matter
                    return (worst - penalty, -(travel + f * length))
            elapsed += length / self.speed
            travel += length
            previous = target
        return (worst - penalty, -travel)

    def best_route(self, pose, hunter_xy):
        return max(((self.score_route(pose, r, hunter_xy), r) for r in self._routes(pose)), key=lambda z: z[0])

    # ------------------------------------------------------------------ main tick
    def tick(self, o):
        if o.hit_confirmed:
            return Decision('DONE', velocity=(0., 0.), result='hunter_hit')
        if o.now >= 180:
            return Decision('DONE', velocity=(0., 0.), result='timeout_hunter_wins')
        if not inside(o.pose, 0):
            return Decision('DONE', velocity=(0., 0.), result='out_of_bounds')
        hunters = [t for t in o.tracks if 0 <= o.now - t.seen < .3 and not t.known_post and not t.grey_block]
        hunter = min(hunters, key=lambda t: distance(t.xy, o.pose)) if hunters else None
        if hunter:
            self.last_hunter = (o.now, hunter.x, hunter.y)
        if self.state == 'DEPLOY' and self.scan_s > 0 and self.scan_until is None:
            self.scan_until = o.now + self.scan_s if o.now < 5. else o.now  # only at the match start
        if self.state == 'DEPLOY' and self.scan_until is not None and o.now < self.scan_until:
            self.add_scanned_covers(o.tracks)
            return Decision('SCAN', velocity=(0., 0.))
        if self.state == 'DEPLOY' and self.scan_until is not None and self.scanned is not None:
            self.add_scanned_covers(o.tracks)
            self._finish_scan()
            self.scanned = None  # scan done: choose once
        if self.state == 'DEPLOY':
            goal = (*self.hide, self.hide_yaw)
            if distance(o.pose, self.hide) < .15 and abs(wrap(o.pose[2] - goal[2])) < .15 and abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05:
                self.arrive = o.now
                self.state = 'HIDE'
            elif o.now >= 55:
                return Decision('DONE', velocity=(0., 0.), result='deployment_deadline_missed')
            else:
                align = self.deployment_alignment(o)
                if align is not None:
                    return Decision('DEPLOY_ALIGN', goal=align, speed_limit=.4)
                approach = self.deployment_approach(o)
                if approach is not None:
                    return Decision('DEPLOY_APPROACH', goal=approach, speed_limit=.6)
                return Decision(self.state, goal=goal, speed_limit=self.deploy_speed_limit)
        if self.state == 'HIDE':
            if self._should_flee(o, hunter):
                self.state = 'FLEE'
                self.backout_from = o.pose if self.nose_blocked(o.pose) else None
                self.backout_t = o.now
            else:
                return Decision('HIDE', velocity=(0., 0.))
        if self.state == 'FLEE' and getattr(self, 'backout_from', None) is not None:
            # Parked nose-in behind the cover: reverse straight out before taking a route.
            if distance(o.pose, self.backout_from) < self.backout_m and o.now - self.backout_t < 4.:
                return Decision('FLEE_BACKOUT', velocity=(-self.backout_speed, 0.))
            self.backout_from = None
        if self.state == 'FLEE':
            sx, sy = self.home
            if o.pose[0] * sx < 0 and o.pose[1] * sy < 0:
                return Decision('DONE', velocity=(0., 0.), result='extracted')
            hunter_xy = self._hunter_estimate(o.now)
            if not self.route or o.now - self.last_route >= self.replan_s:
                score, route = self.best_route(o.pose, hunter_xy)
                current = self.score_route(o.pose, self.route, hunter_xy) if self.route else (-math.inf, 0)
                if not self.route or score[0] > current[0] + self.hysteresis_s:
                    self.route, self.route_score = list(route), score[0]
                else:
                    self.route_score = current[0]
                self.last_route = o.now
            if len(self.route) > 1 and distance(o.pose, self.route[0]) < .5:
                self.route.pop(0)
            q = self.route[0]
            if len(self.route) == 1:  # aim past the crossing so the plane is broken with momentum
                d = math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])
                return Decision('FLEE', goal=(q[0] + .5 * math.cos(d), q[1] + .5 * math.sin(d), d), speed_limit=self.speed)
            nxt = self.route[1]
            return Decision('FLEE', goal=(*q, math.atan2(nxt[1] - q[1], nxt[0] - q[0])), speed_limit=self.speed)

    def _hunter_estimate(self, now):
        if self.last_hunter and now - self.last_hunter[0] < 5:
            return self.last_hunter[1:]
        return None if now < 60 else (0., 0.)  # unseen: assume it guards the centre (worst case)

    def _should_flee(self, o, hunter):
        """True when HIDE must end; the reason is kept in self.flee_reason (logged / shown in the sim video)."""
        reason = self._flee_reason(o, hunter)
        if reason:
            self.flee_reason = reason
        return reason is not None

    def _flee_reason(self, o, hunter):
        elapsed = o.now - self.arrive
        approaching = False
        self.approach_s = 0.
        if hunter and o.now >= 60:
            # LiDAR track of the Hunter: is its velocity pointed at us (within 30 deg)?
            dx, dy = o.pose[0] - hunter.x, o.pose[1] - hunter.y
            v = math.hypot(hunter.vx, hunter.vy)
            toward = v > .05 and (hunter.vx * dx + hunter.vy * dy) > math.cos(math.pi / 6) * v * math.hypot(dx, dy)
            if toward:
                if self.discovery_since is None:
                    self.discovery_since = o.now
            else:
                self.discovery_since = None
            self.approach_s = o.now - self.discovery_since if self.discovery_since is not None else 0.
            approaching = self.approach_s >= 1
        else:
            self.discovery_since = None  # lost sight: the 1 s must be continuous
        dist = distance(hunter.xy, o.pose) if hunter else math.inf
        if approaching:
            return 'discovered: Hunter heading at us for 1 s'
        if dist < self.close_radius:
            return 'discovered: Hunter within %.0f m' % self.close_radius
        if elapsed < 60:
            return None  # stationary minute
        escape = abs(o.pose[0]) + abs(o.pose[1]) + .6
        deadline = min(self.arrive + 120 - self.leave_margin_s, 180 - escape / self.speed - self.leave_margin_s)
        if o.now >= deadline:
            return 'leave deadline'
        if dist < self.threat_radius:
            return 'Hunter within %.0f m' % self.threat_radius
        if hunter:
            score, _ = self.best_route(o.pose, hunter.xy)
            return 'escape route open' if score[0] >= self.go_margin_s else None
        if self.unseen_go_s is not None and o.now >= 60 + self.unseen_go_s and                 (self.last_hunter is None or o.now - self.last_hunter[0] >= self.unseen_go_s):
            return 'minute over, Hunter not in view'
        return None
