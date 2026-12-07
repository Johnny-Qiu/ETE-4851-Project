"""Hunter search by what our LiDAR has not seen yet (pure Python, no ROS).

The field is a grid of cells where a hidden Evader could be parked. A cell is cleared once our LiDAR has had a clear
line to it inside detection range and inside its field of view (front half for our car). Known covers (posts from
the posts file, cinder blocks as the tracker reports them) cast shadows; cells in a shadow stay unknown. The next
viewpoint is the one that clears the most unknown cells per second of driving, facing them, so the Hunter goes
straight to the shadows of the covers it can see from the origin instead of spiralling. Cells hidden from the origin
(the Hunter's spawn, which a hiding Evader plans against) by a cover weigh shadow_weight; open ground that is
merely out of range weighs 1.

Viewpoints look outward: a cell counts for a viewpoint only if it is at least inner_margin further from the origin
than the viewpoint. Finding a hidden Evader from outside it starts an equal-speed tail chase toward the centre that
the Hunter loses (match2d, differential-drive opponent); from the inside the Hunter is already across its escape.

Strategy shapes, not measurements: cell size, detection range margin, cover inflation, candidate spacing.
"""
import math

from .event_common import BOUND, wrap


def _corners(b):
    x, y, yaw, L, W = b
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * d, y + s * a + c * d) for a, d in ((L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2), (L / 2, -W / 2))]


def _seg_hits_box(a, b, box):
    cx, cy, yaw, L, W = box
    c, s = math.cos(-yaw), math.sin(-yaw)
    x0, y0 = (a[0] - cx) * c - (a[1] - cy) * s, (a[0] - cx) * s + (a[1] - cy) * c
    x1, y1 = (b[0] - cx) * c - (b[1] - cy) * s, (b[0] - cx) * s + (b[1] - cy) * c
    hx, hy = L / 2, W / 2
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


def as_box(cover, default=.45):
    """Cover as (x, y, yaw, length, width): a 5-tuple, a posts-file dict, or a bare (x, y)."""
    if isinstance(cover, dict):
        return (*cover['center'][:2], cover.get('yaw', 0.), cover.get('width_m', .8), cover.get('depth_m', .4))
    if len(cover) >= 5:
        return tuple(float(v) for v in cover[:5])
    return (float(cover[0]), float(cover[1]), 0., default, default)


class SearchMap:
    def __init__(self, covers=(), cell=.5, margin=.5, axis_margin=.4, inflate=.15, view_spacing=1.5,
                 shadow_weight=8., same_cover_m=.6, inner_margin=.5):
        # Cells an Evader centre can occupy: inside the field, wholly in one zone (rule), not inside a cover.
        self.cell, self.inflate, self.view_spacing = cell, inflate, view_spacing
        self.shadow_weight, self.same_cover_m, self.inner_margin = shadow_weight, same_cover_m, inner_margin
        self.covers = []
        n = int((BOUND - margin) / cell)
        self.cells = [(i * cell, j * cell) for i in range(-n, n + 1) for j in range(-n, n + 1)
                      if abs(i * cell) >= axis_margin and abs(j * cell) >= axis_margin]
        self.weight = [1.] * len(self.cells)
        self.unseen = set()
        for c in covers:
            self.covers.append(as_box(c))
        self._weigh(self.covers)
        self.reset()

    def reset(self):
        self.unseen = {k for k, p in enumerate(self.cells) if not self._in_cover(p)}

    def _weigh(self, covers):
        """Cells in these covers' shadows as seen from the origin get shadow_weight."""
        shadows = self._shadows((0., 0.), 2 * BOUND, covers)
        for k, p in enumerate(self.cells):
            if not self._visible((0., 0.), p, shadows):
                self.weight[k] = self.shadow_weight

    def _in_cover(self, p, pad=.25):
        for b in self.covers:
            c, s = math.cos(-b[2]), math.sin(-b[2])
            dx, dy = p[0] - b[0], p[1] - b[1]
            if abs(dx * c - dy * s) <= b[3] / 2 + pad and abs(dx * s + dy * c) <= b[4] / 2 + pad:
                return True
        return False

    def add_cover(self, box, viewer=None, reopen_m=3.):
        """Add a cover (e.g. a cinder block track); a repeat within same_cover_m of a known one is ignored. Cells
        within reopen_m behind it (seen from `viewer`) may have been cleared before we knew it was there: they
        become unknown again."""
        if any(math.hypot(box[0] - b[0], box[1] - b[1]) < self.same_cover_m for b in self.covers):
            return False
        self.covers.append(box)
        self._weigh([box])
        if viewer is not None:
            shadows = self._shadows(viewer, reopen_m + math.hypot(box[0] - viewer[0], box[1] - viewer[1]), [box])
            for k, p in enumerate(self.cells):
                if math.hypot(p[0] - box[0], p[1] - box[1]) < reopen_m and not self._in_cover(p) and \
                        not self._visible(viewer, p, shadows):
                    self.unseen.add(k)
        return True

    def _shadows(self, o, rng, covers=None):
        """Covers that can occlude from o: (bearing, half angle, nearest distance, inflated box)."""
        out = []
        i = self.inflate
        for b in (self.covers if covers is None else covers):
            box = (b[0], b[1], b[2], b[3] + 2 * i, b[4] + 2 * i)
            d = math.hypot(b[0] - o[0], b[1] - o[1])
            if d - math.hypot(box[3], box[4]) / 2 > rng:
                continue
            pts = _corners(box)
            ac = math.atan2(b[1] - o[1], b[0] - o[0])
            rel = [wrap(math.atan2(p[1] - o[1], p[0] - o[0]) - ac) for p in pts]
            near = min(math.hypot(p[0] - o[0], p[1] - o[1]) for p in pts)
            if d < math.hypot(box[3], box[4]) / 2:   # we are inside the inflated cover: it hides nothing useful
                continue
            out.append((ac + (max(rel) + min(rel)) / 2, (max(rel) - min(rel)) / 2, near, box))
        return out

    def _visible(self, o, p, shadows):
        a = math.atan2(p[1] - o[1], p[0] - o[0])
        d = math.hypot(p[0] - o[0], p[1] - o[1])
        for ac, half, near, box in shadows:
            if d > near and abs(wrap(a - ac)) <= half and _seg_hits_box(o, p, box):
                return False
        return True

    def update(self, sensor, heading, rng, fov=2 * math.pi):
        """Clear the unknown cells our LiDAR at `sensor`, facing `heading`, sees now. Returns how many."""
        shadows = self._shadows(sensor, rng)
        cleared = []
        for k in self.unseen:
            p = self.cells[k]
            if math.hypot(p[0] - sensor[0], p[1] - sensor[1]) > rng:
                continue
            if fov < 2 * math.pi - 1e-6 and abs(wrap(math.atan2(p[1] - sensor[1], p[0] - sensor[0]) - heading)) > fov / 2:
                continue
            if self._visible(sensor, p, shadows):
                cleared.append(k)
        self.unseen.difference_update(cleared)
        return len(cleared)

    def gain(self, view, rng, sample, fov=2 * math.pi):
        """Unknown cells (of `sample`) visible from `view`, and the heading that sees most of them: the bearing to
        their centroid (with a narrow field of view, only the cells within fov of that heading count)."""
        shadows = self._shadows(view, rng)
        r_in = math.hypot(*view) + self.inner_margin if self.inner_margin is not None else -1.
        hit = [(p, w) for p, w in sample if math.hypot(*p) >= r_in and math.hypot(p[0] - view[0], p[1] - view[1]) <= rng
               and self._visible(view, p, shadows)]
        if not hit:
            return 0., 0.
        tw = sum(w for _, w in hit)
        cx, cy = sum(p[0] * w for p, w in hit) / tw, sum(p[1] * w for p, w in hit) / tw
        yaw = math.atan2(cy - view[1], cx - view[0])
        if fov < 2 * math.pi - 1e-6:
            hit = [(p, w) for p, w in hit if abs(wrap(math.atan2(p[1] - view[1], p[0] - view[0]) - yaw)) <= fov / 2]
        return sum(w for _, w in hit), yaw

    def unseen_sample(self, sample_max=None):
        """[(cell, weight)] of unknown cells, every n-th if sample_max is given."""
        ks = sorted(self.unseen)
        step = max(1, len(ks) // sample_max) if sample_max else 1
        return [(self.cells[k], self.weight[k] * step) for k in ks[::step]]

    def next_view(self, pose, rng, speed, fov=2 * math.pi, sample_max=160, shortlist=12, turn_s_per_rad=1.,
                  max_radius=None):
        """Best viewpoint (x, y, yaw) by unknown cells cleared per second of travel, or None if nothing is unknown.

        Candidates on a grid clear of covers; rough score without occlusion picks a shortlist, then occlusion
        decides. With a narrow field of view the gain counts only the cells within fov of the chosen heading.
        """
        if not self.unseen:
            return None
        sample = self.unseen_sample(sample_max)
        m = int((BOUND - 1.) / self.view_spacing)
        views = [(i * self.view_spacing, j * self.view_spacing) for i in range(-m, m + 1) for j in range(-m, m + 1)]
        views = [v for v in views if not self._in_cover(v, .6) and (max_radius is None or math.hypot(*v) <= max_radius)]

        def travel(v):
            d = math.hypot(v[0] - pose[0], v[1] - pose[1])
            turn = abs(wrap(math.atan2(v[1] - pose[1], v[0] - pose[0]) - pose[2])) if d > .5 else 0.
            return d / speed + turn_s_per_rad * turn

        r_in = (lambda v: math.hypot(*v) + self.inner_margin) if self.inner_margin is not None else (lambda v: -1.)
        rough = sorted(views, key=lambda v: -sum(w for p, w in sample if math.hypot(*p) >= r_in(v)
                                                 and math.hypot(p[0] - v[0], p[1] - v[1]) <= rng) / (travel(v) + 2.))
        best = None
        for v in rough[:shortlist]:
            n, yaw = self.gain(v, rng, sample, fov)
            score = n / (travel(v) + 2.)
            if n and (best is None or score > best[0]):
                best = (score, (v[0], v[1], yaw))
        return None if best is None else best[1]
