"""Over-the-block camera: a sim UPPER BOUND on spotting a parked opponent that shows above a cinder block.

Our front camera lens is 0.205 m up and a flat block is 0.194 m tall (7 5/8 in), so a robot taller than the block
can show a thin strip above the block's far top edge. The geometry is in johnny/config/camera_geometry.json. The
detector this stands in for is not built: it locks onto the block's top edge and watches for something that rides
along with the block while the Hunter moves sideways, so it needs parallax.

When the camera fires, the Hunter gets the parked opponent as an ordinary stationary track, for as long as the
opponent stays parked within `stay_m` of where it was seen. This is optimistic in three ways: no false alarms,
detection is certain once the gates pass, and the track ends exactly when the opponent leaves. Gates:

- the opponent is parked (|v| < 0.05 m/s), with at least one block and no post on the line from our lens;
- it is inside the front camera's 72 deg field of view;
- the strip above the block mask, at the opponent's near face, is at least `min_px` tall (vertical focal 499 px);
- while those three gates held (breaks up to `grace_s` allowed: the detector keeps its track through a short turn
  out of view), our lens moved at least `parallax_m` sideways to the line of sight.

height_m='oracle' is the ceiling: from its placement at 1:00 on, the Hunter knows where the opponent is parked
whenever that is within `oracle_block_m` of a block (the only places the camera could ever reveal it).

What the Hunter does with the fix matters more than the fix (first run, 2026-12-07): charging a parked opponent from
the centre at 1:03 flushes it early with a long head start. AmbushHunter instead parks in the block's shadow on the
centre side (the opponent's LiDAR, below the block top, cannot see it there) and waits for it to come out.
"""
import math

from dataclasses import replace

from robot_navigation.event_common import Decision, Track, zone

CAMERA_H = 0.205      # m, lens height (camera_geometry.json)
BLOCK_H = 0.194       # m, 7 5/8 in, block lying flat
FOCAL_Y = 499.        # px, vertical focal at 640x360
LENS_X = 0.17         # m, front lens ahead of the car centre
HFOV_DEG = 72.
IN = 0.0254


def ray_exit(o, u, box):
    """Distance along the unit ray o + t*u to where it LEAVES an oriented box; None if it misses."""
    cx, cy, yaw, L, W = box
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy = o[0] - cx, o[1] - cy
    p = (ox * c + oy * s, -ox * s + oy * c)
    d = (u[0] * c + u[1] * s, -u[0] * s + u[1] * c)
    t0, t1 = -math.inf, math.inf
    for i, h in ((0, L / 2), (1, W / 2)):
        if abs(d[i]) < 1e-12:
            if abs(p[i]) > h:
                return None
            continue
        a, b = (-h - p[i]) / d[i], (h - p[i]) / d[i]
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    return t1 if t1 >= t0 and t1 > 0 else None


class OverBlockCamera:
    def __init__(self, height_m, min_px=4., parallax_m=0.3, stay_m=0.3, spawn_s=60., grace_s=1., oracle_block_m=1.5):
        self.oracle = height_m == 'oracle'
        self.height = None if self.oracle else float(height_m)
        self.min_px, self.parallax_m, self.stay_m, self.spawn_s = min_px, parallax_m, stay_m, spawn_s
        self.grace_s, self.oracle_block_m = grace_s, oracle_block_m
        self.run_start = None     # lens position when the current in-view run began
        self.last_in_view = -math.inf
        self.fix = None           # (x, y) where the parked opponent was spotted
        self.first = None         # time of the first fix (for reports)
        self.strip_px = None      # last strip size in view (for reports)

    def strip(self, lens, target, length, blocks, posts):
        """Pixels of the target above the block mask, or None if no block is in the way / a post hides it."""
        dx, dy = target[0] - lens[0], target[1] - lens[1]
        dist = math.hypot(dx, dy)
        u = (dx / dist, dy / dist)
        near = max(0.3, dist - length / 2)          # the opponent's near face, roughly
        seg_end = (lens[0] + u[0] * near, lens[1] + u[1] * near)
        from match2d import seg_hits_box            # local import: match2d imports this module
        if any(seg_hits_box(lens, seg_end, p) for p in posts):
            return None
        mask = None
        for b in blocks:
            if not seg_hits_box(lens, seg_end, b):
                continue
            t = ray_exit(lens, u, b)
            if t is None:
                continue
            z = CAMERA_H - (CAMERA_H - BLOCK_H) * near / max(t, 1e-3)   # grazing line over the far top edge
            mask = z if mask is None else max(mask, z)
        if mask is None:
            return None
        return FOCAL_Y * (self.height - mask) / near

    def update(self, now, hunter, evader, posts, blocks):
        """Return a Track for the parked opponent if the camera knows where it is, else None."""
        parked = evader.active and abs(evader.v) < 0.05
        if self.fix is not None and (not parked or math.hypot(evader.pose[0] - self.fix[0],
                                                              evader.pose[1] - self.fix[1]) > self.stay_m):
            self.fix = None
        if self.fix is None and parked:
            if self.oracle:
                if now >= self.spawn_s and any(math.hypot(b[0] - evader.pose[0], b[1] - evader.pose[1]) < self.oracle_block_m
                                               for b in blocks):
                    self.fix = evader.pose[:2]
            else:
                x, y, yaw = hunter.pose
                lens = (x + LENS_X * math.cos(yaw), y + LENS_X * math.sin(yaw))
                bearing = math.atan2(evader.pose[1] - lens[1], evader.pose[0] - lens[0])
                px = None
                if abs(math.remainder(bearing - yaw, 2 * math.pi)) <= math.radians(HFOV_DEG) / 2:
                    px = self.strip(lens, evader.pose[:2], evader.cfg.length, blocks, posts)
                if px is not None and px >= self.min_px:
                    self.strip_px = px
                    if now - self.last_in_view > self.grace_s:
                        self.run_start = None
                    self.last_in_view = now
                    if self.run_start is None:
                        self.run_start = lens
                    mx, my = lens[0] - self.run_start[0], lens[1] - self.run_start[1]
                    if abs(mx * math.sin(bearing) - my * math.cos(bearing)) >= self.parallax_m:
                        self.fix = evader.pose[:2]
            if self.fix is not None and self.first is None:
                self.first = now
        if self.fix is None:
            return None
        return Track('evader_cam', self.fix[0], self.fix[1], seen=now, yaw=evader.pose[2],
                     length=evader.cfg.length, width=evader.cfg.width)


class AmbushHunter:
    """Wraps the Hunter. With a camera fix behind a known block and no LiDAR track: drive to the block's shadow on
    the side away from the opponent and wait there, nose to the block, until the opponent shows on our LiDAR;
    everything else is the wrapped Hunter. A fix not behind a block (oracle: posts, open ground) is left to it."""

    def __init__(self, inner, blocks, near_m=1.5, behind_m=0.55):
        self.inner, self.blocks, self.near_m, self.behind_m = inner, list(blocks), near_m, behind_m
        self.waiting = None   # the camera fix we are waiting at

    def __getattr__(self, k):
        return getattr(self.inner, k)

    def tick(self, o):
        cam = [t for t in o.tracks if t.id == 'evader_cam']
        real = [t for t in o.tracks if 0 <= o.now - t.seen < .3 and not t.known_post and not t.grey_block
                and t.id != 'evader_cam']
        if not cam and self.waiting is not None and not real:
            # It moved off its spot: chase where it was (the Hunter's own lost-target memory), round the block.
            self.inner.lost = self.waiting
            self.inner.hidden_zone.setdefault(self.waiting.id, zone(self.waiting.xy))
        if not cam or real or o.now < self.inner.start_s or self.inner.shots:
            self.waiting = None
            return self.inner.tick(o)
        fx, fy = cam[0].xy
        b = min(self.blocks, key=lambda b: math.hypot(b[0] - fx, b[1] - fy))
        d = math.hypot(b[0] - fx, b[1] - fy)
        if d > self.near_m:
            return self.inner.tick(o)
        self.waiting = replace(cam[0], seen=o.now)
        ux, uy = (b[0] - fx) / d, (b[1] - fy) / d
        # Past the block's far face (half its extent along u) by behind_m, plus half our length.
        half = abs(ux * math.cos(b[2]) + uy * math.sin(b[2])) * b[3] / 2 + abs(-ux * math.sin(b[2]) + uy * math.cos(b[2])) * b[4] / 2
        r = half + self.behind_m + self.inner.length / 2
        gx, gy = b[0] + ux * r, b[1] + uy * r
        if math.hypot(o.pose[0] - gx, o.pose[1] - gy) < 0.3:
            return Decision('AMBUSH', velocity=(0., 0.))
        return Decision('AMBUSH', goal=(gx, gy, math.atan2(-uy, -ux)))
