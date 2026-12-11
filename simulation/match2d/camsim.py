"""Our Evader's cameras in match2d, and the LiDAR + camera fusion that turns them into one opponent track.

Camera model (johnny/config/camera_geometry.json; the detector is johnny/perception's YOLO11n, not yet measured on
the car, so the numbers below are planning guesses):
- front lens 0.17 m ahead of centre, rear lens 0.11 m behind, both 72 deg wide, lens 0.205 m up;
- `rate_hz` frames a second per camera (Pi CPU), `latency_s` from capture to the fusion;
- detection probability `p_near` out to `near_m`, falling linearly to 0 at `max_m` (a 0.3 m robot is ~16 px wide at
  8 m);
- line of sight: posts and blocks are 8 in, our lens 8.07 in: a short opponent (top at or below 8 in) is hidden by
  them like for the LiDAR (seen if its centre or any corner is clear); a tall one (`target_tall`) shows above them;
- bearing noise `sigma_b`; range noise 0.05 m + k r^2 (k = 0.009 when the robot's base is in view: ground-plane
  row; 0.010 from the box height alone, i.e. over cover).
"""
import math
import random

from robot_perception.fusion import OpponentFusion
from robot_navigation.event_common import Track, wrap

CAMERAS = (('front', .17, 0.), ('rear', -.11, math.pi))


class CameraSim:
    def __init__(self, rng, hfov_deg=72., rate_hz=5., latency_s=.15, near_m=5., max_m=9., p_near=.95, sigma_b=.01,
                 k_ground=.009, k_size=.010, target_tall=False, cameras=CAMERAS,
                 lens_h=None, target_h=None, block_h=.2032, min_px=4., focal_y=499.):
        # lens_h + target_h (m): geometric over-the-cover view instead of the tall/short flag. A target is seen over a
        # block or post (top block_h) if the strip of it above the block's grazing line is >= min_px tall.
        self.lens_h, self.target_h, self.block_h = lens_h, target_h, block_h
        self.min_px, self.focal_y = min_px, focal_y
        self.rng = rng
        self.half = math.radians(hfov_deg) / 2
        self.period, self.latency = 1. / rate_hz, latency_s
        self.near, self.max, self.p_near, self.sigma_b = near_m, max_m, p_near, sigma_b
        self.k_ground, self.k_size, self.tall = k_ground, k_size, target_tall
        self.cameras = cameras
        self.next = {name: i * self.period / len(cameras) for i, (name, _, _) in enumerate(cameras)}
        self.history = []          # (t, our pose, other pose, active)
        self.pending = []          # detections waiting out the latency

    def _p(self, r):
        if r <= self.near:
            return self.p_near
        return max(0., self.p_near * (self.max - r) / (self.max - self.near))

    def _over_cover(self, lens, target, fp, occluders, seg_hits_box):
        """True if the target's top shows >= min_px above every occluder on the line from the lens (geometry of
        overblock.OverBlockCamera.strip, lens_h / target_h from the constructor)."""
        from overblock import ray_exit
        dx, dy = target[0] - lens[0], target[1] - lens[1]
        dist = math.hypot(dx, dy)
        u = (dx / dist, dy / dist)
        half = max(math.hypot(c[0] - target[0], c[1] - target[1]) for c in fp)
        near = max(.3, dist - half)
        end = (lens[0] + u[0] * near, lens[1] + u[1] * near)
        mask = None
        for b in occluders:
            if not seg_hits_box(lens, end, b):
                continue
            t = ray_exit(lens, u, b)
            if t is None:
                continue
            z = self.lens_h - (self.lens_h - self.block_h) * near / max(t, 1e-3)
            mask = z if mask is None else max(mask, z)
        if mask is None:
            return True
        return self.focal_y * (self.target_h - mask) / near >= self.min_px

    def observe(self, now, me, other, occluders, seg_hits_box):
        """Detections (fusion dicts) that arrive at `now`."""
        self.history.append((now, me.pose, other.pose, other.active, other.footprint()))
        self.history = [h for h in self.history if now - h[0] <= self.latency + .5]
        for name, lens_x, cam_yaw in self.cameras:
            if now + 1e-9 < self.next[name]:
                continue
            self.next[name] = now + self.period
            t, pose, opp, active, fp = self.history[-1]
            if not active:
                continue
            x, y, yaw = pose
            lens = (x + lens_x * math.cos(yaw), y + lens_x * math.sin(yaw))
            r = math.hypot(opp[0] - lens[0], opp[1] - lens[1])
            bearing = wrap(math.atan2(opp[1] - lens[1], opp[0] - lens[0]) - yaw - cam_yaw)
            if abs(bearing) > self.half or self.rng.random() >= self._p(r):
                continue
            base_clear = not any(seg_hits_box(lens, opp[:2], b) for b in occluders)
            if not self.tall and not base_clear and \
                    all(any(seg_hits_box(lens, c, b) for b in occluders) for c in fp):
                continue
            k = self.k_ground if base_clear else self.k_size
            sr = .05 + k * r * r
            self.pending.append(dict(t=t, arrive=t + self.latency, camera=name, lens_x=lens_x, cam_yaw=cam_yaw,
                                     bearing=bearing + self.rng.gauss(0, self.sigma_b),
                                     range_m=max(.3, r + self.rng.gauss(0, sr)), sigma_r=sr, sigma_b=self.sigma_b))
        out = [d for d in self.pending if d['arrive'] <= now + 1e-9]
        self.pending = [d for d in self.pending if d['arrive'] > now + 1e-9]
        return out


class FusedSensing:
    """Wraps the Evader's LiDAR tracks: map tracks pass through, the opponent becomes one fused track."""

    def __init__(self, seed, target_tall=False, **camera_kw):
        self.cam = CameraSim(random.Random(f'cam/{seed}'), target_tall=target_tall, **camera_kw)
        self.fusion = OpponentFusion()
        self.last = None
        self.stats = dict(lidar=0, camera=0, both=0)

    def observe(self, now, me, other, tracks, occluders, seg_hits_box):
        dets = self.cam.observe(now, me, other, occluders, seg_hits_box)
        fused = self.fusion.update(now, me.pose, tracks, dets)
        self.last = fused
        keep = [t for t in tracks if t.known_post or t.grey_block]
        if fused is None:
            return keep
        self.stats[fused['source']] = self.stats.get(fused['source'], 0) + 1
        f = {k: v for k, v in fused.items() if k not in ('sigma_m', 'source')}
        return keep + [Track(**f)]
