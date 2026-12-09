"""Real-car game observations for robot_navigation's event_runner (EVENTS.md contract). Pure Python, no ROS.

Builds the /simulation/game_observations JSON from what the real car has:
- start: latched when the referee start is triggered (service /game/start on the car).
- tracks: robot_perception tracker output, which must be in the `map` frame; `seen` converted from ROS time to
  seconds since the start (the event code compares it with its own elapsed time).
- occupied_posts: a post is occupied when a track that is not the post itself sits within `occupied_radius` of the
  post's pocket opening point.
- tags: Event 4 docking. No tag detector on the car: with a `localizer` (robot_perception.post_fit.PostLocalizer)
  every LiDAR scan near a post fits the known U outline and gives the same fields the simulation oracle does
  (back_wall_distance_m, lateral_m, yaw_error_rad, lidar_clear); `seen` in seconds since the start, as tracks.
  Without a localizer: {} (the Trader then never docks).
- blocked_for: 0 (Nav2 blocked time not wired yet).
- hit_confirmed: latched by the operator/referee service /game/hit_confirmed.
"""
import math


class GameCore:
    def __init__(self, posts, occupied_radius=0.45, max_track_age=0.5, localizer=None):
        self.posts = posts
        self.localizer = localizer
        self.odom_pose = None     # (stamp, (x, y, yaw)) newest odom <- base_link, for tags between scans
        self.occupied_radius = occupied_radius
        self.max_track_age = max_track_age
        self.start_time = None
        self.hit = False
        self.tracks_msg = None
        self.warnings = []

    def start(self, now):
        if self.start_time is None:
            self.start_time = now
        return self.start_time

    def reset(self):
        self.start_time = None
        self.hit = False

    def confirm_hit(self):
        self.hit = True

    def set_tracks(self, msg):
        """msg: dict from /perception/tracks ({'stamp', 'frame', 'tracks'})."""
        self.tracks_msg = msg

    def tracks(self, now):
        m = self.tracks_msg
        self.warnings = []
        if not m:
            return []
        if m.get('frame') != 'map':
            self.warnings.append(f"tracks are in '{m.get('frame')}', event code needs 'map'")
            return []
        if now - float(m.get('stamp', -math.inf)) > self.max_track_age:
            self.warnings.append('tracker output is stale')
            return []
        t0 = self.start_time if self.start_time is not None else now
        out = []
        for t in m.get('tracks', []):
            t = dict(t)
            t['seen'] = round(float(t['seen']) - t0, 3)
            out.append(t)
        return out

    def set_scan(self, stamp, odom_pose, angles, ranges, lidar_xy=None):
        """One LiDAR scan as rays in base_link (post_fit.scan_to_rays) with the odom pose at its stamp."""
        if self.localizer is None:
            return
        if lidar_xy is not None:
            self.localizer.lidar = tuple(lidar_xy)
        self.localizer.update(stamp, odom_pose, angles, ranges)

    def set_odom(self, stamp, odom_pose):
        self.odom_pose = (stamp, tuple(odom_pose))

    def tags(self, now):
        if self.localizer is None or self.odom_pose is None:
            return {}
        t0 = self.start_time if self.start_time is not None else now
        out = {}
        for pid, tag in self.localizer.tags(now, self.odom_pose[1]).items():
            tag = dict(tag)
            tag['seen'] = round(float(tag['seen']) - t0, 3)
            out[pid] = tag
        return out

    def occupied(self, tracks):
        busy = []
        for p in self.posts:
            ox, oy = p.get('opening', p['center'])[:2]
            if any(not t.get('known_post') and math.hypot(t['x'] - ox, t['y'] - oy) <= self.occupied_radius
                   for t in tracks):
                busy.append(p['id'])
        return busy

    def observation(self, now):
        tracks = self.tracks(now)
        return dict(start=self.start_time is not None, tracks=tracks, occupied_posts=self.occupied(tracks),
                    tags=self.tags(now), blocked_for=0.0, hit_confirmed=self.hit)
