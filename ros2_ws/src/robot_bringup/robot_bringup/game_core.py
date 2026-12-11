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
- blocked_for (2026-12-09): seconds we have wanted to drive forward while base_node's LiDAR safety reflex held the car
  at a stop (drive/status `safety_stop`, continuously), or NO_PROGRESS_S right after the simple follower aborted
  with "no progress". The Trader re-orders its posts when this passes 5 s (a robot parked in our way).
- hit_confirmed: latched by the operator/referee service /game/hit_confirmed.
- camera tracks (2026-12-09, `camera_gate`, default None = off): robot_perception.camera_gate.CameraGate turns camera
  robot boxes into extra tracks only where the LiDAR cannot see (behind a known block/post) or where bearings from
  several positions cross at a still point behind a block. Camera-only boxes in the open are dropped.
"""
import math
import os

NO_PROGRESS_S = 10.0     # goal_follower progress_s: an abort for no progress means at least this long stuck
STATUS_MAX_AGE_S = 1.5   # drive/status comes at 2 Hz; older = unknown = not blocked

class GameCore:
    def __init__(self, posts, occupied_radius=0.45, max_track_age=0.5, localizer=None, occupied_outward_m=None):
        self.posts = posts
        # occupied_outward_m (2026-12-10, default None = off): tracking.Tracker flags every track within
        # 0.5*hypot(width, depth) + post_margin (0.754 m) of a post centre as known_post, and that circle covers the whole
        # occupied_radius disc around the opening (<= 0.653 m from the centre), so on the car occupied_posts was never
        # set: a robot docked in a pocket (blob = its rear face, ~0.45 m out from the centre) is a known_post track.
        # With this set, a known_post track still counts when it lies at least depth/2 + occupied_outward_m out from the
        # centre along the post's `outward` (no wall of the U reaches beyond depth/2 = the opening line).
        self.occupied_outward_m = occupied_outward_m
        self.localizer = localizer
        self.odom_pose = None     # (stamp, (x, y, yaw)) newest odom <- base_link, for tags between scans
        self.occupied_radius = occupied_radius
        self.max_track_age = max_track_age
        self.start_time = None
        self.hit = False
        self.tracks_msg = None
        self.warnings = []
        self.safety_since = None  # first drive/status time of the current continuous safety stop
        self.status_time = None
        self.no_progress_at = None
        self.camera_gate = None   # robot_perception.camera_gate.CameraGate, or None (off)
        self.camera_pending = []  # detections since the last observation
        self.pose = None          # (x, y, yaw) map <- base_link, for the camera gate
        self.rear = None          # rear guard (2026-12-10): (receipt time, nearest rear-camera robot range m or None)
        self.rear_max_age = 0.6   # older rear frames = no detector output (the Trader then reverses as today)

    REAR_CLEAR_M = 99.0           # 'a fresh rear frame saw no robot' (JSON has no Infinity)

    def set_rear(self, now, detections):
        ranges = [float(d['range_m']) for d in detections or [] if isinstance(d, dict) and d.get('range_m') is not None
                  and math.isfinite(float(d['range_m']))]
        self.rear = (now, min(ranges) if ranges else self.REAR_CLEAR_M)

    def rear_robot_m(self, now):
        """Range from the rear camera to the nearest robot box (>= the gap behind our bumper: the camera sits at the
        rear), REAR_CLEAR_M when the last fresh frame saw none, None when there is no fresh frame."""
        if self.rear is None or not 0 <= now - self.rear[0] <= self.rear_max_age:
            return None
        return self.rear[1]

    def add_camera(self, detections):
        if self.camera_gate is not None:
            self.camera_pending.extend(detections)
            del self.camera_pending[:-50]

    def start(self, now):
        if self.start_time is None:
            # GAME_START_OFFSET_S (env, 2026-12-11 Hunter, Johnny): the referee time at our GO. The Hunter is released at
            # 1:00, so its GO is pressed at 1:00: offset 60 makes the game clock read 60 s at GO, the Hunter starts its
            # search 3 s later (hunter.start_s 63) and its guard / 3:00 timings match the match. Default 0 (GO = 0:00).
            offset = float(os.environ.get('GAME_START_OFFSET_S', '0') or 0)
            self.start_time = now - max(0., min(offset, now))
        return self.start_time

    def reset(self):
        self.start_time = None
        self.hit = False
        self.safety_since = self.status_time = self.no_progress_at = None

    def confirm_hit(self):
        self.hit = True

    def set_drive_status(self, now, status):
        """base_node /drive/status (dict). `safety_stop`: the reflex cut a forward request to a stop this tick."""
        self.status_time = now
        if status.get('safety_stop'):
            if self.safety_since is None:
                self.safety_since = now
        else:
            self.safety_since = None

    def set_follower_status(self, now, status):
        """goal_follower/status (dict, controller:=simple). Only a no-progress abort counts."""
        state = str(status.get('state', ''))
        if state.startswith('ABORTED') and 'progress' in state:
            self.no_progress_at = now

    def blocked_for(self, now):
        b = 0.0
        if self.safety_since is not None and self.status_time is not None and now - self.status_time <= STATUS_MAX_AGE_S:
            b = now - self.safety_since
        if self.no_progress_at is not None and now - self.no_progress_at <= STATUS_MAX_AGE_S:
            b = max(b, NO_PROGRESS_S)
        return round(b, 2)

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
        raw = list(m.get('tracks', []))
        if self.camera_gate is not None and self.pose is not None:
            pending, self.camera_pending = self.camera_pending, []
            raw += self.camera_gate.update(now, self.pose, raw, pending)
        out = []
        for t in raw:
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
            if any(math.hypot(t['x'] - ox, t['y'] - oy) <= self.occupied_radius
                   and (not t.get('known_post') or self._outside_post(p, t)) for t in tracks):
                busy.append(p['id'])
        return busy

    def _outside_post(self, p, t):
        """A known_post track beyond the post's opening line (occupied_outward_m; None = never)."""
        if self.occupied_outward_m is None or 'outward' not in p:
            return False
        cx, cy = p['center'][:2]
        nx, ny = p['outward'][:2]
        out = (t['x'] - cx) * nx + (t['y'] - cy) * ny
        return out >= 0.5 * float(p.get('depth_m', 0.4)) + self.occupied_outward_m

    def observation(self, now):
        tracks = self.tracks(now)
        obs = dict(start=self.start_time is not None, tracks=tracks, occupied_posts=self.occupied(tracks),
                   tags=self.tags(now), blocked_for=self.blocked_for(now), hit_confirmed=self.hit)
        rear = self.rear_robot_m(now)
        if rear is not None:
            obs['rear_robot_m'] = round(rear, 3)
        if self.start_time is not None:
            # Same ROS-clock stamp the relative `seen` values are measured from (EVENTS.md); the event node uses it
            # instead of its own receipt time. Absent before the start, so other senders and old receivers are unaffected.
            obs['referee_start_s'] = self.start_time
        return obs
