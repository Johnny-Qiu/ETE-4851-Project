"""Real-car game adapter node: publishes /simulation/game_observations (std_msgs/String JSON) at 25 Hz for
robot_navigation's event_runner, from /perception/tracks (frame map) and two operator services:

    ros2 service call /game/start std_srvs/srv/Trigger           # referee start (latched)
    ros2 service call /game/hit_confirmed std_srvs/srv/Trigger   # referee confirms a hit (latched)
    ros2 service call /game/reset std_srvs/srv/Trigger           # back to not started

The 25 Hz heartbeat is what keeps event_runner forwarding Nav2 commands (0.3 s loss -> it stops).

Event 4 tags (post_tags, default on): each /scan near a post is fitted to the known U outline
(robot_perception.post_fit) and the Trader gets the same tag fields the simulation oracle gives. publish_map_odom
(default off): also broadcast map -> odom corrected by the post fits (then game_car.launch.py drops its static
start-pose transform); off = the static transform stays and only the tags use the correction.
camera_gate (default off, Event 3): /perception/camera_detections (robot_perception opponent_detector_node) through
robot_perception.camera_gate.CameraGate with the known blocks (camera_blocks_file / camera_block_layout, '' = both
coin-flip layouts) and posts: camera tracks only behind cover; counts logged every 5 s.
The fit runs on its own thread on the newest scan (older ones are dropped): a first fit searches +-0.5 m / +-12 deg
(~0.3 s on the laptop), and the 25 Hz heartbeat must never wait for it.
"""
import json
import math
import threading
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .game_core import GameCore


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GameAdapter(Node):
    def __init__(self):
        super().__init__('game_adapter')
        self.declare_parameter('posts_file', '')
        pf = self.get_parameter('posts_file').value
        posts = json.loads(Path(pf).expanduser().read_text()) if pf else []
        for name, default in (('post_tags', True), ('publish_map_odom', False), ('start_x', 0.), ('start_y', 0.),
                              ('start_yaw', 0.), ('self_box', [-0.30, 0.22, -0.20, 0.20]),
                              # PostLocalizer map-correction guards (0 = off; post_fit.PostLocalizer docstring)
                              ('post_fix_min_inliers', 0), ('post_fix_max_turn_rad_s', 0.), ('post_fix_gate_m', 0.),
                              ('post_fix_gate_deg', 0.),
                              ('camera_gate', False), ('camera_blocks_file', ''), ('camera_block_layout', ''),
                              ('camera_lidar_range_m', 8.), ('rear_guard', False),
                              # game_core occupied_outward_m (< 0 = off; 0.10 proposed, SHARED_NOTES 2026-12-10 22:00)
                              ('post_occupied_outward_m', -1.),
                              # Event 4 camera seed (2026-12-11, default off): front-camera post tags from
                              # johnny/event4/post_tag_node.py retry a failed LiDAR post fit (post_fit.PostLocalizer)
                              ('camera_post_seed', False)):
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        localizer = None
        if g('post_tags') and posts:
            from robot_perception.post_fit import PostLocalizer
            off = lambda v: None if float(v) <= 0 else float(v)  # noqa: E731
            gate_deg = off(g('post_fix_gate_deg'))
            localizer = PostLocalizer(posts, start_correction=(float(g('start_x')), float(g('start_y')),
                                                               float(g('start_yaw'))),
                                      fix_min_inliers=int(g('post_fix_min_inliers')),
                                      fix_max_turn_rad_s=off(g('post_fix_max_turn_rad_s')),
                                      fix_gate_m=off(g('post_fix_gate_m')),
                                      fix_gate_rad=None if gate_deg is None else math.radians(gate_deg))
        occ = float(g('post_occupied_outward_m'))
        self.core = GameCore(posts, localizer=localizer, occupied_outward_m=occ if occ >= 0 else None)
        if g('camera_gate'):
            from robot_perception.camera_gate import CameraGate, box_from_post
            bf = g('camera_blocks_file')
            if not bf:
                from ament_index_python.packages import get_package_share_directory
                bf = str(Path(get_package_share_directory('robot_navigation')) / 'config' / 'event_blocks.json')
            cfg = json.loads(Path(bf).expanduser().read_text())
            size = cfg['block_size_m']
            layouts = [g('camera_block_layout')] if g('camera_block_layout') else list(cfg['layouts'])
            boxes = [(b['x'], b['y'], b['yaw_rad'], size['length'], size['width'])
                     for name in layouts for b in cfg['layouts'][name]]
            boxes += [box_from_post(p) for p in posts if 'outward' in p and 'width_m' in p]
            self.core.camera_gate = CameraGate(boxes, lidar_range_m=float(g('camera_lidar_range_m')))
            self.camera_log = 0.
            self.get_logger().info(f'camera gate ON: {len(boxes)} known boxes ({", ".join(layouts)} + posts)')
        self.self_box = tuple(g('self_box'))
        self.publish_map_odom = bool(g('publish_map_odom')) and localizer is not None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.tf_out = TransformBroadcaster(self) if self.publish_map_odom else None
        # No lock: the fit thread only replaces whole values (localizer.last[pid], the correction tuple), which the
        # tick reads atomically; a lock held through a fit would stall the heartbeat.
        self.latest_scan = None
        self.scan_ready = threading.Event()
        if localizer is not None:
            self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
            threading.Thread(target=self.fit_loop, daemon=True).start()
        self.camera_seed = bool(g('camera_post_seed')) and localizer is not None
        self.seed_log = 0.
        if self.camera_seed:
            self.create_subscription(String, '/perception/post_tags_camera', self.on_post_tags_camera, 10)
            self.get_logger().info('camera post seed ON (/perception/post_tags_camera)')
        self.pub = self.create_publisher(String, '/simulation/game_observations', 10)
        self.create_subscription(String, 'perception/tracks', self.on_tracks, 10)
        # rear guard (2026-12-10, default off): rear-camera robot ranges -> observation rear_robot_m (Trader TRADER_REAR_HOLD_S)
        self.rear_guard = bool(g('rear_guard'))
        if self.core.camera_gate is not None or self.rear_guard:
            self.create_subscription(String, '/perception/camera_detections', self.on_camera, 10)
        # blocked_for: base_node's safety stop and the simple follower's no-progress abort
        self.create_subscription(String, 'drive/status', self.on_drive_status, 10)
        self.create_subscription(String, 'goal_follower/status', self.on_follower_status, 10)
        self.create_service(Trigger, '/game/start', self.on_start)
        self.create_service(Trigger, '/game/hit_confirmed', self.on_hit)
        self.create_service(Trigger, '/game/reset', self.on_reset)
        self.create_timer(1 / 25, self.tick)
        self.warned = set()
        self.get_logger().info(f'game adapter: {len(posts)} posts; waiting for /game/start')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_drive_status(self, msg):
        try:
            self.core.set_drive_status(self.now(), json.loads(msg.data))
        except (ValueError, AttributeError):
            pass

    def on_follower_status(self, msg):
        try:
            self.core.set_follower_status(self.now(), json.loads(msg.data))
        except (ValueError, AttributeError):
            pass

    def on_tracks(self, msg):
        try:
            self.core.set_tracks(json.loads(msg.data))
        except ValueError as exc:
            self.get_logger().error(f'bad tracks JSON: {exc}')

    def on_camera(self, msg):
        try:
            data = json.loads(msg.data)
            self.core.add_camera(data.get('detections', []))
            if self.rear_guard and data.get('camera') == 'rear':
                self.core.set_rear(self.now(), data.get('detections', []))
        except (ValueError, AttributeError) as exc:
            self.get_logger().error(f'bad camera detections JSON: {exc}', throttle_duration_sec=5)

    def on_post_tags_camera(self, msg):
        try:
            data = json.loads(msg.data)
            self.core.localizer.camera_tags = (float(data['stamp']),
                                               [(float(t['x']), float(t['y'])) for t in data.get('tags', [])])
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().error(f'bad post_tags_camera JSON: {exc}', throttle_duration_sec=5)

    def _odom_at(self, stamp):
        try:
            t = self.tf.lookup_transform('odom', 'base_link', stamp)
        except TransformException:
            t = self.tf.lookup_transform('odom', 'base_link', Time())   # EKF a few ms behind the scan (tracker_node)
        tr = t.transform
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        return (tr.translation.x, tr.translation.y, _yaw(tr.rotation)), stamp

    def on_scan(self, msg):
        self.latest_scan = msg
        self.scan_ready.set()

    def fit_loop(self):
        while rclpy.ok():
            if not self.scan_ready.wait(1.):
                continue
            self.scan_ready.clear()
            msg, self.latest_scan = self.latest_scan, None
            if msg is not None:
                try:
                    self.fit_scan(msg)
                except Exception as exc:   # keep the thread alive; the Trader just gets no tags this scan
                    self.get_logger().error(f'post fit: {exc}', throttle_duration_sec=5.0)

    def fit_scan(self, msg):
        from robot_perception.post_fit import scan_to_rays
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        try:
            mount = self.tf.lookup_transform('base_link', msg.header.frame_id, Time())
            odom, odom_stamp = self._odom_at(Time.from_msg(msg.header.stamp))
        except TransformException as exc:
            self.get_logger().warning(f'post fit: no TF: {exc}', throttle_duration_sec=5.0)
            return
        if abs(odom_stamp - stamp) > .15:
            return
        m = mount.transform
        angles, ranges, lidar = scan_to_rays(msg.angle_min, msg.angle_increment, msg.ranges, msg.range_min,
                                             msg.range_max, (m.translation.x, m.translation.y, m.translation.z),
                                             (m.rotation.x, m.rotation.y, m.rotation.z, m.rotation.w), self.self_box)
        self.core.set_scan(stamp, odom, angles, ranges, lidar)

    def on_start(self, req, res):
        t = self.core.start(self.now())
        res.success, res.message = True, f'started at {t:.3f}'
        self.get_logger().info(res.message)
        return res

    def on_hit(self, req, res):
        self.core.confirm_hit()
        res.success, res.message = True, 'hit confirmed'
        return res

    def on_reset(self, req, res):
        self.core.reset()
        res.success, res.message = True, 'reset'
        return res

    def tick(self):
        if self.core.localizer is not None:
            try:
                odom, odom_stamp = self._odom_at(Time())
                self.core.set_odom(odom_stamp, odom)
            except TransformException:
                pass
            if self.tf_out is not None:
                x, y, yaw = self.core.localizer.correction   # a tuple, replaced whole by the fit thread
                t = TransformStamped()
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id, t.child_frame_id = 'map', 'odom'
                t.transform.translation.x, t.transform.translation.y = x, y
                t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                self.tf_out.sendTransform(t)
        if self.core.camera_gate is not None:
            try:
                tr = self.tf.lookup_transform('map', 'base_link', Time()).transform
                self.core.pose = (tr.translation.x, tr.translation.y, _yaw(tr.rotation))
            except TransformException:
                pass
            if self.now() - self.camera_log >= 5.:
                self.camera_log = self.now()
                self.get_logger().info(f'camera gate counts {json.dumps(self.core.camera_gate.counts)}')
        if self.camera_seed and self.now() - self.seed_log >= 5.:
            self.seed_log = self.now()
            ct = self.core.localizer.camera_tags
            self.get_logger().info(f'camera seed {dict(self.core.localizer.camera_seeded)}, '
                                   f'last tags {len(ct[1]) if ct else 0}')
        obs = self.core.observation(self.now())
        for w in self.core.warnings:
            if w not in self.warned:
                self.get_logger().warning(w)
                self.warned.add(w)
        self.pub.publish(String(data=json.dumps(obs)))


def main():
    rclpy.init()
    node = GameAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
