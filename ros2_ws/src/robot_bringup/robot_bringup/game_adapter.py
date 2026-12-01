"""Real-car game adapter node: publishes /simulation/game_observations (std_msgs/String JSON) at 25 Hz for
robot_navigation's event_runner, from /perception/tracks (frame map) and two operator services:

    ros2 service call /game/start std_srvs/srv/Trigger           # referee start (latched)
    ros2 service call /game/hit_confirmed std_srvs/srv/Trigger   # referee confirms a hit (latched)
    ros2 service call /game/reset std_srvs/srv/Trigger           # back to not started

The 25 Hz heartbeat is what keeps event_runner forwarding Nav2 commands (0.3 s loss -> it stops).
"""
import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .game_core import GameCore


class GameAdapter(Node):
    def __init__(self):
        super().__init__('game_adapter')
        self.declare_parameter('posts_file', '')
        pf = self.get_parameter('posts_file').value
        posts = json.loads(Path(pf).expanduser().read_text()) if pf else []
        self.core = GameCore(posts)
        self.pub = self.create_publisher(String, '/simulation/game_observations', 10)
        self.create_subscription(String, 'perception/tracks', self.on_tracks, 10)
        self.create_service(Trigger, '/game/start', self.on_start)
        self.create_service(Trigger, '/game/hit_confirmed', self.on_hit)
        self.create_service(Trigger, '/game/reset', self.on_reset)
        self.create_timer(1 / 25, self.tick)
        self.warned = set()
        self.get_logger().info(f'game adapter: {len(posts)} posts; waiting for /game/start')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_tracks(self, msg):
        try:
            self.core.set_tracks(json.loads(msg.data))
        except ValueError as exc:
            self.get_logger().error(f'bad tracks JSON: {exc}')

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
