"""Beeper (rules: one continuous tone per shot in Event 3 and per trade in Event 4) on a Pi GPIO pin.

Listens to /simulation/beep (std_msgs/String JSON {"duration_s": d}, published by event_runner) and /beep
(std_msgs/Float32, seconds) for manual tests:  ros2 topic pub --once /beep std_msgs/msg/Float32 "{data: 0.5}"
Drives the pin with libgpiod's `gpioset` (installed on the Pi; user swerve may use /dev/gpiochip0 via dialout):
`gpioset -c gpiochip0 -t <ms>ms,0 GPIO26=1` = on for d, then off and held off. Wiring (J11): Pi GPIO -> transistor or
logic-level MOSFET -> buzzer (a Pi pin cannot power most buzzers), 10 k pull-down on the gate/base so the buzzer is
silent while the Pi boots. Parameters: chip, line, active_high, max_duration_s, dry_run (log only).
"""
import json
import shutil
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

from .beeper import beep_command, idle_command


class Beeper(Node):
    def __init__(self):
        super().__init__('beeper')
        for k, v in (('chip', 'gpiochip0'), ('line', 'GPIO26'), ('active_high', True), ('max_duration_s', 5.0),
                     ('dry_run', False)):
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.chip, self.line, self.active_high = g('chip'), g('line'), g('active_high')
        self.max_d, self.dry = g('max_duration_s'), g('dry_run')
        if not self.dry and not shutil.which('gpioset'):
            raise RuntimeError('gpioset not found (sudo apt install gpiod)')
        self.proc = None
        self.count = 0
        self.hold_idle()
        self.create_subscription(String, '/simulation/beep', self.on_event, 10)
        self.create_subscription(Float32, 'beep', lambda m: self.beep(m.data), 10)
        self.get_logger().info(f'beeper on {self.chip} {self.line} (active {"high" if self.active_high else "low"})'
                               f'{" DRY RUN" if self.dry else ""}')

    def _run(self, cmd):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            self.proc.wait(timeout=1)
        if self.dry:
            self.get_logger().info('would run: ' + ' '.join(cmd))
            self.proc = None
            return
        self.proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)

    def hold_idle(self):
        self._run(idle_command(self.chip, self.line, self.active_high))

    def on_event(self, msg):
        try:
            self.beep(float(json.loads(msg.data).get('duration_s', 0)))
        except (ValueError, TypeError, AttributeError) as exc:
            self.get_logger().error(f'bad beep request {msg.data!r}: {exc}')

    def beep(self, duration_s):
        built = beep_command(self.chip, self.line, duration_s, self.active_high, self.max_d)
        if built is None:
            return
        self.count += 1
        self.get_logger().info(f'beep {self.count}: {min(duration_s, self.max_d):.2f} s')
        self._run(built[0])  # gpioset holds the final (off) value until the next beep replaces it

    def shutdown(self):
        self.hold_idle()
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()


def main():
    rclpy.init()
    node = Beeper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
