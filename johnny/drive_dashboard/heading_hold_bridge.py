"""Dashboard heading hold: while W or S is held with no A/D (snap steering at 0), small steering corrections keep
the heading the car had when the straight started. Uses the same controller as the ROS base node
(ros2_ws/src/robot_hardware/robot_hardware/heading_hold.py). Off until the page turns it on ('hold' action).

The Bridge in "Updated Files/wasd_demo/dashboard.py" is unchanged; this subclass only adds to advance_steering(),
which the Bridge calls every command tick (25 Hz) under its lock.
"""
import json
import math
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'ros2_ws/src/robot_hardware'))
from robot_hardware.drive_model import DriveModel  # noqa: E402
from robot_hardware.heading_hold import HeadingHold  # noqa: E402
from robot_hardware.odometry import compass_to_yaw  # noqa: E402

CONFIG = REPO / 'johnny/config'


def make_hold_bridge(Bridge):
    geometry = json.loads((CONFIG / 'robot_geometry.json').read_text())
    setup = json.loads((CONFIG / 'drive_setup.json').read_text())

    class HoldBridge(Bridge):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.model = DriveModel(geometry, setup)
            self.cpm = float(geometry['encoder_counts_per_meter'])
            self.forward_sign = int(setup['encoder_forward_sign'])
            # car-only overrides, same as base_node: per-encoder signs and which encoders to trust
            fs = int(setup.get('odom_encoder_sign', self.forward_sign))
            self.encoder_signs = [int(s) for s in setup.get('odom_encoder_signs', [fs, fs])]
            self.encoder_use = {'both': (0, 1), 'e1': (0,), 'e2': (1,)}[setup.get('odom_encoder', 'both')]
            self.hold = HeadingHold()
            self.hold_enabled = False
            self.hold_active = False
            self.snap_target = 0.0
            self.hold_last = time.monotonic()

        def command(self, data):
            if data.get('action') == 'hold':
                with self.lock:
                    value = data.get('value')
                    if type(value) is not bool:
                        raise ValueError('hold value must be true or false')
                    self.hold_enabled = value
                    self._release()
                    self.message = 'Heading hold ON (W/S straight)' if value else 'Heading hold OFF'
                return
            if data.get('action') == 'steer':
                value = data.get('value')
                if type(value) in (int, float) and math.isfinite(value):
                    self.snap_target = float(value)
            super().command(data)
            if data.get('action') in ('stop', 'arm'):
                self._release()

        def _release(self):
            self.hold.reset()
            if self.hold_active and self.control.state == 'armed':
                self.control.steer(max(-1.0, min(1.0, self.snap_target)))
            self.hold_active = False

        def measured_speed(self):
            rates = [self.encoder_signs[i] * self.encoder.rates[i] for i in self.encoder_use
                     if self.encoder.rates[i] is not None]
            return sum(rates) / len(rates) / self.cpm if rates else None

        def heading(self):
            f = self.fields
            if f.get('VALID') != '1' or f.get('ERR') != '000' or 'H' not in f:
                return None
            try:
                return compass_to_yaw(float(f['H']))
            except ValueError:
                return None

        def advance_steering(self, now):
            super().advance_steering(now)
            dt = max(0.0, min(0.2, now - self.hold_last))
            self.hold_last = now
            keys = set(self.held_keys)
            straight = (self.hold_enabled and self.control.state == 'armed' and self.steer_rate == 0.0
                        and self.snap_target == 0.0 and ('w' in keys) != ('s' in keys)
                        and not keys & {'a', 'd'})
            v = self.measured_speed()
            yaw = self.heading()
            if not straight or v is None or yaw is None:
                if self.hold_active:
                    self._release()
                return
            delta = self.hold.correction(v, 0.0, yaw, dt, self.model)
            self.hold_active = self.hold.target is not None
            if self.hold_active:
                self.control.steer(self.model.steering_for(delta))

        def snapshot(self):
            s = super().snapshot()
            s['heading_hold'] = dict(enabled=self.hold_enabled, active=self.hold_active,
                                     target_deg=None if self.hold.target is None else
                                     round(-math.degrees(self.hold.target) % 360, 1))
            return s

    return HoldBridge
