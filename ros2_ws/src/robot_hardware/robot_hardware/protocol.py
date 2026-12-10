"""Nucleo protocol v5 (FW9). Vendored from Updated Files/wasd_demo/motor_base.py + vehicle_control.py.

Kept byte-identical in behaviour: test_protocol.py compares frames with the wasd_demo copy when it is present.
"""
from __future__ import annotations
import binascii
import math
import re
import secrets
import struct

PREFIX = b"\xc3\x3c"
FRAME = struct.Struct("<2sBBIIhhH")
MOTOR = re.compile(r" ARM=([01]) D1=([+-]\d{3}\.\d) D2=([+-]\d{3}\.\d) CMDERR=(\d{3})$")


def command_frame(session: int, sequence: int, op: int, duty: float = 0.0, duty2: float = 0.0) -> bytes:
    if not 0 < session <= 0xFFFFFFFF or not 0 <= sequence <= 0xFFFFFFFF:
        raise ValueError("Invalid session or sequence")
    if op not in (0, 1, 2) or any(not math.isfinite(v) or not -100 <= v <= 100 for v in (duty, duty2)):
        raise ValueError("Signed duty must be finite and between -100 and 100 percent")
    if op != 2 and (duty != 0 or duty2 != 0):
        raise ValueError("Arm/disarm frames must request zero duty")
    body = FRAME.pack(PREFIX, 4, op, session, sequence, round(duty * 10), round(duty2 * 10), 250)
    return body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


def servo_frame(session: int, sequence: int, pulses) -> bytes:
    """Op 3 uses the two int16 fields as pulse microseconds; zero means off."""
    command_frame(session, sequence, 0)  # Validate envelope.
    if len(pulses) != 2 or any(not math.isfinite(p) or p != int(p) or
                              (p != 0 and not 1000 <= p <= 2000) for p in pulses):
        raise ValueError("Servo pulse must be 0 (off) or an integer 1000..2000 us")
    body = FRAME.pack(PREFIX, 4, 3, session, sequence, *map(int, pulses), 250)
    return body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


class BaseControl:
    """State and handshake logic separated from I/O for deterministic tests."""

    def __init__(self, session: int | None = None):
        self.session = session if session is not None else secrets.randbelow(0xFFFFFFFF) + 1
        self.sequence = 0
        self.state = "disarmed"
        self.duty = 0.0
        self.duty2 = 0.0
        self.directions = [1, 1]
        self.last_telemetry: float | None = None
        self.last_line = "No telemetry received yet"
        self.arm_started = 0.0
        self.arm_sent = False
        self.stop_sent = False
        self.confirmed_disarmed = False
        self.servo_capable = False
        self.servo_pulses = [0, 0]

    def stop(self):
        self.servo_pulses = [0, 0]
        self.state = "disarmed"
        self.duty = 0.0
        self.duty2 = 0.0
        self.arm_sent = False
        self.stop_sent = False
        self.confirmed_disarmed = False

    def request_arm(self, now: float):
        if any(self.servo_pulses):
            raise ValueError("Use stop before arming drive motors")
        if self.state != "disarmed":
            raise ValueError("Already armed or waiting for arm acknowledgement")
        if not self.confirmed_disarmed or self.last_telemetry is None or now - self.last_telemetry > 0.5:
            raise ValueError("Wait for fresh DISARMED telemetry before arming")
        self.state = "arming"
        self.duty = 0.0
        self.duty2 = 0.0
        self.arm_started = now
        self.arm_sent = False

    def set_speed(self, motor: int, duty: float):
        if self.state != "armed":
            raise ValueError("Type arm and wait for ARMED before setting speed")
        if not math.isfinite(duty) or not 0 <= duty <= 100:
            raise ValueError("Use a duty between 0 and 100 percent")
        if motor not in (1, 2):
            raise ValueError("Motor must be 1 or 2")
        if motor == 1:
            self.duty = duty * self.directions[0]
        else:
            self.duty2 = duty * self.directions[1]

    def set_direction(self, direction: str, motor: int | None = None) -> bool:
        if direction not in ("fwd", "rev") or motor not in (None, 1, 2):
            raise ValueError("Use fwd [1|2] or rev [1|2]; omit motor for both")
        selected = (0, 1) if motor is None else (motor-1,)
        sign = 1 if direction == "fwd" else -1
        changed = any(self.directions[i] != sign for i in selected)
        if changed:
            self.stop()  # Both channels disarm; never resume motion automatically.
            for i in selected:
                self.directions[i] = sign
        return changed

    def set_servo(self, selection: str, pulse: int, now: float):
        if self.state != "disarmed" or not self.confirmed_disarmed:
            raise ValueError("Use stop and wait for DISARMED before testing servos")
        if not self.servo_capable or self.last_telemetry is None or now - self.last_telemetry > 0.5:
            raise ValueError("Fresh servo-capable firmware telemetry required; upload the updated model first")
        if selection not in ("front", "rear", "both"):
            raise ValueError("Use servo front|rear|both center|off|1000..2000")
        candidate = self.servo_pulses.copy()
        for i in ((0, 1) if selection == "both" else (0,) if selection == "front" else (1,)):
            candidate[i] = pulse
        servo_frame(self.session, self.sequence, candidate)
        self.servo_pulses = candidate

    def receive(self, line: str, now: float) -> str | None:
        match = MOTOR.search(line)
        if match is None:
            return None
        self.last_line = line
        self.last_telemetry = now
        self.servo_capable = " SERVO=1 " in line
        board_armed = match.group(1) == "1"
        if any(self.servo_pulses) and (board_armed or not self.servo_capable or
                                     int(match.group(4)) != 0):
            self.stop()
            return "Servo test stopped: board fault, reset, or unexpected motor arm state"
        if self.state == "disarmed" and self.stop_sent and not board_armed:
            if not self.confirmed_disarmed:
                self.confirmed_disarmed = True
                return "DISARMED — ready for an explicit arm command"
        elif self.state == "arming" and self.arm_sent and board_armed:
            self.state = "armed"
            return "ARMED at zero duty — use speed 1 50 or speed 2 50 (maximum 100)"
        elif self.state == "armed" and not board_armed:
            self.stop()
            return "Board disarmed/reset/timed out. Stopped; type arm again when ready."
        return None

    def check_link(self, now: float) -> str | None:
        if (self.state != "disarmed" or any(self.servo_pulses)) and (
            self.last_telemetry is None or now - self.last_telemetry > 0.5
        ):
            self.stop()
            return "Telemetry lost — sending STOP. Manual arm is required to resume."
        if self.state == "arming" and now - self.arm_started > 1.0:
            self.stop()
            return "Arm was not acknowledged — stopped."
        return None

    def next_frame(self) -> bytes:
        if self.sequence > 0xFFFFFFFF:
            raise RuntimeError("Sequence exhausted; stop and restart the controller")
        op = {"disarmed": 0, "arming": 1, "armed": 2}[self.state]
        if any(self.servo_pulses):
            if self.state != "disarmed":
                raise RuntimeError("Servo tests require drive motors disarmed")
            frame = servo_frame(self.session, self.sequence, self.servo_pulses)
        else:
            frame = command_frame(self.session, self.sequence, op, self.duty if op == 2 else 0, self.duty2 if op == 2 else 0)
        self.sequence += 1
        if op == 0:
            self.stop_sent = True
        if op == 1:
            self.arm_sent = True
        return frame




# ---- protocol v5 (vehicle_control.py) ----
DAMAGED_LINE_LIMIT = 5


def servo_mode(mode, s1_axle='front'):
    """Physical steer mode ('4ws' | 'front' | 'rear', front = LiDAR end) -> board servo mode, where 'front' = S1.
    S1 is on the physical rear when s1_axle == 'rear' (drive_setup.json, checked 2026-12-02)."""
    if s1_axle not in ('front', 'rear'):
        raise ValueError('s1_axle must be front or rear')
    if mode == '4ws' or s1_axle == 'front':
        return mode
    return {'front': 'rear', 'rear': 'front'}[mode]


def frame(session, sequence, op, duties=(0, 0), pulses=(0, 0)):
    if not 0 < session <= 0xffffffff or not 0 <= sequence <= 0xffffffff or op not in (0, 1, 2):
        raise ValueError('Invalid command envelope')
    if any(not math.isfinite(v) or abs(v) > 100 for v in duties):
        raise ValueError('Drive duty limit is 100%')
    if op < 2 and any(duties):
        raise ValueError('Arm/stop require zero throttle')
    if (op == 0 and any(pulses)) or (op != 0 and any(not 1000 <= p <= 2000 for p in pulses)):
        raise ValueError('Invalid servo pulses')
    b = struct.pack('<2sBBIIhhHHH', b'\xc3\x3c', 5, op, session, sequence,
                    *(round(d*10) for d in duties), *pulses, 250)
    return b + struct.pack('<H', binascii.crc_hqx(b, 0xffff))


class Control(BaseControl):
    def __init__(self, session=None):
        super().__init__(session)
        self.capable = False
        self.firmware_revision = 0
        self.damaged_lines = 0  # consecutive
        self.damaged_total = 0
        self.steering = 0
        self.channel_steering = None  # steer_channels(): per-channel values (crab), else both = steering
        self.axles = dict(front=1, rear=1)  # 0 = hold that axle centred (steer mode)
        self.settings = dict(motor1=1, motor2=-1, front=1, rear=-1, travel=25,
                             front_center=1500, rear_center=1500)

    def stop(self):
        super().stop()
        self.steering = 0
        self.channel_steering = None
        self.axles = dict(front=1, rear=1)

    def set_steer_mode(self, mode):
        """'4ws' both axles, 'front' / 'rear' only that axle (the other centred)."""
        if mode not in ('4ws', 'front', 'rear'):
            raise ValueError('steer mode must be 4ws, front or rear')
        self.axles = dict(front=int(mode != 'rear'), rear=int(mode != 'front'))

    def configure(self, data):
        if self.state != 'disarmed' or not self.confirmed_disarmed:
            raise ValueError('Stop and wait for DISARMED before changing directions')
        updated = self.settings.copy()
        for key in ('motor1', 'motor2', 'front', 'rear'):
            v = data.get(key, updated[key])
            if type(v) is not int or v not in (-1, 1):
                raise ValueError('Direction must be +1 or -1')
            updated[key] = v
        v = data.get('travel', updated['travel'])
        if type(v) is not int or not 25 <= v <= 500:
            raise ValueError('Steering travel must be 25..500 us')
        updated['travel'] = v
        for key in ('front_center', 'rear_center'):
            v = data.get(key, updated[key])
            if type(v) is not int or not 1000 <= v <= 2000:
                raise ValueError('Center must be an integer 1000..2000 us')
            updated[key] = v
        self.settings = updated

    def request_arm(self, now):
        if self.firmware_revision < 2:
            raise ValueError('Install the updated Vehicle_Drive.bin with Upload_Vehicle.ps1; FW=2 servo readback is required for this version')
        if not self.capable:
            raise ValueError('Vehicle_Drive firmware with DRIVE=1 required')
        self.steering = 0
        super().request_arm(now)

    def drive(self, value):
        if self.state != 'armed':
            raise ValueError('Arm first')
        if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 100:
            raise ValueError('Throttle must be between -100 and 100')
        # The matching MCU enforces 500 ms at zero output before reversal.
        # Keep the arm session alive so W/S can change direction during a demo.
        self.duty = value * self.settings['motor1']
        self.duty2 = value * self.settings['motor2']

    def steer(self, value):
        if self.state != 'armed':
            raise ValueError('Arm first')
        if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 1:
            raise ValueError('Steering must be -1..1')
        self.steering = value
        self.channel_steering = None

    def steer_channels(self, s1, s2):
        """Independent values for the S1 ('front' key) and S2 ('rear' key) servo channels, same units as steer().
        Equal values = steer(value) (opposite phase); opposite values = same phase (crab). steer() and stop()
        go back to the single value. The steer-mode axle hold (0 = centred) still applies."""
        if self.state != 'armed':
            raise ValueError('Arm first')
        for value in (s1, s2):
            if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 1:
                raise ValueError('Steering must be -1..1')
        self.steering = (s1 + s2) / 2
        self.channel_steering = dict(front=s1, rear=s2)

    def pulses(self):
        values = self.channel_steering or dict(front=self.steering, rear=self.steering)
        out = []
        for k in ('front', 'rear'):
            off = values[k]*self.axles[k]*self.settings['travel']*self.settings[k]
            lim = self.settings.get(k+'_max')   # optional per-channel limit, us (J40b: physical rear rubs past 425)
            if lim:
                off = max(-lim, min(lim, off))
            out.append(round(max(1000, min(2000, self.settings[k+'_center'] + off))))
        return out

    def next_frame(self):
        op = {'disarmed': 0, 'arming': 1, 'armed': 2}[self.state]
        b = frame(self.session, self.sequence, op,
                  (self.duty, self.duty2) if op == 2 else (0, 0),
                  self.pulses() if op else (0, 0))
        self.sequence += 1
        if op == 0: self.stop_sent = True
        if op == 1: self.arm_sent = True
        return b

    def receive(self, line, now):
        if not line.startswith('H='):
            return None
        if MOTOR.search(line):
            identified = any(tag in line for tag in (' DRIVE=1 ', ' SERVO=1 ', ' FW='))
            if not identified:
                self.damaged_lines += 1
                self.damaged_total += 1
                if self.damaged_lines < DAMAGED_LINE_LIMIT:
                    return None
            else:
                self.damaged_lines = 0
            fields = dict(part.split('=',1) for part in line.split() if '=' in part)
            self.firmware_revision = int(fields.get('FW','0'))
            self.capable = ' DRIVE=1 ' in line
            if not self.capable:
                self.last_line = line
                self.stop()
                kind = 'servo/motor bench firmware (SERVO=1)' if ' SERVO=1 ' in line else 'motor-test firmware without DRIVE=1'
                raise RuntimeError('Connected board reports ' + kind + '. Run Upload_Vehicle.ps1 on Windows to install the verified Vehicle_Drive image. Received: ' + line)
            if int(MOTOR.search(line).group(4)) and self.state != 'disarmed':
                self.stop()
                return 'Board command fault — stopped; arm again'
        return super().receive(line, now)
