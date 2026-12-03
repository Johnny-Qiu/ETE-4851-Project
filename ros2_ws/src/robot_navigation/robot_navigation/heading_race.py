"""Real-car Event 2 policy. Wheel distance drives the race and cameras trim steering."""

import math

from .race import Command, Race, finite


class HeadingRace(Race):
    """Commands use the original blind runner's 4WS heading hold on both legs."""

    # Physical references from the 28.96 m field runs, scaled by speed squared.
    uphill_coast = (.43, 1.53)
    downhill_coast = (.47, 1.76)
    # The blind runner used a 0.50 m/s creep request to clear the uphill tape.
    creep_speed = .50
    finish_clearance = .10
    stop_hold_s = .30
    # Camera tuning limits. Keep steering trim small compared with heading hold.
    max_trim_axle_angle = math.radians(2.)
    lane_width_fraction = .25
    tape_window_fraction = .06
    tape_consistency_m = .15
    tape_confirmations = 3

    def __init__(self, *args, use_confirmed_tape=False, **kwargs):
        self.use_confirmed_tape = use_confirmed_tape
        super().__init__(*args, **kwargs)

    def reset(self):
        super().reset()
        self.imu = None
        self.last_lane_stamp = {}
        self.tape_candidates = {}
        self.endpoint = None
        self.creeping = False
        self.creep_attempted = False
        self.progress_s = self.initial_s
        self.progress_at = None
        self.started_wall = None

    @property
    def mode(self):
        return '4ws'

    def course_velocity(self, vx, wz):
        return vx

    def imu_input(self, stamp, received):
        if not all(finite(value) for value in (stamp, received)) or stamp < 0:
            return
        if self.imu is None or stamp > self.imu['stamp']:
            self.imu = dict(stamp=stamp, received=received)

    def start(self, now, wall):
        if self.state != 'IDLE':
            return False, 'reset required before another start'
        if not self.fresh(self.wheel, now, wall) or not self.fresh(self.imu, now, wall):
            return False, 'fresh wheel and IMU feedback required'
        if abs(self.wheel['vx']) > .03 or abs(self.wheel['wz']) > .05:
            return False, 'stationary start required'
        self.started = now
        self.started_wall = wall
        self.progress_at = wall
        self.progress_s = self.s = self.initial_s
        self.state = 'UPHILL'
        return True, 'race started with heading hold'

    def lane_input(self, value, now, received):
        camera = value.get('camera')
        stamp = value.get('stamp')
        if not isinstance(camera, str) or camera not in self.cameras or not finite(stamp):
            return False
        if not -.05 <= now - stamp <= self.lease_s or stamp <= self.last_lane_stamp.get(camera, -math.inf):
            return False
        self.last_lane_stamp[camera] = stamp
        fields = ('confidence', 'lane_width_m', 'lateral_offset_m', 'heading_err_rad')
        valid = all(finite(value.get(key)) for key in fields)
        if valid:
            valid = (.5 <= value['confidence'] <= 1.
                     and abs(value['lane_width_m'] - 1.524) <= 1.524 * self.lane_width_fraction
                     and abs(value['lateral_offset_m']) <= .762
                     and abs(value['heading_err_rad']) <= .35)
        if not valid:
            self.lanes.pop(camera, None)
            self.tape_candidates.pop(camera, None)
            return False
        self.lanes[camera] = dict(value, received=received)
        self.observe_tape(camera, value, now, received)
        return True

    def nominal_plane(self, camera):
        if camera == 'front':
            return self.length + self.tape_width / 2
        return -self.tape_width / 2

    def distance(self, name, now):
        if name not in self.planes:
            return None
        mount = self.cameras[name]
        return mount['direction'] * (self.planes[name] - self.position(now) - mount['xyz'][0])

    def observe_tape(self, camera, lane, now, wall):
        expected_state = 'UPHILL' if camera == 'front' else 'RETURN'
        if self.state != expected_state or not self.fresh(self.wheel, now, wall):
            return
        stamp = lane['stamp']
        distance = lane.get('tape_distance_m')
        if not finite(distance) or not 0 <= distance <= 4. or abs(stamp - self.wheel['stamp']) > self.lease_s:
            self.tape_candidates.pop(camera, None)
            return
        mount = self.cameras[camera]
        # Estimate the odometry coordinate at the exposure time, including a
        # short backward projection for an image older than the last wheel row.
        position = self.s + self.wheel['vx'] * (stamp - self.wheel['stamp'])
        plane = position + mount['xyz'][0] + mount['direction'] * (
            distance + self.tape_bias + self.tape_width)
        window = max(.75, self.length * self.tape_window_fraction)
        if abs(plane - self.nominal_plane(camera)) > window:
            self.rejected_tapes += 1
            self.tape_candidates.pop(camera, None)
            return
        history = self.tape_candidates.setdefault(camera, [])
        if history and (stamp - history[-1][0] > self.lease_s
                        or any(abs(plane - prior) > self.tape_consistency_m for _, prior in history)):
            history.clear()
        history.append((stamp, plane))
        del history[:-self.tape_confirmations]
        if len(history) == self.tape_confirmations:
            self.planes[camera] = sorted(value for _, value in history)[1]

    def steering_trim(self, camera, speed, now, wall):
        lane = self.lanes.get(camera)
        if not self.fresh(lane, now, wall):
            return 0.
        lookahead = max(.65, abs(speed) * .6)
        error = lane['lateral_offset_m'] + lookahead * math.sin(lane['heading_err_rad'])
        limit = abs(speed) * 2 * math.tan(self.max_trim_axle_angle) / self.wheelbase
        return max(-limit, min(limit, -abs(speed) * error / lookahead ** 2))

    def tick(self, now, wall):
        def command(v=0., w=0., reason=''):
            self.last_reason = reason
            return Command(self.state, self.mode, v, w, reason)

        if self.state in ('IDLE', 'DONE', 'FAULT'):
            return command(reason=self.last_reason)
        if (not 0 <= now - self.started <= self.timeout_s
                or not 0 <= wall - self.started_wall <= self.timeout_s):
            self.state = 'FAULT'
            return command(reason='clock reset or race timeout')
        if not self.fresh(self.wheel, now, wall) or not self.fresh(self.imu, now, wall):
            self.state = 'FAULT'
            return command(reason='wheel or IMU feedback lost')

        uphill = self.state in ('UPHILL', 'TURN')
        camera = 'front' if uphill else 'rear'
        direction = 1 if uphill else -1
        position = self.position(now)
        edge = position + self.cameras[camera]['tire_edge_x_m']
        plane = self.endpoint
        if plane is None:
            plane = self.nominal_plane(camera)
            if self.use_confirmed_tape:
                plane = self.planes.get(camera, plane)
        clearance = direction * (edge - plane)
        if uphill and clearance >= 0:
            self.turn_crossed = True
        if not uphill and clearance >= 0 and self.finish_s is None:
            self.finish_s = now - self.started

        target = self.target_overshoot if uphill else self.finish_clearance
        speed = direction * self.maximum
        if self.state in ('UPHILL', 'RETURN'):
            coast, reference_speed = self.uphill_coast if uphill else self.downhill_coast
            wheel_speed = abs(self.wheel['vx'])
            predicted_coast = coast * (wheel_speed / reference_speed) ** 2
            if clearance + predicted_coast + wheel_speed / self.geometry_rate >= target:
                # Latch once at the release so a later tape read cannot revive motion.
                self.endpoint = plane
                self.state = 'TURN' if uphill else 'FINISH'
                self.stopped_since = None
                self.creeping = False
                self.creep_attempted = False
                return command(reason='release throttle and coast')
        else:
            if self.creeping:
                if clearance >= target:
                    self.creeping = False
                    self.stopped_since = None
                    return command(reason='release throttle after creep')
                speed = direction * min(self.creep_speed, self.maximum)
            else:
                stopped = abs(self.wheel['vx']) < .03 and abs(self.wheel['wz']) < .05
                if not stopped:
                    self.stopped_since = None
                    return command(reason='coasting to a stop')
                if self.stopped_since is None:
                    self.stopped_since = wall
                if wall - self.stopped_since < self.stop_hold_s:
                    return command(reason='confirming stationary before transition')
                if clearance >= 0:
                    self.state = 'RETURN' if uphill else 'DONE'
                    self.endpoint = self.stopped_since = None
                    self.progress_at = wall
                    self.progress_s = position
                    return command(reason='turn crossed and stopped' if uphill else 'finish crossed and stopped')
                if self.creep_attempted:
                    self.state = 'FAULT'
                    return command(reason='still short after creep')
                self.creeping = True
                self.creep_attempted = True
                self.progress_at = wall
                self.progress_s = position
                speed = direction * min(self.creep_speed, self.maximum)

        if direction * (position - self.progress_s) >= .03:
            self.progress_s, self.progress_at = position, wall
        if wall - self.progress_at > 2.5:
            self.state = 'FAULT'
            return command(reason='no wheel progress while commanding motion')
        trim = self.steering_trim(camera, speed, now, wall)
        return command(speed, trim, 'heading hold + camera' if trim else 'heading hold')
