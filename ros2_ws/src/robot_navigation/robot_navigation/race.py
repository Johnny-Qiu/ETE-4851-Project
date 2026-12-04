"""Event 2 controller. No ROS, simulator, arming, or hardware dependencies.

Tape is an observed fixed plane, tracked using fresh wheel feedback through the
camera's near blind region. Explicit course length rejects unrelated tile seams;
wheel travel is a plausibility check, not a substitute tape detection.
"""
import math
from dataclasses import dataclass

from .calibration import profile
from .race_braking import brake_trigger_distance_m


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


@dataclass
class Command:
    state: str
    mode: str
    vx: float = 0.
    wz: float = 0.
    reason: str = ''


class Race:
    lease_s = .2

    def __init__(self, geometry, cameras, course_length_m, surface='pavement',
                 start_edge_gap_m=0., speed_fraction=1., target_overshoot_m=.2,
                 tape_width_m=.05, tape_distance_bias_m=.05, race_timeout_s=120.):
        if not finite(course_length_m) or course_length_m <= 1.:
            raise ValueError('Measured/configured course_length_m > 1 is required')
        if not finite(start_edge_gap_m) or not 0 <= start_edge_gap_m <= .5:
            raise ValueError('Explicit staging gap must be 0..0.5 m')
        if not finite(speed_fraction) or not 0 < speed_fraction <= 1:
            raise ValueError('speed_fraction must be (0,1]')
        if not finite(race_timeout_s) or race_timeout_s <= 0:
            raise ValueError('race_timeout_s must be finite and positive')
        self.timeout_s = race_timeout_s
        for name, value, low, high in [('target_overshoot_m', target_overshoot_m, 0., .5),
                                      ('tape_width_m', tape_width_m, .001, .2),
                                      ('tape_distance_bias_m', tape_distance_bias_m, 0., .2)]:
            if not finite(value) or not low <= value <= high:
                raise ValueError(f'{name} must be {low}..{high} m')
        self.target_overshoot = target_overshoot_m
        self.tape_width = tape_width_m
        self.tape_bias = tape_distance_bias_m
        self.p = profile(geometry, surface)
        self.cameras = cameras
        if any(not c['braking_geometry_ready'] for c in cameras.values()):
            raise ValueError('Both measured camera/tire-edge mounts are required')
        self.length = course_length_m
        self.initial_s = -geometry['wheelbase_m']/2-geometry['wheel_radius_m']-start_edge_gap_m
        self.wheelbase = geometry['wheelbase_m']
        self.geometry_rate = geometry['telemetry_rate_hz']
        self.lock = math.radians(geometry['steering_lock_angle_deg'])
        self.maximum = self.p['max_speed_mps']*speed_fraction
        self.reset()

    def reset(self):
        self.state = 'IDLE'
        self.started = None
        self.wheel = None
        self.lanes = {}
        self.planes = {}
        self.s = self.initial_s
        self.stopped_since = None
        self.turn_crossed = False
        self.finish_s = None
        self.rejected_tapes = 0
        self.last_reason = ''
        self.return_since = None

    @property
    def mode(self):
        if self.state in ('IDLE', 'LAUNCH', 'UPHILL', 'TURN'): return 'front'
        if self.state in ('RETURN', 'FINISH'): return 'rear'
        return '4ws'

    def heading(self):
        name = 'rear' if self.mode == 'rear' else 'front'
        return self.lanes.get(name, {}).get('heading_err_rad', 0.)

    def course_velocity(self, vx, wz):
        # Single-steering axle gives centre lateral velocity +/- L*wz/2.
        c = self.wheelbase/2 * (1 if self.mode == 'front' else -1 if self.mode == 'rear' else 0)
        return vx*math.cos(self.heading())-c*wz*math.sin(self.heading())

    def wheel_input(self, stamp, vx, wz, received):
        if not all(finite(v) for v in (stamp, vx, wz, received)) or stamp < 0: return False
        if self.wheel is not None:
            old = self.wheel
            dt = stamp-old['stamp']
            if dt <= 0: return False
            # Never integrate missing feedback across a long outage.
            if dt <= self.lease_s:
                self.s += self.course_velocity((old['vx']+vx)/2, (old['wz']+wz)/2)*dt
            elif self.started is not None:
                self.state = 'FAULT'
                self.last_reason = 'wheel feedback gap; reset required'
        self.wheel = dict(stamp=stamp, vx=vx, wz=wz, received=received)
        return True

    def position(self, now):
        dt = max(0., min(self.lease_s, now-self.wheel['stamp'])) if self.wheel else 0.
        return self.s+(self.course_velocity(self.wheel['vx'], self.wheel['wz'])*dt if self.wheel else 0.)

    def lane_input(self, value, now, received):
        name = value.get('camera')
        keys = ('stamp', 'lateral_offset_m', 'heading_err_rad', 'lane_width_m', 'confidence')
        if name not in self.cameras or not all(finite(value.get(k)) for k in keys): return False
        if not -.05 <= now-value['stamp'] <= self.lease_s or not 0 <= value['confidence'] <= 1: return False
        if abs(value['lane_width_m']-1.524) > .05 or abs(value['heading_err_rad']) > .6: return False
        if name in self.lanes and value['stamp'] <= self.lanes[name]['stamp']: return False
        tape = value.get('tape_distance_m')
        if tape is not None and (not finite(tape) or tape < 0): return False
        if value['confidence'] < .5: return False
        self.lanes[name] = dict(value, received=received)
        if tape is not None and self.wheel and abs(value['stamp']-self.wheel['stamp']) <= self.lease_s:
            camera = self.cameras[name]
            x = self.position(value['stamp'])+camera['xyz'][0]*math.cos(value['heading_err_rad'])
            # Detector reports the near tape edge, about 5 cm early in J19.
            # Store the corrected FAR edge, including the full tape width.
            plane = x+camera['direction']*(tape+self.tape_bias+self.tape_width)
            expected = (self.length if name == 'front' else 0.)+camera['direction']*self.tape_width/2
            if abs(plane-expected) <= .75:
                self.planes[name] = plane
            else: self.rejected_tapes += 1
        return True

    def fresh(self, row, now, wall):
        return row is not None and -.05 <= now-row['stamp'] <= self.lease_s and 0 <= wall-row['received'] <= self.lease_s

    def start(self, now, wall):
        if self.state != 'IDLE': return False, 'reset required before another start'
        if not self.fresh(self.wheel, now, wall) or not self.fresh(self.lanes.get('front'), now, wall):
            return False, 'fresh front lane and wheel feedback required'
        if abs(self.wheel['vx']) > .03 or abs(self.wheel['wz']) > .05:
            return False, 'stationary start required'
        self.started = now
        self.state = 'LAUNCH'
        return True, 'race started'

    def distance(self, name, now):
        if name not in self.planes: return None
        c = self.cameras[name]
        x = self.position(now)+c['xyz'][0]*math.cos(self.heading())
        return c['direction']*(self.planes[name]-x)

    def tick(self, now, wall):
        def command(v=0., w=0., reason=''):
            self.last_reason = reason
            return Command(self.state, self.mode, v, w, reason)
        if self.state in ('IDLE', 'DONE', 'FAULT'): return command(reason=self.last_reason)
        if self.started is None or now < self.started or now-self.started > self.timeout_s:
            self.state = 'FAULT'
            return command(reason='clock reset or race timeout; reset required')
        if not self.fresh(self.wheel, now, wall):
            self.stopped_since = None
            return command(reason='wheel feedback lost')
        camera = 'rear' if self.mode == 'rear' else 'front'
        distance = self.distance(camera, now)
        edge = None if distance is None else distance-self.cameras[camera]['lens_to_edge_m']
        if camera == 'rear' and edge is not None and edge <= 0 and self.finish_s is None:
            self.finish_s = now-self.started
        if self.state == 'TURN':
            self.turn_crossed |= edge is not None and edge <= 0.
        if self.state == 'FINISH' or self.state == 'TURN':
            stopped = abs(self.wheel['vx']) < .03 and abs(self.wheel['wz']) < .05
            if stopped:
                if self.stopped_since is None: self.stopped_since = now
                if now-self.stopped_since >= .12:
                    target_reached = edge is not None and edge <= -self.target_overshoot
                    if self.state == 'FINISH' and target_reached:
                        self.state = 'DONE'
                        return command(reason='finished and stopped')
                    if self.state == 'TURN' and self.turn_crossed and target_reached:
                        if not self.fresh(self.lanes.get('rear'), now, wall): return command(reason='waiting for rear lane')
                        self.state = 'RETURN'
                        self.return_since = now
                        self.stopped_since = None
                        return command(reason='turn stopped; select rear before reverse')
                    # Conservative early stop: creep across the observed plane.
                    if self.fresh(self.lanes.get(camera), now, wall) and edge is not None:
                        return command(.15 if camera == 'front' else -.15,
                                       reason='creep beyond tape far edge')
            else: self.stopped_since = None
            return command(reason='coasting to stop')
        lane = self.lanes.get(camera)
        if not self.fresh(lane, now, wall): return command(reason='lane lost')
        expected_edge = (self.length-self.position(now) if camera == 'front' else self.position(now))-abs(self.cameras[camera]['tire_edge_x_m'])
        if distance is None and expected_edge < 1.:
            return command(reason='expected tape not observed')
        if self.state == 'LAUNCH' and now-self.started >= .5: self.state = 'UPHILL'
        fraction = min(1., abs(self.wheel['vx'])/self.p['max_speed_mps'])
        stopping = self.p['coast_stop_distance_m']*fraction*fraction
        # Latest Johnny decision: target 20 cm past the far edge on BOTH legs.
        # Subtract after the nonnegative brake helper so low-speed runs can
        # continue past the line before releasing throttle. One period reserves
        # command latency; stopped short runs creep to the target, then stop.
        trigger = brake_trigger_distance_m(stopping, self.cameras[camera]['lens_to_edge_m'],
                                           abs(self.wheel['vx'])/self.geometry_rate)-self.target_overshoot
        if distance is not None and distance <= trigger:
            self.state = 'FINISH' if self.state == 'RETURN' else 'TURN'
            self.stopped_since = None
            return command(reason='J7 far-edge brake trigger')
        if self.state == 'RETURN' and self.return_since is not None and now-self.return_since < .08:
            return command(reason='rear steering selection lead')
        vx = self.maximum * (-1 if self.state == 'RETURN' else 1)
        look = max(.4, abs(self.wheel['vx'])*.6)
        curvature = -2*(lane['lateral_offset_m']+look*math.sin(lane['heading_err_rad']))/(look*look)
        omega = abs(vx)*curvature
        # Speed-dependent single-axle virtual lock, reduced during launch.
        lock = self.lock*(.2 if self.state == 'LAUNCH' else max(.35, 1-.65*abs(self.wheel['vx'])/self.p['max_speed_mps']))
        omega = max(-abs(vx)*math.tan(lock)/self.wheelbase, min(abs(vx)*math.tan(lock)/self.wheelbase, omega))
        return command(vx, omega)
