"""Empirical plant profile, independent of ROS and unconfirmed wheel diameter.

Coasting uses a finite-duration power curve. Its exponent fits BOTH the measured
full-speed distance and duration; lower-speed coasting is an interpolation.
"""
import math


def interpolate(points, x):
    sign = -1 if x < 0 else 1
    x = min(abs(x), 1.)
    for (a, u), (b, v) in zip(points, points[1:]):
        if x <= b:
            return sign * (u + (v-u)*(x-a)/(b-a))
    return sign * points[-1][1]


def profile(geometry, surface='grass', steering_center_to_lock_s=None,
            drift_deg_per_5m=19.):
    if surface not in ('pavement', 'grass'):
        raise ValueError('surface must be pavement or grass')
    if not math.isfinite(drift_deg_per_5m) or abs(drift_deg_per_5m) > 31:
        raise ValueError('drift must be finite and within the measured +/-31 deg/5m envelope')
    measured = geometry.get('steering_center_to_lock_s')
    steering = measured if measured is not None else steering_center_to_lock_s
    if steering is None or not math.isfinite(steering) or steering <= 0:
        raise ValueError('J6 unmeasured: explicitly supply provisional steering_center_to_lock_s')
    cal = geometry['drive_calibration']
    p = dict(cal[surface], surface=surface, speed_90_percent_s=cal['speed_90_percent_s'],
             launch_slip_duration_s=cal['launch_slip_duration_s'],
             launch_slip_min_throttle=cal['launch_slip_min_throttle'],
             front_launch_extra_distance_m=cal['front_launch_extra_distance_m'],
             drift_deg_per_5m=drift_deg_per_5m,
             drift_is_scenario_parameter=True,
             steering_center_to_lock_s=steering,
             steering_speed_measured=measured is not None)
    p['max_speed_mps'] = p['throttle_speed_mps'][-1][1]
    p['coast_exponent'] = p['max_speed_mps']*p['coast_stop_time_s']/p['coast_stop_distance_m']-1
    return p


class Plant:
    """Reference used for profile QA; Lua executes this same law in CoppeliaSim."""
    def __init__(self, parameters):
        self.p = parameters
        self.velocity = 0.
        self.distance = 0.
        self.front_extra = 0.
        self.elapsed = 0.
        self.launch_time = None
        self.coast_time = None
        self.coast_velocity = 0.

    def step(self, throttle, dt):
        target = interpolate(self.p['throttle_speed_mps'], throttle)
        if target and abs(self.velocity) < .001 and self.launch_time is None:
            self.launch_time = self.elapsed if abs(throttle) >= self.p['launch_slip_min_throttle'] else -100.
        if target == 0:
            if self.coast_time is None:
                self.coast_time, self.coast_velocity = self.elapsed, self.velocity
            fraction = abs(self.coast_velocity)/self.p['max_speed_mps']
            duration = self.p['coast_stop_time_s']*fraction
            t0, t1 = self.elapsed-self.coast_time, self.elapsed+dt-self.coast_time
            power = self.p['coast_exponent']
            def area(t):
                if duration <= 0: return 0.
                f = max(0., 1-t/duration)
                return self.coast_velocity*duration/(power+1)*(1-f**(power+1))
            self.distance += area(t1)-area(t0)
            self.velocity = self.coast_velocity*max(0., 1-t1/duration)**power if duration else 0.
            if self.velocity == 0: self.launch_time = None
        else:
            self.coast_time = None
            tau = self.p['speed_90_percent_s']/math.log(10)
            old = self.velocity
            self.velocity = target+(old-target)*math.exp(-dt/tau)
            self.distance += target*dt+(old-target)*tau*(1-math.exp(-dt/tau))
        if self.launch_time is not None:
            duration = self.p['launch_slip_duration_s']
            overlap = max(0., min(self.elapsed+dt-self.launch_time, duration)-max(0., self.elapsed-self.launch_time))
            self.front_extra += math.copysign(self.p['front_launch_extra_distance_m']*overlap/duration, target or self.coast_velocity or 1.)
        self.elapsed += dt
        return self.velocity


def steps_due(wall_elapsed, sim_elapsed, physics_dt, max_steps=8):
    """Catch up elapsed wall time, rather than changing speed with command Hz."""
    if physics_dt <= 0: raise ValueError('physics_dt must be positive')
    return min(max_steps, max(0, int(math.floor((wall_elapsed-sim_elapsed+1e-8)/physics_dt))))
