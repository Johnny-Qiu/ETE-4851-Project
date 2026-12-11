"""Event 2 lane-centering race: HeadingRace's distance, turnaround, finish and tape logic, steered by LaneFilter.

Every valid frame from either camera, on both legs, corrects the lane estimate; wheels + IMU yaw carry it between
frames. Steering always targets the lane centre from the estimate, including while no camera sees the lane
(James 2026-12-08: keep racing on wheels + IMU). Base heading hold must be OFF in this mode (race_car.launch.py).
Design: docs/superpowers/specs/2026-12-08-race-lane-filter-design.md.
"""

import dataclasses
import math

from .heading_race import HeadingRace
from .lane_filter import LaneFilter, LaneSteer, to_lane_frame
from .race import finite


def drive_ready(state, lane_filter, modes=('4ws',)):
    """Base /drive/status allows a heading-fallback race: armed FW9 in 4WS, with the base heading hold blended ON
    for the default mode, or fully OFF in lane-filter mode (any base hold would fight the lane steering)."""
    state = state or {}
    if state.get('state') != 'armed' or state.get('fw') != '9' or state.get('steer_mode') not in modes:
        return False
    if lane_filter:
        return state.get('heading_hold') is False and state.get('heading_hold_blend') is False
    return state.get('heading_hold_blend') is True


class LaneRace(HeadingRace):
    # lane_rear_uphill False (race_car.launch lane_rear_uphill:=false, 2026-12-11): the rear camera does not correct
    # the lane estimate on LAUNCH/UPHILL/TURN. Race 08:31: with the front blank from 9.7 m, the sun-facing rear
    # alone pulled the estimate to y -1.1..-1.3 m and the car steered off left. Without it the estimate coasts on
    # wheels + IMU until the front sees the lane again. The start seed still uses both cameras.
    lane_rear_uphill = True
    yaw_history_s = 2.
    coasting_after_s = .5

    def reset(self):
        super().reset()
        self.filter = LaneFilter()
        self.steer = LaneSteer()
        self.yaws = []                # (stamp, yaw), oldest first
        self.last_accept = None
        self.last_steer = None

    def imu_input(self, stamp, received, yaw=None):
        super().imu_input(stamp, received)
        if yaw is None or not all(finite(value) for value in (stamp, received, yaw)) or stamp < 0:
            return
        if self.yaws and stamp <= self.yaws[-1][0]:
            return
        previous = self.yaws[-1] if self.yaws else None
        self.yaws.append((stamp, yaw))
        while self.yaws and stamp - self.yaws[0][0] > self.yaw_history_s:
            self.yaws.pop(0)
        if (previous is not None and self.filter.started and self.state not in ('IDLE', 'DONE', 'FAULT')
                and self.wheel is not None and stamp - previous[0] <= self.lease_s):
            self.filter.predict(self.wheel['vx'], yaw, stamp - previous[0])

    def yaw_at(self, stamp):
        if not self.yaws:
            return None
        return min(self.yaws, key=lambda sample: abs(sample[0] - stamp))[1]

    def fresh_yaw(self, now):
        return bool(self.yaws) and -.05 <= now - self.yaws[-1][0] <= self.lease_s

    def start(self, now, wall):
        if self.state != 'IDLE':
            return False, 'reset required before another start'
        if not self.fresh_yaw(now):
            return False, 'fresh IMU yaw required for the lane filter'
        yaw = self.yaws[-1][1]
        ys, psis = [], []
        for camera, row in self.lanes.items():
            if self.fresh(row, now, wall):
                y, psi = to_lane_frame(camera, row['lateral_offset_m'], row['heading_err_rad'])
                ys.append(y - self.cameras[camera]['xyz'][0] * math.sin(psi))
                psis.append(psi)
        ok, why = super().start(now, wall)
        if not ok:
            return ok, why
        # Seed from the cameras only when BOTH are fresh and agree; otherwise trust the hand staging at the centre.
        # A lone or disagreeing camera may sit on a seam, and seeding from it would gate the good camera out for
        # the whole run (final review 2026-12-08).
        if len(ys) == 2 and max(ys) - min(ys) <= self.filter.reacquire_spread_m:
            self.filter.start(yaw, sum(ys) / 2, sum(psis) / 2)
        else:
            self.filter.start(yaw, 0.)
        return True, 'race started with lane filter'

    def lane_input(self, value, now, received):
        if not super().lane_input(value, now, received):
            return False
        if self.filter.started:
            camera = value['camera']
            if camera == 'rear' and not self.lane_rear_uphill and self.state in ('LAUNCH', 'UPHILL', 'TURN'):
                return True
            result = self.filter.update(camera, value['lateral_offset_m'], value['heading_err_rad'],
                                        value['confidence'], self.cameras[camera]['xyz'][0],
                                        self.yaw_at(value['stamp']), value['stamp'])
            if result != 'rejected':
                self.last_accept = now
        return True

    def steering_trim(self, camera, speed, now, wall):
        # Commanded speed, not wheel speed: base_node turns (vx, wz) into wheel angles with the commanded vx, so
        # the sign of v here must match it (they differ for a moment at the turnaround).
        dt = 0. if self.last_steer is None else max(0., min(self.lease_s, now - self.last_steer))
        self.last_steer = now
        if not self.filter.started or not self.yaws:
            return 0.
        psi = self.filter.psi(self.yaws[-1][1])
        return self.steer.step(self.filter.y, psi, speed, self.wheelbase, dt)

    def tick(self, now, wall):
        command = super().tick(now, wall)
        if command.reason.startswith('heading hold'):
            coasting = self.last_accept is None or now - self.last_accept > self.coasting_after_s
            reason = 'lane centre (coasting)' if coasting else 'lane centre'
            self.last_reason = reason
            command = dataclasses.replace(command, reason=reason)
        return command

    def lane_status(self):
        f = self.filter
        psi = f.psi(self.yaws[-1][1]) if f.started and self.yaws else None
        return dict(lane_y=f.y if f.started else None, lane_psi=psi, lane_sigma_y=f.sigma_y if f.started else None,
                    lane_accepted=f.accepted, lane_rejected=f.rejected, lane_reacquired=f.reacquired)
