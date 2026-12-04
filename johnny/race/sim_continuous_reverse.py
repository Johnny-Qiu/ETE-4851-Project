"""Simulation-only Event 2 reversal without a stationary turnaround dwell.

Not selected by race_car.launch.py or the physical-car race_runner.
"""
from robot_navigation.race import Race, Command


class ContinuousRace(Race):
    def tick(self, now, wall):
        if self.state in ('LAUNCH', 'UPHILL') and self.started is not None:
            distance = self.distance('front', now)
            edge = None if distance is None else distance-self.cameras['front']['lens_to_edge_m']
            ready = self.fresh(self.wheel, now, wall) and self.fresh(self.lanes.get('front'), now, wall)
            if ready and edge is not None and edge <= -self.target_overshoot:
                if not self.fresh(self.lanes.get('rear'), now, wall):
                    return Command(self.state, 'front', reason='waiting for fresh rear lane')
                self.state = 'RETURN'
                self.turn_crossed = True
                self.return_since = None
                self.stopped_since = None
                return super().tick(now, wall)
            # Keep travelling to the crossing target instead of entering the
            # baseline coast/stopped-confirmation/creep/steering-lead sequence.
            target = self.target_overshoot
            self.target_overshoot = target+2*self.length
            try:
                return super().tick(now, wall)
            finally:
                self.target_overshoot = target
        return super().tick(now, wall)
