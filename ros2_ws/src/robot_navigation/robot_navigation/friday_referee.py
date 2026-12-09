"""Event 3 scoring from the simulated bodies and timestamped beep events."""
import math

from .event_common import BOUND, corners, zone
from .simulation_fixtures import shot_geometry


class FridayReferee:
    HUNTER_START_S = 60.
    MATCH_DURATION_S = 180.
    STATIONARY_S = 60.
    STATIONARY_DISPLACEMENT_M = .02
    LEAVE_DEADLINE_S = 120.
    SHOT_DURATION_S = .5

    def __init__(self, role, own_size, opponent_config, posts, covers):
        self.role = role
        self.own_size = own_size
        self.opponent_size = (opponent_config['length_m'], opponent_config['width_m'])
        self.posts = posts
        self.covers = covers
        self.result = None
        self.hide_s = None
        self.hide_xy = None
        self.home = None
        self.deployment_checked = False
        self.first_discovery_s = None
        self.stationary_minute_violation_at_s = None
        self.evader_displacement_from_hide_m = None
        self.evader_speed_mps = None
        self.out_of_bounds = False
        self.valid_hit = False
        self.beeps = []

    def beep(self, elapsed, duration, own_pose, opponent):
        """Evaluate the two footprint edges and clear LOS when the beep begins."""
        if self.result or own_pose is None or len(self.beeps) >= 3:
            return
        shot = dict(elapsed_s=elapsed, duration_s=duration, role='hunter',
                    actor='ours' if self.role == 'hunter' else 'opponent', valid=False, completed=False)
        if opponent and opponent['active']:
            pose = (opponent['x'], opponent['y'], opponent['yaw'])
            shot.update(shot_geometry(own_pose, pose, self.own_size, self.opponent_size, self.posts, self.covers))
            shot['valid'] = (elapsed >= self.HUNTER_START_S and duration >= self.SHOT_DURATION_S and
                             shot['within_rule_range'] and shot['line_of_sight'])
        self.beeps.append(shot)

    def tick(self, elapsed, own_pose, own_speed, own_state, opponent):
        if self.result or own_pose is None:
            return
        if opponent and opponent['active']:
            other_pose = (opponent['x'], opponent['y'], opponent['yaw'])
        else:
            other_pose = None
        if self.role == 'evader':
            evader, hunter = own_pose, other_pose
            evader_size, hunter_size = self.own_size, self.opponent_size
            hide_s = elapsed if own_state == 'HIDE' else None
            self.evader_speed_mps = own_speed
        else:
            evader, hunter = other_pose, own_pose
            evader_size, hunter_size = self.opponent_size, self.own_size
            hide_s = opponent.get('hide_s') if other_pose else None
            self.evader_speed_mps = math.hypot(opponent['vx'], opponent['vy']) if other_pose else None
        if self.hide_s is None and hide_s is not None:
            self.hide_s = hide_s
            self.hide_xy = evader[:2]
            self.home = zone(evader)
        # Native body pose is the scoring source. Speed remains a diagnostic.
        displacement = math.dist(evader[:2], self.hide_xy) if evader and self.hide_xy is not None else None
        self.evader_displacement_from_hide_m = displacement
        if opponent and opponent.get('first_discovery_s') is not None:
            self.first_discovery_s = opponent['first_discovery_s']

        if (self.role == 'evader' and other_pose and opponent.get('sees_our_robot') and
                opponent.get('state') == 'CHASE' and not self.beeps):
            geometry = shot_geometry(own_pose, other_pose, self.own_size, self.opponent_size,
                                     self.posts, self.covers)
            if geometry['within_rule_range'] and geometry['line_of_sight']:
                self.beep(elapsed, self.SHOT_DURATION_S, own_pose, opponent)
        for shot in self.beeps:
            if elapsed >= shot['elapsed_s'] + shot['duration_s'] - 1e-6:
                shot['completed'] = True
                self.valid_hit |= shot['valid']

        def footprint(pose, size):
            return corners(pose, *size) if pose else []

        def outside(points):
            return any(max(abs(x), abs(y)) > BOUND for x, y in points)

        evader_points = footprint(evader, evader_size)
        hunter_points = footprint(hunter, hunter_size)
        deployment_failed = False
        if elapsed >= self.HUNTER_START_S and evader_points and not self.deployment_checked:
            self.deployment_checked = True
            deployment_failed = self.hide_s is None or len({zone(p) for p in evader_points}) != 1
        if self.valid_hit:
            self.result = 'hunter_wins_hit'
        elif outside(evader_points):
            self.result = 'evader_out_of_bounds'
            self.out_of_bounds = self.role == 'evader'
        elif outside(hunter_points):
            self.result = 'hunter_out_of_bounds'
            self.out_of_bounds = self.role == 'hunter'
        elif deployment_failed:
            self.result = 'hunter_wins_rule_evader_not_deployed_in_one_zone'
        elif (self.hide_s is not None and self.first_discovery_s is None and
              elapsed < self.hide_s + self.STATIONARY_S and displacement is not None and
              displacement > self.STATIONARY_DISPLACEMENT_M + 1e-12 and  # Roundoff at exactly 2 cm.
              (elapsed < self.HUNTER_START_S or opponent is not None)):
            self.stationary_minute_violation_at_s = elapsed
            self.result = 'hunter_wins_rule_evader_moved_in_stationary_minute'
        elif (self.hide_s is not None and self.first_discovery_s is None and
              elapsed >= self.hide_s + self.LEAVE_DEADLINE_S and
              (own_state if self.role == 'evader' else opponent.get('state') if other_pose else None) == 'HIDE'):
            self.result = 'hunter_wins_rule_evader_left_late'
        elif (elapsed >= self.HUNTER_START_S and self.home and
              any(x * self.home[0] < 0 and y * self.home[1] < 0 for x, y in evader_points)):
            self.result = 'evader_wins_extracted'
        elif len(self.beeps) == 3 and all(shot['completed'] for shot in self.beeps):
            self.result = 'evader_wins_three_misses'
        elif elapsed >= self.MATCH_DURATION_S and opponent is not None:
            self.result = 'hunter_wins_timeout'
