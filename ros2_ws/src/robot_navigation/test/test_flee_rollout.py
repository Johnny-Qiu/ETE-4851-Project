"""flee_rollout.py: the simulated-chase escape (Evader flee_rollout, default off)."""
import math
import unittest

from robot_navigation.evader import EVADER_PROFILES, Evader
from robot_navigation.event_common import Observation, Track
from robot_navigation.flee_rollout import candidates, simulate

HOME = (1, -1)                      # parked at (13, -0.8); safe zone x < 0, y > 0
POSE = (13., -.8, math.pi)          # facing the origin
HUNTER = (5., 0., 0., 1.3)          # 8 m away, coming straight at us


class FleeRolloutTest(unittest.TestCase):
    def test_head_on_the_long_way_round_lasts_longer_than_driving_at_the_hunter(self):
        # Caught scores -10 + 0.1 * seconds: the worst-case pursuer gets us either way, but seconds later.
        score = simulate(POSE, 0., HUNTER, [[(-.8, .8)]] + candidates(POSE, HOME), HOME, 1.5)
        self.assertLess(score[0], -9.6)
        self.assertGreater(score.max(), score[0] + .4)

    def test_hunter_from_the_side_leaves_a_safe_route(self):
        a = .8   # 46 deg off our nose, 8 m away
        hunter = (POSE[0] - 8 * math.cos(a), POSE[1] - 8 * math.sin(a), a, 1.3)
        self.assertGreater(simulate(POSE, 0., hunter, candidates(POSE, HOME), HOME, 1.5).max(), 0.)

    def test_every_candidate_stays_inside_the_field(self):
        for route in candidates((13., 13., 0.), (1, 1)):
            self.assertTrue(all(max(abs(x), abs(y)) <= 13.6 for x, y in route))

    def fleeing(self, **kw):
        e = Evader([], **dict(EVADER_PROFILES['typical'], hide_seed=1, **kw))
        e.state, e.home, e.arrive, e.flee_reason = 'FLEE', HOME, 30., 'discovered: test'
        return e

    def obs(self, now, tracks=()):
        return Observation(now=now, pose=POSE, tracks=list(tracks), hit_confirmed=False, line_of_sight=lambda a, b: True,
                           linear_speed_mps=0., angular_speed_rps=0.)

    def hunter(self, now):
        return Track(id='h', x=HUNTER[0], y=HUNTER[1], vx=1.3, vy=0., seen=now)

    def test_off_by_default(self):
        e = self.fleeing()
        e.tick(self.obs(70., [self.hunter(70.)]))
        self.assertFalse(e.flee_rollout or e.rollout_on)

    def test_unseen_hunter_keeps_coming(self):
        e = self.fleeing(flee_rollout=True)
        d = e.tick(self.obs(70., [self.hunter(70.)]))
        self.assertEqual(d.state, 'FLEE')
        self.assertTrue(e.rollout_on)
        x0 = e.belief[1][0]
        for k in range(1, 21):
            e.tick(self.obs(70. + .05 * k + .3))
        self.assertGreater(e.belief[1][0], x0 + .8)


if __name__ == '__main__':
    unittest.main()
