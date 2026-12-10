"""Regression checks for Friday diagnostics without launching ROS or CoppeliaSim."""
from pathlib import Path
import tempfile
import unittest

from PIL import Image

from event3_friday_evidence import attach_evidence, audit_run, clip_intervals


class FridayEvidenceTest(unittest.TestCase):
    def setUp(self):
        self.result = dict(scenario={'role': 'evader'}, success=True, terminal_reached=True, won=True)
        self.trace = dict(
            referee=[dict(referee_start_s=10.0, elapsed_s=i / 10, out_of_bounds=False,
                          stationary_minute_violation=False, time_to_hide_s=0.0, core={'state': 'HIDE'})
                     for i in range(81)],
            samples=[dict(t=10 + i / 10, x=1.0, y=1.0, yaw=0.0, v=0.0) for i in range(81)],
            contacts=[dict(time=10, collision_steps=0), dict(time=18, collision_steps=0)],
            match_end_t=18.0,
        )

    def test_waiting_while_hidden_has_no_stuck_interval(self):
        audit = audit_run(self.result, self.trace)
        self.assertFalse(audit['stuck_over_5_s'])
        self.assertFalse(audit['stationary_minute_violation'])
        self.assertEqual(audit['time_to_hide_s'], 0.0)
        self.assertEqual(audit['failures'], [])

    def test_movement_goal_flags_continuous_lack_of_progress(self):
        for row in self.trace['referee']:
            row['core'] = dict(state='DEPLOY', goal=[4.0, 4.0, 0.0])
        audit = audit_run(self.result, self.trace)
        self.assertEqual(audit['stuck_intervals'], [dict(start_s=0.0, end_s=8.0, duration_s=8.0)])
        self.assertEqual(audit['failures'][0]['elapsed_s'], 5.0)
        self.trace['match_end_t'] = 15.0
        self.assertFalse(audit_run(self.result, self.trace)['stuck_over_5_s'])

    def test_contact_batches_use_aliases_and_exclude_prestart(self):
        self.trace['samples'][9]['v'] = -0.2
        self.trace['contacts'] = [
            dict(time=9.8, collision_steps=1, last_collision_time=9.8),
            dict(time=11.04, collision_steps=3, last_collision_time=11.02, samples=[
                dict(t=11.0, collision_steps=2, last_collision_time=11.0, aliases=['ScenarioCover1']),
                dict(t=11.02, collision_steps=3, last_collision_time=11.02, aliases=['ScenarioCover1']),
            ]),
            dict(time=12.04, collision_steps=4, last_collision_time=12.0, samples=[
                dict(t=12.0, collision_steps=4, last_collision_time=12.0, aliases=['/UPost2']),
            ]),
        ]
        audit = audit_run(self.result, self.trace)
        self.assertEqual(audit['collision_steps'], 3)
        self.assertEqual(audit['block_contacts'], 1)
        self.assertEqual(audit['post_contacts'], 1)
        self.assertTrue(audit['reversing_into_cover'])
        self.assertEqual([row['kind'] for row in audit['failures']],
                         ['block_contact', 'reverse_into_cover', 'post_contact'])

    def test_missing_contact_alias_never_implies_clear_block_or_post(self):
        self.trace['contacts'].append(dict(time=11.1, collision_steps=1, last_collision_time=11.0))
        self.trace['contacts'][-2]['collision_steps'] = 1
        audit = audit_run(self.result, self.trace)
        self.assertIsNone(audit['block_contacts'])
        self.assertIsNone(audit['post_contacts'])
        self.assertIsNone(audit['reversing_into_cover'])
        self.assertEqual(audit['failures'][0]['kind'], 'unclassified_contact')

    def test_stationary_and_oob_findings_use_referee_timestamps(self):
        for ref in self.trace['referee'][30:]:
            ref['stationary_minute_violation'] = True
            ref['stationary_minute_violation_at_s'] = 2.9
        for ref in self.trace['referee'][50:]:
            ref['out_of_bounds'] = True
        audit = audit_run(self.result, self.trace)
        self.assertTrue(audit['stationary_minute_violation'])
        self.assertTrue(audit['out_of_bounds'])
        self.assertEqual([row['elapsed_s'] for row in audit['failures']], [2.9, 5.0])

    def test_failed_run_writes_a_playable_recorded_trace(self):
        self.result.update(success=False, won=False, outcome='hunter_hit')
        with tempfile.TemporaryDirectory() as tmp:
            audit = attach_evidence(tmp, self.result, self.trace)
            with Image.open(Path(tmp) / audit['failure_clip']) as clip:
                self.assertTrue(clip.is_animated)
                self.assertEqual(clip.format, 'GIF')
        self.assertEqual(audit['clip']['source'], 'recorded_trace')
        self.assertEqual(audit['clip']['intervals_s'], [(0.0, 8.0)])
        self.assertEqual(clip_intervals([{'elapsed_s': 20}, {'elapsed_s': 15 + 20}], 40),
                         [(12.0, 22.0), (27.0, 37.0)])

    def test_encounter_keeps_scripted_sensor_times_and_referee_tag(self):
        self.result.update(success=False, won=False, outcome='hunter_wins_hit')
        self.trace['opponent'] = [
            dict(time=17., lidar_first_seen_s=6., camera_first_seen_s=2.,
                 first_discovery_s=2.5, discovery_sensor='camera'),
            dict(time=19., first_discovery_s=9., discovery_sensor='lidar'),
        ]
        self.trace['referee'][31]['core'] = dict(state='FLEE', flee_reason='discovery', hunter_seen=[3.1, 1., 2.])
        self.trace['referee'][-1]['beeps'] = [
            dict(valid=False, completed=True, elapsed_s=4., duration_s=.5, actor='opponent'),
            dict(valid=True, completed=True, elapsed_s=7., duration_s=.5, actor='opponent'),
        ]
        encounter = audit_run(self.result, self.trace)['encounter']
        self.assertEqual(encounter['scripted_role'], 'hunter')
        self.assertEqual(encounter['scripted_first_lidar_s'], 6.)
        self.assertEqual(encounter['scripted_first_camera_s'], 2.)
        self.assertEqual(encounter['scripted_discovery_s'], 2.5)
        self.assertEqual(encounter['scripted_discovery_sensor'], 'camera')
        self.assertEqual(encounter['our_evader_flee_s'], 3.1)
        self.assertEqual(encounter['tag_begin_s'], 7.)
        self.assertEqual(encounter['tag_s'], 7.5)
        self.assertEqual(encounter['tag_actor'], 'opponent')

    def test_hunter_engagement_is_distinct_from_the_scripted_evader_discovery(self):
        self.result['scenario']['role'] = 'hunter'
        self.trace['referee'][20]['core']['state'] = 'INTERCEPT'
        self.trace['opponent'] = [dict(time=16., first_discovery_s=3., discovery_sensor='lidar')]
        encounter = audit_run(self.result, self.trace)['encounter']
        self.assertEqual(encounter['scripted_role'], 'evader')
        self.assertEqual(encounter['scripted_discovery_s'], 3.)
        self.assertEqual(encounter['our_hunter_lidar_engagement_s'], 2.)
        self.assertIsNone(encounter['tag_s'])

    def test_startup_error_has_no_match_trace_to_replay(self):
        self.result.update(success=False, won=False, terminal_reached=False, error='Nav2 unavailable')
        with tempfile.TemporaryDirectory() as tmp:
            audit = attach_evidence(tmp, self.result, {})
            self.assertTrue((Path(tmp) / audit['failure_clip']).is_file())
        self.assertEqual(audit['clip']['source'], 'startup_diagnostic')
        self.assertIsNone(audit['elapsed_s'])
        self.assertIsNone(audit['out_of_bounds'])


if __name__ == '__main__':
    unittest.main()
