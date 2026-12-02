import json
from pathlib import Path
import unittest
from robot_navigation.match_benchmark import scenarios,metrics,aggregate

ROOT=Path(__file__).resolve().parents[4]


class MatchBenchmark(unittest.TestCase):
    def test_reproducible_variations_do_not_mutate_baselines(self):
        templates={role:json.loads((ROOT/f'simulation/coppeliasim/runtime/event_{role}.json').read_text()) for role in ('evader','hunter','trader')}
        before=json.dumps(templates,sort_keys=True);values=scenarios(templates,2,20261201)
        self.assertEqual(values,scenarios(templates,2,20261201));self.assertEqual(len(values),6)
        self.assertEqual(before,json.dumps(templates,sort_keys=True))
        self.assertEqual(len(set(tuple(row['start_pose']) for row in values)),6)
        self.assertTrue(all(abs(row['start_pose'][0])<=.25 and abs(row['start_pose'][1])<=.25 for row in values))

    def test_trader_geometric_completion_cannot_hide_reverse_policy_failure(self):
        result=dict(scenario=dict(name='trader',role='trader'),won=True,success=False,undock_passed=False,collision_steps=0,
            referee=dict(out_of_bounds=False,referee_visited=['a','b','c','d'],core=dict(state='DONE',elapsed_s=236.)))
        row=metrics(result);self.assertTrue(row['objective_complete']);self.assertFalse(row['policy_valid_win'])
        self.assertEqual(row['score']['valid_trades'],4);self.assertIsNone(row['score']['points'])
        result['undock_passed']=True;self.assertTrue(metrics(result)['policy_valid_win'])
        result['route_reverse_passed']=False;self.assertFalse(metrics(result)['policy_valid_win'])
        result['route_reverse_passed']=True
        result['referee']['out_of_bounds']=True;self.assertFalse(metrics(result)['policy_valid_win'])

    def test_missing_referee_cannot_award_a_win_or_complete_the_batch(self):
        result=dict(scenario=dict(name='bad',role='hunter'),won=True,success=False,error='referee missing')
        self.assertFalse(metrics(result)['policy_valid_win'])
        summary=aggregate([result],2);self.assertFalse(summary['complete']);self.assertEqual(summary['completed'],1)
        self.assertEqual(summary['roles']['hunter']['policy_valid_wins'],0)

    def test_role_subset_completes_only_its_requested_trials(self):
        results=[dict(scenario=dict(name=f'trader{i}',role='trader'),won=True,success=True,undock_passed=True,route_reverse_passed=True,
                      collision_steps=0,referee=dict(out_of_bounds=False,referee_visited=['a','b','c','d'],core=dict(elapsed_s=200.))) for i in range(2)]
        report=aggregate(results,2,('trader',));self.assertTrue(report['complete']);self.assertEqual(report['required'],2)
        self.assertEqual(set(report['roles']),{'trader'});self.assertEqual(report['roles']['trader']['policy_valid_wins'],2)
