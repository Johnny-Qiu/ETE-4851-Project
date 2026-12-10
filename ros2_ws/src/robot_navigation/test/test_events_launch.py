"""events.launch.py: the simple follower's speed cap defaults by role (CoppeliaSim planner_1208d, 2026-12-08)."""
import importlib.util
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'events.launch.py'


def load_launch():
    """Import the launch file with the ROS launch packages stubbed (only plain functions are tested)."""
    stubs = {}
    for name in ('ament_index_python', 'ament_index_python.packages', 'launch', 'launch.actions',
                 'launch.launch_description_sources', 'launch.substitutions', 'launch_ros', 'launch_ros.actions'):
        stubs[name] = types.ModuleType(name)
    stubs['ament_index_python.packages'].get_package_share_directory = lambda _: '/share'
    stubs['launch'].LaunchDescription = object
    for attr in ('DeclareLaunchArgument', 'IncludeLaunchDescription', 'OpaqueFunction'):
        setattr(stubs['launch.actions'], attr, object)
    stubs['launch.launch_description_sources'].PythonLaunchDescriptionSource = object
    stubs['launch.substitutions'].LaunchConfiguration = object
    stubs['launch_ros.actions'].Node = object
    with mock.patch.dict(sys.modules, stubs):
        spec = importlib.util.spec_from_file_location('events_launch', LAUNCH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


class EventsLaunchTest(unittest.TestCase):
    def setUp(self):
        self.launch = load_launch()

    def cap(self, role, max_speed=''):
        return self.launch.follower_max_speed({'role': role, 'max_speed': max_speed}.get)

    def test_evader_follower_reaches_its_flee_speed(self):
        # At 1.0 m/s the typical 1.0 m/s Hunter tailed the fleeing Evader: 7 hits in 12 (planner_1208d).
        self.assertEqual(self.cap('evader'), '1.5')

    def test_other_roles_keep_one_metre_per_second(self):
        self.assertEqual(self.cap('hunter'), '1.0')
        self.assertEqual(self.cap('trader'), '1.0')

    def test_explicit_max_speed_wins(self):
        # events_car.launch.py passes max_speed 1.0 for the real car until a grass test clears 1.5.
        self.assertEqual(self.cap('evader', '1.0'), '1.0')
        self.assertEqual(self.cap('hunter', '1.3'), '1.3')


    def test_evader_deploy_speed_reaches_the_node_only_when_set(self):
        opts = lambda **kw: self.launch.evader_options({'evader_profile': '', 'evader_deploy_speed': '0.0', **kw}.get)  # noqa: E731
        self.assertEqual(opts(), {})
        self.assertEqual(opts(evader_deploy_speed='1.5', evader_profile='typical'),
                         {'evader_profile': 'typical', 'evader_deploy_speed': 1.5})

    def test_evader_flee_away_deg_reaches_the_node_only_when_set(self):
        base = {'evader_profile': '', 'evader_deploy_speed': '0.0', 'evader_flee_away_deg': '0.0'}
        opts = lambda **kw: self.launch.evader_options({**base, **kw}.get)  # noqa: E731
        self.assertEqual(opts(), {})
        self.assertEqual(opts(evader_flee_away_deg='45'), {'evader_flee_away_deg': 45.})
        self.assertEqual(opts(evader_flee_rollout='1.2'), {'evader_flee_rollout': 1.2})


if __name__ == '__main__':
    unittest.main()


class CrabDodgeLaunchTest(unittest.TestCase):
    def setUp(self):
        self.launch = load_launch()

    def on(self, **kw):
        return self.launch.crab_dodge({'trader_crab_dodge': 'false', 'controller': 'simple', 'role': 'trader', **kw}.get)

    def test_default_off_and_trader_only(self):
        self.assertFalse(self.on())
        self.assertTrue(self.on(trader_crab_dodge='true'))
        self.assertFalse(self.on(trader_crab_dodge='true', role='evader'))

    def test_needs_the_simple_follower(self):
        with self.assertRaises(RuntimeError):
            self.on(trader_crab_dodge='true', controller='mppi')
