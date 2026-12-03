import json
import math
from pathlib import Path
import unittest

from robot_description.camera_geometry import load_cameras
from robot_navigation.race import Race

ROOT = Path(__file__).resolve().parents[4]


class RaceTests(unittest.TestCase):
    def setUp(self):
        self.geometry = json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        self.cameras = load_cameras(ROOT/'johnny/config/camera_geometry.json', ROOT/'simulation/coppeliasim/config/camera_mounts.json')
        self.race = Race(self.geometry, self.cameras, 6., start_edge_gap_m=.02)

    def lane(self, t=1., camera='front', **kw):
        return dict(stamp=t, camera=camera, lateral_offset_m=0., heading_err_rad=0., lane_width_m=1.524, confidence=1., tape_distance_m=None, **kw)

    def feed(self, t=1., vx=0., wz=0., camera='front', lane=None):
        self.race.wheel_input(t, vx, wz, t)
        self.race.lane_input(lane or self.lane(t, camera), t, t)

    def start(self):
        self.feed()
        self.assertTrue(self.race.start(1., 1.)[0])

    def test_explicit_start_stationary_and_no_automatic_motion(self):
        self.assertEqual(self.race.tick(1., 1.).vx, 0.)
        self.assertFalse(self.race.start(1., 1.)[0])
        self.feed(vx=.1)
        self.assertFalse(self.race.start(1., 1.)[0])
        self.feed(1.04)
        self.assertTrue(self.race.start(1.04, 1.04)[0])
        self.assertEqual(self.race.tick(1.04, 1.04).mode, 'front')
        self.assertEqual(self.race.tick(1.04, 1.04).vx, 1.67)
        self.assertFalse(self.race.start(1.04, 1.04)[0])

    def test_lane_loss_receipt_and_source_lease_stop_straight(self):
        self.start()
        for i in range(1, 7): self.race.wheel_input(1.+i*.04, 1., 0., 1.+i*.04)
        cmd = self.race.tick(1.24, 1.24)
        self.assertEqual((cmd.vx, cmd.wz, cmd.reason), (0., 0., 'lane lost'))
        self.race.lane_input(self.lane(1.24), 1.24, 1.24)
        self.assertGreater(self.race.tick(1.24, 1.24).vx, 0)
        # Frozen ROS clock must not extend the wall receipt lease.
        self.assertEqual(self.race.tick(1.24, 1.5).vx, 0.)
        self.assertFalse(self.race.lane_input(self.lane(2.), 1.24, 1.5))

    def test_corrupt_out_of_order_and_low_confidence_do_not_refresh(self):
        self.start()
        for key, val in [('confidence', .49), ('stamp', float('nan')), ('heading_err_rad', True), ('tape_distance_m', float('inf'))]:
            row = self.lane(1.04); row[key] = val
            self.assertFalse(self.race.lane_input(row, 1.04, 1.04))
        self.assertFalse(self.race.lane_input(self.lane(.99), 1.04, 1.04))
        self.assertEqual(self.race.lanes['front']['stamp'], 1.)

    def test_both_camera_feedback_signs_and_launch_lock(self):
        self.start()
        for state, camera, offset, expected in [('LAUNCH', 'front', .2, -1), ('UPHILL', 'front', -.2, 1), ('RETURN', 'rear', .2, -1), ('RETURN', 'rear', -.2, 1)]:
            self.setUp(); self.start()
            self.race.state = state
            if state == 'RETURN': self.race.s = 3.; self.race.planes['rear'] = 0.
            row = self.lane(1.04, camera); row['lateral_offset_m'] = offset
            self.race.lane_input(row, 1.04, 1.04)
            cmd = self.race.tick(1.04, 1.04)
            self.assertEqual(math.copysign(1, cmd.wz), expected)
            self.assertEqual(math.copysign(1, cmd.vx), -1 if camera == 'rear' else 1)
            virtual = abs(math.atan(self.race.wheelbase*cmd.wz/cmd.vx))
            self.assertLessEqual(virtual, self.race.lock*(.2 if state == 'LAUNCH' else 1)+1e-10)

    def test_tape_survives_camera_blind_region_and_j7_triggers(self):
        self.start()
        self.race.s = 5.2
        row = self.lane(1.04); row['tape_distance_m'] = 6.-.025-5.2-.17-.05
        self.feed(1.04, 1.67, lane=row)
        self.assertIn('front', self.race.planes)
        # None is actual near-camera invisibility, not a lost lane.
        self.race.s = 5.75
        self.feed(1.08, 1.67)
        self.assertEqual(self.race.tick(1.08, 1.08).state, 'TURN')
        self.assertEqual(self.race.tick(1.08, 1.08).vx, 0.)

    def test_tile_joint_rejected_and_tape_required_before_turn(self):
        self.start()
        row = self.lane(1.04); row['tape_distance_m'] = .95
        self.feed(1.04, 1.67, lane=row)
        self.assertEqual(self.race.rejected_tapes, 1)
        self.assertNotIn('front', self.race.planes)
        self.assertEqual(self.race.tick(1.04, 1.04).state, 'LAUNCH')
        self.race.s = 5.
        self.assertEqual(self.race.tick(1.04, 1.04).reason, 'expected tape not observed')

    def test_turn_requires_plane_crossing_and_stopped_feedback_before_reverse(self):
        self.start()
        self.race.state = 'TURN'; self.race.planes['front'] = 6.
        self.race.s = 5.5
        for t in (1.04, 1.08, 1.12, 1.16, 1.20):
            self.feed(t); cmd = self.race.tick(t, t)
        self.assertEqual(cmd.vx, .15)
        self.race.s = 6.1
        self.feed(1.24, .15)
        self.assertEqual(self.race.tick(1.24, 1.24).vx, 0.)
        for i in range(1, 10):
            t = 1.24+i*.04
            self.feed(t, camera='rear')
            cmd = self.race.tick(t, t)
        self.assertEqual((cmd.state, cmd.mode), ('RETURN', 'rear'))
        self.assertLess(cmd.vx, 0.)

    def test_finish_crossing_recorded_then_coast_to_done(self):
        self.start()
        self.race.state = 'RETURN'; self.race.planes['rear'] = 0.; self.race.s = -.06
        self.feed(1.04, -.8, camera='rear')
        cmd = self.race.tick(1.04, 1.04)
        self.assertEqual((cmd.state, cmd.vx), ('FINISH', 0.))
        self.assertAlmostEqual(self.race.finish_s, .04)
        for i in range(1, 7):
            t = 1.04+i*.04; self.feed(t, camera='rear'); cmd = self.race.tick(t, t)
        self.assertEqual((cmd.state, cmd.vx), ('DONE', 0.))

    def test_feedback_gap_fault_requires_reset_and_shared_j6_wins(self):
        self.start(); self.feed(1.4)
        self.assertEqual(self.race.tick(1.4, 1.4).state, 'FAULT')
        self.assertFalse(self.race.start(1.4, 1.4)[0])
        self.assertEqual(self.race.p['steering_center_to_lock_s'], .21)
        self.race.reset(); self.assertEqual(self.race.state, 'IDLE')

    def test_tape_near_edge_bias_is_converted_to_far_edge_in_each_travel_direction(self):
        self.start()
        self.race.s = 3.
        for name, direction, near in [('front', 1, 5.975), ('rear', -1, .025)]:
            lens = 3.+self.cameras[name]['xyz'][0]
            row = self.lane(1.04, name)
            row['tape_distance_m'] = direction*(near-lens)-.05
            self.assertTrue(self.race.lane_input(row, 1.04, 1.04))
            self.assertAlmostEqual(self.race.planes[name], near+direction*.05)

    def test_stopped_short_of_target_creeps_on_both_legs_and_does_not_complete_early(self):
        for state, camera, plane, direction in [('TURN', 'front', 6.025, 1), ('FINISH', 'rear', -.025, -1)]:
            self.setUp(); self.start(); self.race.state = state
            self.race.planes[camera] = plane
            # Tire edge is already 15 cm beyond the far edge, but target is 20.
            edge_x = self.cameras[camera]['tire_edge_x_m']
            self.race.s = plane+direction*.15-edge_x
            for i in range(1, 8):
                t = 1.+i*.04; self.feed(t, camera=camera); cmd = self.race.tick(t, t)
            self.assertEqual(cmd.state, state)
            self.assertEqual(cmd.vx, direction*.15)
            # Once 21 cm beyond, zero must precede DONE / reverse selection.
            self.race.s = plane+direction*.21-edge_x
            for i in range(8, 15):
                t = 1.+i*.04; self.feed(t, camera=camera)
                if state == 'TURN': self.race.lane_input(self.lane(t, 'rear'), t, t)
                cmd = self.race.tick(t, t)
            self.assertEqual(cmd.state, 'RETURN' if state == 'TURN' else 'DONE')

    def test_crossing_parameters_are_explicit_and_reject_nonfinite_values(self):
        for key in ('target_overshoot_m', 'tape_width_m', 'tape_distance_bias_m'):
            for bad in (float('nan'), -.01, True, 1.):
                with self.assertRaises(ValueError): Race(self.geometry, self.cameras, 6., **{key:bad})

    def test_long_slow_course_has_an_explicit_bounded_timeout(self):
        # Even ideal constant speed needs >120 s for this requested scenario.
        self.assertGreater(2 * 28.84 / (1.67 * .25), 120.)
        for limit in (120., 240.):
            self.race = Race(self.geometry, self.cameras, 28.84,
                             speed_fraction=.25, race_timeout_s=limit)
            self.race.started = 1.
            self.race.state = 'UPHILL'
            self.feed(121.04)
            self.assertEqual(self.race.tick(121.04, 121.04).state,
                             'FAULT' if limit == 120. else 'UPHILL')
            self.assertEqual(self.race.tick(241.04, 241.04).state, 'FAULT')
        for bad in (0., -1., True, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                Race(self.geometry, self.cameras, 28.84, race_timeout_s=bad)


if __name__ == '__main__': unittest.main()
