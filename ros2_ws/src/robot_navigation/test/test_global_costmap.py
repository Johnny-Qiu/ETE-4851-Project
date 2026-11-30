"""Offline Nav2 1.5.2 checks for scan obstacles and periodic replanning."""
import json
from pathlib import Path
import tempfile
import unittest

import yaml
from robot_description.geometry import UnmeasuredGeometry
from robot_navigation.parameters import render
from robot_navigation.bt_defaults import (DEFAULT_REPLANNING_BT, NAVIGATION_NODES,
                                           default_replanning_tree)

ROOT=Path(__file__).resolve().parents[4]
TEMPLATE=ROOT/'ros2_ws/src/robot_navigation/config/nav2_initial.yaml'


class DynamicGlobalCostmap(unittest.TestCase):
    def setUp(self):
        self.text=TEMPLATE.read_text()
        self.data=yaml.safe_load(self.text)
        self.geometry=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        self.cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())

    def test_global_layers_and_scan_match_local(self):
        local=self.data['local_costmap']['local_costmap']['ros__parameters']
        global_=self.data['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(global_['plugins'],['static_layer','obstacle_layer','inflation_layer'])
        self.assertEqual(global_['obstacle_layer'],local['obstacle_layer'])
        layer=global_['obstacle_layer']
        self.assertEqual(layer['plugin'],'nav2_costmap_2d::ObstacleLayer')
        self.assertEqual(layer['observation_sources'],'scan')
        scan=layer['scan']
        self.assertEqual(scan['topic'],'/scan')
        self.assertEqual(scan['sensor_frame'],'laser')
        self.assertEqual(scan['data_type'],'LaserScan')
        self.assertIs(scan['marking'],True)
        self.assertIs(scan['clearing'],True)

    def test_fresh_scan_can_clear_beyond_marking_range(self):
        scan=self.data['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['scan']
        self.assertIs(scan['inf_is_valid'],True)
        self.assertEqual(scan['observation_persistence'],0.)
        self.assertGreater(scan['raytrace_max_range'],scan['obstacle_max_range'])
        self.assertLessEqual(scan['raytrace_max_range'],12.)
        self.assertLessEqual(scan['raytrace_min_range'],scan['obstacle_min_range'])
        mount=json.loads((ROOT/'johnny/config/lidar_mount.json').read_text())
        self.assertLessEqual(scan['min_obstacle_height'],mount['z_m'])
        self.assertGreater(scan['max_obstacle_height'],mount['z_m'])

    def test_rendered_yaml_parses_and_preserves_dynamic_layer(self):
        # Synthetic test angle only; the physical JSON is never changed.
        geometry=dict(self.geometry,steering_lock_angle_deg=30.)
        generated=render(self.text,geometry,self.cad)
        parsed=yaml.safe_load(yaml.safe_dump(generated))
        global_=parsed['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(global_['plugins'],['static_layer','obstacle_layer','inflation_layer'])
        self.assertEqual(global_['obstacle_layer'],
            parsed['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer'])
        self.assertEqual(global_['obstacle_layer']['scan']['topic'],'/scan')
        self.assertEqual(parsed['bt_navigator']['ros__parameters']['odom_topic'],'/odometry/filtered')

    def test_unknown_lock_still_blocks_rendering(self):
        with self.assertRaises(UnmeasuredGeometry):
            render(self.text,dict(self.geometry,steering_lock_angle_deg=None),self.cad)

    def test_default_bt_is_wired_and_requires_1hz_planning(self):
        self.assertIn(('bt_navigator','nav2_bt_navigator'),NAVIGATION_NODES)
        self.assertIn(('behavior_server','nav2_behaviors'),NAVIGATION_NODES)
        self.assertEqual(DEFAULT_REPLANNING_BT,'navigate_to_pose_w_replanning_and_recovery.xml')
        folder=ROOT/'ros2_ws/log'
        folder.mkdir(parents=True,exist_ok=True)
        # Only a validator fixture; no downloaded/installed tree or ROS needed.
        with tempfile.TemporaryDirectory(dir=folder) as temp:
            share=Path(temp)
            (share/'behavior_trees').mkdir()
            path=share/'behavior_trees'/DEFAULT_REPLANNING_BT
            path.write_text('<root><RateController hz="1.0"><ComputePathToPose/></RateController></root>')
            self.assertEqual(default_replanning_tree(share),str(path.resolve()))
            path.write_text('<root><RateController hz="0.5"><ComputePathToPose/></RateController></root>')
            with self.assertRaises(ValueError):default_replanning_tree(share)


if __name__=='__main__':unittest.main()