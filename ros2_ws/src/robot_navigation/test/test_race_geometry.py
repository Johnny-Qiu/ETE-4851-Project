import math
from pathlib import Path
import unittest

from robot_description.camera_geometry import load_cameras,simulator_camera_matrix
from robot_description.frames import rotation
from robot_navigation.race_geometry import course_spec,course_point,course_position,lane_from_truth,tire_reach_lower_bound
from robot_description.geometry import steering_joint_limit
import json

ROOT=Path(__file__).resolve().parents[4]


def matrix(rpy,xyz):
    r=rotation(rpy)
    return [value for i in range(3) for value in [*r[i],xyz[i]]]


def compose(a,b):
    return [sum(a[4*i+k]*b[4*k+j] for k in range(3))+(a[4*i+3] if j==3 else 0.) for i in range(3) for j in range(4)]


class RaceGeometry(unittest.TestCase):
    def setUp(self):
        self.cameras=load_cameras(ROOT/'johnny/config/camera_geometry.json',ROOT/'simulation/coppeliasim/config/camera_mounts.json')

    def test_tire_plane_bound_is_below_actual_disk_support_for_all_steers(self):
        g=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
        cad=json.loads((ROOT/'ros2_ws/src/robot_description/meshes/cad_manifest.json').read_text())
        spindle=abs(cad['kinematics']['front_left']['wheel_offset'][1])
        pivot=g['track_width_m']/2-spindle
        lock=steering_joint_limit(g,pivot)
        for heading in (-.3,0.,.3):
            f,y=math.cos(heading),-math.sin(heading)
            bound=tire_reach_lower_bound(g,pivot,f,y,0.)
            for i in range(101):
                delta=-lock+2*lock*i/100
                for side in (-1,1):
                    centre_x=g['wheelbase_m']/2-side*spindle*math.sin(delta)
                    centre_y=side*(pivot+spindle*math.cos(delta))
                    disk= g['wheel_radius_m']*abs(f*math.cos(delta)+y*math.sin(delta))
                    actual=centre_x*f+centre_y*y+disk
                    self.assertLessEqual(bound,actual+1e-12)

    def observations(self,s=1.5,y=.2,yaw=0.,grade=0.):
        course=course_spec(3.,grade)
        road=matrix((0.,-math.radians(grade),0.),course_point(course,s,y))
        body=compose(road,matrix((0.,0.,yaw),(0.,0.,0.)))
        truth=dict(base_matrix=body,camera_matrices={name:compose(body,simulator_camera_matrix(cam)) for name,cam in self.cameras.items()})
        return {o['camera']:o for o in lane_from_truth(course,self.cameras,truth,12.)}

    def test_lane_signs_match_direction_of_travel_and_actual_lens_pose(self):
        observations=self.observations(yaw=.1)
        for name,sign in (('front',1),('rear',-1)):
            value=observations[name]
            expected=sign*(.2+self.cameras[name]['xyz'][0]*math.sin(.1))
            self.assertAlmostEqual(value['lateral_offset_m'],expected)
            self.assertAlmostEqual(value['heading_err_rad'],.1)
            self.assertEqual(value['confidence'],1.)
            self.assertEqual(value['source'],'ground_truth')

    def test_tape_distance_is_along_lane_and_disappears_below_real_camera_fov(self):
        for grade in (0.,5.):
            observations=self.observations(grade=grade)
            self.assertAlmostEqual(observations['front']['tape_distance_m'],3.-.025-1.5-.17)
            self.assertAlmostEqual(observations['rear']['tape_distance_m'],1.5-.11-.025)
        self.assertIsNone(self.observations(s=.32)['rear']['tape_distance_m'])

    def test_grade_frame_keeps_along_surface_distance_and_requires_explicit_values(self):
        course=course_spec(6.,5.)
        self.assertAlmostEqual(course_position(course,course_point(course,2.,.3,.2032)),2.)
        self.assertEqual(course['lane_width_m'],1.524)
        for length,grade in ((0.,5.),(6.,float('nan')),(6.,True),(6.,-1.)):
            with self.assertRaises(ValueError):course_spec(length,grade)
