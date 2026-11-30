"""Standard-library tests for both steering modes and optional JSON writes."""
import contextlib
import importlib.util
import io
import json
import math
from pathlib import Path
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[4]
spec=importlib.util.spec_from_file_location('measure_lock_angle', ROOT/'scripts/measure_lock_angle.py')
calculator=importlib.util.module_from_spec(spec)
spec.loader.exec_module(calculator)
GEOMETRY=json.loads((ROOT/'johnny/config/robot_geometry.json').read_text())
L,T=GEOMETRY['wheelbase_m'],GEOMETRY['track_width_m']

class LockMeasurement(unittest.TestCase):
    def test_angle_radius_roundtrip(self):
        for mode in calculator.MODES:
            for angle in (5.,15.,30.,60.,85.):
                with self.subTest(mode=mode,angle=angle):
                    radius=calculator.angle_to_radius(angle,L,mode)
                    self.assertAlmostEqual(calculator.radius_to_angle(radius,L,mode),angle)
    def test_radius_angle_roundtrip(self):
        for mode in calculator.MODES:
            for radius in (.01,.1,.5,2.,10.):
                with self.subTest(mode=mode,radius=radius):
                    angle=calculator.radius_to_angle(radius,L,mode)
                    self.assertAlmostEqual(calculator.angle_to_radius(angle,L,mode),radius)
    def test_independent_outer_wheel_geometry(self):
        # Independent analytic construction, not the calculator's forward helper.
        for mode,arm,reference in [('front-only',L,.6),('opposite-phase',L/2,.3)]:
            diameter=2*math.sqrt(arm**2+(reference+T/2)**2)
            result=calculator.measure(diameter,L,T,mode)
            self.assertAlmostEqual(result['mode_reference_radius_m'],reference)
            self.assertAlmostEqual(result['lock_angle_deg'],math.degrees(math.atan(arm/reference)))
            self.assertAlmostEqual(result['nav2_opposite_phase_min_turning_radius_m'],.3)
            centre=math.hypot(reference,L/2) if mode=='front-only' else reference
            self.assertAlmostEqual(result['vehicle_center_radius_m'],centre)
    def test_angle_outer_diameter_roundtrip(self):
        for mode in calculator.MODES:
            for angle in (10.,30.,70.):
                diameter=calculator.angle_to_outer_diameter(angle,L,T,mode)
                self.assertAlmostEqual(calculator.measure(diameter,L,T,mode)['lock_angle_deg'],angle)
    def test_invalid_inputs(self):
        for mode in calculator.MODES:
            for diameter in (0.,-1.,float('nan'),float('inf'),2*math.hypot(calculator.effective_length(L,mode),T/2)):
                with self.subTest(mode=mode,diameter=diameter),self.assertRaises(ValueError):
                    calculator.measure(diameter,L,T,mode)
        for bad in (0.,-1.,90.,float('nan'),True):
            with self.assertRaises(ValueError):calculator.angle_to_radius(bad,L,'front-only')
        with self.assertRaises(ValueError):calculator.measure(1.,L,T,'crab')
    def test_cli_read_only_and_write_single_field(self):
        folder=ROOT/'ros2_ws/log'
        folder.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as temp:
            path=Path(temp)/'robot_geometry.json'
            path.write_text(json.dumps(GEOMETRY))
            original=path.read_bytes()
            diameter=calculator.angle_to_outer_diameter(30.,L,T,'front-only')
            args=[str(diameter),'--mode','front-only','--geometry',str(path)]
            with contextlib.redirect_stdout(io.StringIO()):
                calculator.main(args)
                self.assertEqual(path.read_bytes(),original)
                calculator.main(args+['--write'])
            actual=json.loads(path.read_text())
            self.assertAlmostEqual(actual.pop('steering_lock_angle_deg'),30.)
            expected=dict(GEOMETRY);expected.pop('steering_lock_angle_deg')
            self.assertEqual(actual,expected)

if __name__=='__main__':unittest.main()