"""circle_slip.summarize on made-up samples. Run: python test_circle_slip.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from circle_slip import summarize  # noqa: E402


class Summarize(unittest.TestCase):
    def test_no_slide(self):
        s = [(i * .04, 1.0, 1.0 / .45) for i in range(100)]
        r = summarize(s, .45)
        self.assertAlmostEqual(r['grip'], 1.0, places=3)
        self.assertAlmostEqual(r['real_radius_m'], .45, places=3)

    def test_slide_and_right_turn(self):
        s = [(i * .04, 1.2, -0.8 * 1.2 / .45) for i in range(100)]
        r = summarize(s, .45)
        self.assertAlmostEqual(r['grip'], .8, places=3)
        self.assertAlmostEqual(r['real_radius_m'], .45 / .8, places=3)

    def test_settle_excluded_and_short(self):
        s = [(0., 0., 0.)] * 5 + [(2. + i * .04, 1.0, 2.0) for i in range(20)]
        self.assertEqual(summarize(s, .5)['grip'], 1.0)
        self.assertIsNone(summarize(s[:8], .5))


if __name__ == '__main__':
    unittest.main()
