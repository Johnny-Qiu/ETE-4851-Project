"""Offline tracker tests with synthetic scans (no ROS). Run: python test/test_tracking.py"""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_perception.tracking import ClutterFilter, Tracker, cluster  # noqa: E402

INC = math.radians(0.5)  # RPLIDAR C1 is ~0.72 deg at 10 Hz; finer here is the harder case for splitting


def box_scan(objects, noise=0.0, rng=None, max_r=12.0, inc=INC):
    """Ray-cast axis-aligned boxes (cx, cy, half_x, half_y) from the origin, front half only (-90..90 deg)."""
    pts, rs = [], []
    a = -math.pi / 2
    while a <= math.pi / 2:
        best = math.inf
        dx, dy = math.cos(a), math.sin(a)
        for cx, cy, hx, hy in objects:
            tmin, tmax = -math.inf, math.inf
            for o, d, lo, hi in ((0, dx, cx - hx, cx + hx), (0, dy, cy - hy, cy + hy)):
                if abs(d) < 1e-12:
                    if not lo <= o <= hi:
                        tmin, tmax = math.inf, -math.inf
                    continue
                t1, t2 = (lo - o) / d, (hi - o) / d
                tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
            if tmax >= tmin > 0:
                best = min(best, tmin)
        if best < max_r:
            r = best + (rng.gauss(0, noise) if rng else 0.0)
            pts.append((r * dx, r * dy))
            rs.append(r)
        a += inc
    return pts, rs


class Clustering(unittest.TestCase):
    def test_two_objects_split_and_sized(self):
        pts, rs = box_scan([(2.0, 0.6, 0.2, 0.15), (2.0, -0.6, 0.1, 0.2)])
        blobs = cluster(pts, rs, INC)
        self.assertEqual(len(blobs), 2)
        for b in blobs:
            self.assertLess(b['length'], 0.5)

    def test_big_wall_dropped(self):
        pts, rs = box_scan([(3.0, 0.0, 0.05, 2.0)])
        self.assertEqual(cluster(pts, rs, INC), [])


class FarCars(unittest.TestCase):
    """2026-12-09 CoppeliaSim C8 ray audit: at 1 deg a car 10-12 m out is 1-2 rays, below min_points 3."""
    DEG = math.radians(1.0)
    FAR = dict(far_min_points=2, far_range=8.0)

    def test_two_ray_car_at_11_m_needs_far_min_points(self):
        pts, rs = box_scan([(11.0, 0.05, 0.125, 0.2)], inc=self.DEG)
        self.assertEqual(len(pts), 2)
        self.assertEqual(cluster(pts, rs, self.DEG), [])
        blobs = cluster(pts, rs, self.DEG, **self.FAR)
        self.assertEqual(len(blobs), 1)
        self.assertAlmostEqual(blobs[0]['x'], 10.875, delta=0.05)

    def test_near_two_point_blob_still_dropped(self):
        pts, rs = [(3.0, 0.0), (3.0, 0.03)], [3.0, 3.0]
        self.assertEqual(cluster(pts, rs, self.DEG, **self.FAR), [])

    def test_far_car_becomes_a_track_after_min_hits(self):
        def track(far):
            tr, outs = Tracker(), []
            for k in range(6):
                t = k / 10
                pts, rs = box_scan([(11.0 - 1.0 * t, 0.05, 0.125, 0.2)], inc=self.DEG)
                outs.append(tr.update(t, cluster(pts, rs, self.DEG, **(self.FAR if far else {}))))
            return outs
        self.assertTrue(all(o == [] for o in track(False)))
        outs = track(True)
        self.assertEqual(outs[1], [])          # min_hits 3: not on the first two scans
        self.assertEqual(len(outs[-1]), 1)


class FieldGate(unittest.TestCase):
    """Tracker field gate: a person past the field boundary never becomes a track (12 m / 2-point safety)."""
    DEG = math.radians(1.0)

    def run_gate(self, field_half_m):
        # Car at (4, 0) looking +x; field half-size 15.24 -> boundary 11.24 m ahead. Bystander 12 m ahead (outside),
        # opponent 9 m ahead (inside); both 0.4 x 0.25 m.
        tr, out = Tracker(field_half_m=field_half_m), []
        for k in range(6):
            pts, rs = box_scan([(12.0, 0.05, 0.125, 0.2), (9.0, -2.0, 0.125, 0.2)], inc=self.DEG)
            pts = [(x + 4.0, y) for x, y in pts]
            out = tr.update(k / 10, cluster(pts, rs, self.DEG, far_min_points=2, far_range=8.0))
        return sorted(round(o['x']) for o in out)

    def test_outside_cluster_ignored_only_with_gate(self):
        self.assertEqual(self.run_gate(0.0), [13, 16])
        self.assertEqual(self.run_gate(15.24), [13])

    def test_margin_keeps_boundary_car(self):
        tr = Tracker(field_half_m=15.24)
        self.assertTrue(tr.in_field(15.4, 0.0))
        self.assertFalse(tr.in_field(15.6, 0.0))
        self.assertTrue(Tracker().in_field(40.0, 40.0))


class Tracking(unittest.TestCase):
    def run_scene(self, motion, seconds=3.0, rate=10, noise=0.02, posts=()):
        rng = random.Random(1)
        tr = Tracker(posts=posts)
        out = []
        for k in range(int(seconds * rate)):
            t = k / rate
            objs = [m(t) for m in motion]
            pts, rs = box_scan(objs, noise, rng)
            out = tr.update(t, cluster(pts, rs, INC))
        return tr, out

    def test_moving_robot_velocity_and_flag(self):
        # opponent crossing left->right at 0.8 m/s, 3 m ahead; plus a static block
        tr, out = self.run_scene([lambda t: (3.0, 1.2 - 0.8 * t, 0.2, 0.15), lambda t: (2.0, 1.5, 0.1, 0.2)])
        moving = [o for o in out if o['moving_for'] > 1.0]
        self.assertEqual(len(moving), 1, out)
        m = moving[0]
        self.assertAlmostEqual(m['vy'], -0.8, delta=0.15)
        self.assertAlmostEqual(m['vx'], 0.0, delta=0.15)
        static = [o for o in out if o['moving_for'] == 0]
        self.assertEqual(len(static), 1)
        self.assertLess(math.hypot(static[0]['vx'], static[0]['vy']), 0.15)
        pred = tr.predicted_points()
        self.assertEqual(len(pred), 4)                       # now + 0.5/1.0/1.5 s
        self.assertLess(pred[-1][1], pred[0][1] - 1.0)       # 1.5 s ahead is ~1.2 m further right

    def test_output_fields_match_event_track(self):
        _, out = self.run_scene([lambda t: (2.0, 0.0, 0.2, 0.15)], seconds=1.0)
        self.assertEqual(set(out[0]), {'id', 'x', 'y', 'vx', 'vy', 'seen', 'yaw', 'length', 'width',
                                       'moving_for', 'known_post', 'grey_block'})
        nav = Path(__file__).resolve().parents[2] / 'robot_navigation'
        if (nav / 'robot_navigation' / 'events.py').exists():
            sys.path.insert(0, str(nav))
            from robot_navigation.events import Track
            Track(**out[0])  # the event code accepts the tracker's output as-is

    def test_known_post_flag(self):
        post = dict(id='p', center=[2.5, 0.0], width_m=0.81, depth_m=0.41)
        _, out = self.run_scene([lambda t: (2.5, 0.0, 0.2, 0.4)], seconds=1.0, posts=[post])
        self.assertTrue(out[0]['known_post'])

    def test_occlusion_keeps_identity(self):
        rng = random.Random(2)
        tr = Tracker()
        ids = set()
        for k in range(30):
            t = k / 10
            y = 1.0 - 0.5 * t
            objs = [] if 10 <= k < 15 else [(3.0, y, 0.2, 0.15)]   # hidden for 0.5 s
            pts, rs = box_scan(objs, 0.02, rng)
            for o in tr.update(t, cluster(pts, rs, INC)):
                ids.add(o['id'])
        self.assertEqual(len(ids), 1, ids)


class TestClutterFilter(unittest.TestCase):
    BAND = [(4.0, -1.6), (4.1, -0.8), (4.0, 0.0), (4.1, 0.8)]   # ground returns side by side

    @staticmethod
    def track(tid, x, y, t, post=False):
        return dict(id=tid, x=x, y=y, vx=0., vy=0., seen=t, known_post=post)

    def run_filter(self, robot, seconds=6.0, band=BAND, post=False):
        """robot(t) -> (x, y) or None. Returns [(t, visible ids)]."""
        f, out = ClutterFilter(), []
        for k in range(int(seconds * 10)):
            t = k / 10
            tr = [self.track(f'c{i}', x, y, t, post) for i, (x, y) in enumerate(band)]
            p = robot(t)
            if p:
                tr.append(self.track('r', *p, t))
            out.append((t, {q['id'] for q in f.filter(t, tr)}))
        return out

    def test_clutter_band_is_hidden(self):
        self.assertFalse(any(ids for _, ids in self.run_filter(lambda t: None)))

    def test_parked_robot_in_the_open_is_shown_at_once(self):
        self.assertTrue(all(ids == {'r'} for _, ids in self.run_filter(lambda t: (9.0, 3.0))))

    def test_robot_stays_visible_driving_through_clutter(self):
        out = self.run_filter(lambda t: (9.0 - t, 0.4), seconds=7.0)
        self.assertTrue(all('r' in ids for _, ids in out))

    def test_posts_pass_and_do_not_count(self):
        out = self.run_filter(lambda t: (4.5, 0.4), post=True)
        self.assertTrue(all(len(ids) == 5 for _, ids in out))


if __name__ == '__main__':
    unittest.main()
