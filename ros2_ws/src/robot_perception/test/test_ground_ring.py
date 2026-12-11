import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_perception.tracking import GroundRing  # noqa: E402


def scan(cone_deg=1.3, nose_deg=0.9, left_deg=-0.5, h=0.163, objects=()):
    """Bearings every 1 deg over -135..135: ground range of the cone + tilt (none where it points up), objects nearer."""
    bs, rs = [], []
    for k in range(-135, 136):
        b = math.radians(k)
        d = math.radians(cone_deg + nose_deg * math.cos(b) + left_deg * math.sin(b))
        r = h / math.tan(d) if d > 0 and h / math.tan(d) < 16 else None
        for ob, orange in objects:
            if abs(k - ob) <= 2 and (r is None or orange < r):
                r = orange
        if r is not None:
            bs.append(b)
            rs.append(r)
    return bs, rs


def test_drops_the_ground_ring_keeps_nearer_objects():
    g = GroundRing()
    bs, rs = scan(objects=((0, 2.5), (100, 7.0)))
    for _ in range(5):
        keep = g.keep(bs, rs)
    kept = [(round(math.degrees(b)), round(r, 1)) for b, r, k in zip(bs, rs, keep) if k and r <= 12]  # tracker max 12 m
    assert all(abs(b) <= 2 or abs(b - 100) <= 2 for b, _ in kept), kept
    assert any(abs(b) <= 2 and r == 2.5 for b, r in kept)
    c, p, q = g.tilt_deg()
    assert abs(c - 1.3) < .3 and abs(p - .9) < .3 and abs(q + .5) < .3


def test_no_ring_no_cut():
    g = GroundRing()
    bs = [math.radians(k) for k in range(-135, 136, 10)]
    rs = [9.0 + (k % 3) for k in range(len(bs))]
    assert all(GroundRing().keep(bs[:3], rs[:3]))
    assert g.keep([], []) == []
