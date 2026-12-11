"""robot_perception.scan_filter: keep clumps, drop sporadic grass dots (2026-12-11)."""
import math

from robot_perception.scan_filter import ScanFilter, _segments

N = 720
INC = 2 * math.pi / N
INF = float('inf')


def scan(**runs):
    """runs: name -> (first beam, count, range[, step]) ; step = every step-th beam (sparse dots)."""
    r = [INF] * N
    for first, count, rng, *step in runs.values():
        st = step[0] if step else 1
        for k in range(count):
            r[(first + k * st) % N] = rng
    return r


def kept(out, first, count, step=1):
    return sum(1 for k in range(count) if math.isfinite(out[(first + k * step) % N]))


def test_wall_and_object_kept_isolated_dots_removed():
    f = ScanFilter(persist=False)
    r = scan(wall=(100, 40, 3.0), robot=(300, 6, 2.0), dot1=(500, 1, 5.0), dot2=(520, 1, 5.3), pair=(600, 2, 1.5))
    out, st = f.filter(r, INC, 0.05, 16.)
    assert kept(out, 100, 40) == 40 and kept(out, 300, 6) == 6
    assert not math.isfinite(out[500]) and not math.isfinite(out[520]) and kept(out, 600, 2) == 0
    assert st['raw'] == 50 and st['kept'] == 46


def test_dotted_line_removed():
    """Every third beam along a 'line' at 4.5 m (ground ring dots): not a clump."""
    f = ScanFilter(persist=False)
    out, _ = f.filter(scan(dots=(200, 30, 4.5, 3)), INC, 0.05, 16.)
    assert kept(out, 200, 30, 3) == 0


def test_far_small_object_kept_and_range_jumps_split():
    f = ScanFilter(persist=False)
    r = scan(far=(50, 2, 10.0))        # a robot 10 m out: 2 beams
    r[400:410] = [3.0, 3.6, 3.0, 3.6, 3.0, 3.6, 3.0, 3.6, 3.0, 3.6]   # jagged: every step jumps 0.6 m
    out, _ = f.filter(r, INC, 0.05, 16.)
    assert kept(out, 50, 2) == 2
    assert kept(out, 400, 10) == 0


def test_blinking_clump_dropped_steady_clump_kept():
    f = ScanFilter()
    steady = dict(robot=(300, 6, 2.0))
    f.filter(scan(**steady), INC, 0.05, 16.)
    out, st = f.filter(scan(**steady, blink=(450, 5, 5.0)), INC, 0.05, 16.)
    assert kept(out, 300, 6) == 6 and kept(out, 450, 5) == 0 and st['dropped_flicker'] == 1
    big = dict(wall=(100, 30, 3.0))      # >= keep_points: no persistence needed
    out, _ = ScanFilter().filter(scan(**big), INC, 0.05, 16.)
    assert kept(out, 100, 30) == 30


def test_turn_compensation_keeps_object_when_car_turns():
    """The car turns 10 deg left between scans: the object moves +20 beams (upside-down LiDAR, beam_sign +1)."""
    turn = math.radians(10)
    plain, comp = ScanFilter(), ScanFilter()
    for f, yaws in ((plain, (None, None)), (comp, (0.0, turn))):
        f.filter(scan(robot=(300, 6, 2.0)), INC, 0.05, 16., yaws[0])
    out_plain, _ = plain.filter(scan(robot=(320, 6, 2.0)), INC, 0.05, 16., None)
    out_comp, _ = comp.filter(scan(robot=(320, 6, 2.0)), INC, 0.05, 16., turn)
    assert kept(out_plain, 320, 6) == 0 and kept(out_comp, 320, 6) == 6


def test_wrap_joins_segment_and_disabled_passes_through():
    r = scan(across=(N - 3, 6, 2.0))
    segs = _segments(r, 0.05, 16., 1, 0.12, 0.04)
    assert len(segs) == 1 and len(segs[0]) == 6
    raw = scan(dot=(10, 1, 4.0))
    out, st = ScanFilter(enabled=False).filter(raw, INC, 0.05, 16.)
    assert out == raw and st['removed'] == 0
