"""trader2d: the real Trader on the proposed Event 4 blocks, and the departure fix on a stress seed (~6 s each)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from trader2d import POSTS, TraderConfig, TraderRun, lane_gap, loop_blocks  # noqa: E402


def test_proposal_layout_full_heat_passes():
    s = TraderRun(TraderConfig(seed=0)).run()
    assert s['passed'] and s['clean'], s
    assert s['trades'] == 4 and s['contact_steps'] == 0 and s['restarts'] == 0
    assert s['min_block_gap_m'] > .3


def test_departure_turns_away_from_a_block_beside_the_post():
    """Stress seed 14: the old Trader's departure pull hit block_0 (DEPART_PULL); the turn now goes the other way."""
    run = TraderRun(TraderConfig(seed=14, blocks='loop'))
    s = run.run()
    assert s['passed'], s
    assert s['contact_steps'] == 0
    assert any(r == 'departure turned away from a block' for _, _, r in run.transitions)


def test_blind_trader_still_hits_it():
    """Same seed with the Trader not told about the blocks: the departure contact comes back (the sim can see it)."""
    s = TraderRun(TraderConfig(seed=14, blocks='loop', tell_trader_blocks=False)).run()
    assert s['contact_steps'] > 0
    assert any(k.startswith('block') and v[1] == 'DEPART_PULL' for k, v in s['contacts'].items())


def test_stress_layout_keeps_docking_lanes_clear():
    for seed in range(50):
        for b in loop_blocks(seed):
            assert all(lane_gap(b[:2], p) >= .75 for p in POSTS)


def test_block_layout_transforms_and_the_told_layout():
    import math
    from trader2d import event4_blocks
    base = event4_blocks('proposal')
    assert len(base) == 4 and event4_blocks('proposal@in0') == base   # default layouts unchanged
    inner = event4_blocks('proposal@in2')
    assert all(abs(math.hypot(b[0], b[1]) - (math.hypot(a[0], a[1]) - 2)) < 1e-9 for a, b in zip(base, inner))
    rot = event4_blocks('proposal@rot45')
    assert all(abs(math.hypot(b[0], b[1]) - math.hypot(a[0], a[1])) < 1e-9 for a, b in zip(base, rot))
    assert abs(rot[0][0] - rot[0][1]) < 1e-9 and abs(rot[0][2] - (base[0][2] + math.pi / 4)) < 1e-9
    try:
        event4_blocks('proposal@sideways')
    except ValueError:
        pass
    else:
        raise AssertionError('unknown transform accepted')
    run = TraderRun(TraderConfig(seed=0, blocks='proposal@in2', told_blocks='proposal'))
    assert run.blocks == inner and list(run.core.obstacles) == base      # physical != told
    assert TraderRun(TraderConfig(seed=0)).core.obstacles == base         # default: told what is there


def test_car_crab_dodge_uses_the_benched_v5_settings():
    """goal_follower's Friday crab dodge (pass_planner.FRIDAY_V5 through CrabDodge) = the gate arm fri_crab (O9)."""
    import realcar
    from robot_navigation.pass_planner import FRIDAY_V5
    m = realcar.MODES['fri_crab']
    assert m.pass_planner == FRIDAY_V5 and m.car_dodge
    assert m.crab_hold == (2., .6)        # = base_node crab_hold_kp / crab_hold_max defaults


def test_crab_gate_bench_is_paired():
    """O9 pairing: a heat where the dodge never ran is identical to off (tracker noise + crab drift on their own RNG
    streams, 2026-12-10; before that every pass arm shifted the LiDAR noise)."""
    import realcar
    from trader2d import TraderConfig
    out = {}
    for mode in ('fri', 'fri_crab'):
        r = realcar.RealCarRun(TraderConfig(seed=0, blocks='proposal', traffic=True), realcar.MODES[mode])
        out[mode] = (r.run(), r.nav.passing_steps)
    assert out['fri_crab'][1] == 0
    strip = lambda s: {k: v for k, v in s.items() if not k.startswith('pass_')}
    assert strip(out['fri'][0]) == strip(out['fri_crab'][0])
