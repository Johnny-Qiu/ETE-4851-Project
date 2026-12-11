"""python -m pytest -q simulation/match2d"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from match2d import (GoalFollower, CarConfig, Car, DiffFollower, Match, MatchConfig, RearCamConfig, RearCamera,  # noqa: E402
                     ScanTracker, Sensor, Tracker, diff_car, dubins_paths, opponent_config, point_in_box, sample_path, seg_hits_box, wrap)
from robot_navigation.search_map import SearchMap  # noqa: E402


def test_dubins_endpoints_reach_goal():
    R = 0.55
    for goal in ((3, 1, 2.0), (-2, -2, -1.0), (0.5, 0, math.pi)):
        for length, segs in dubins_paths((0, 0, 0), goal, R):
            end = sample_path((0, 0, 0), segs, R)[-1]
            assert math.hypot(end[0] - goal[0], end[1] - goal[1]) < 0.02
            assert abs(wrap(end[2] - goal[2])) < 0.02


def test_follower_parks_within_evader_tolerance():
    car = Car('c', CarConfig())
    nav = GoalFollower(car.cfg)
    goal = (-3.0, 2.5, -0.7)
    nav.set_goal(goal)
    for _ in range(1200):
        v, k = nav.command(car.pose, car.v, None, [])
        car.step(v, k, 0.05)
    assert math.hypot(car.pose[0] - goal[0], car.pose[1] - goal[1]) < 0.15  # Evader DEPLOY -> HIDE gate
    assert abs(wrap(car.pose[2] - goal[2])) < 0.15
    assert abs(car.v) < 0.03


def test_occlusion():
    assert seg_hits_box((-1, 0), (1, 0), (0, 0, 0, 0.4, 0.2))
    assert not seg_hits_box((-1, 1), (1, 1), (0, 0, 0, 0.4, 0.2))


def test_match_is_deterministic_and_finishes():
    # sensing='points': with scan sensing our Evader can misplace its hide on a one-face block track (see
    # SHARED_NOTES 2026-12-05); this test is about the match loop.
    a, b = Match(MatchConfig(seed=4, sensing='points')), Match(MatchConfig(seed=4, sensing='points'))
    assert a.run() == b.run() and a.t == b.t
    assert a.result in ('hunter_wins_hit', 'evader_wins_extracted', 'hunter_wins_timeout',
                        'evader_wins_three_misses', 'hunter_out_of_bounds', 'evader_out_of_bounds')


def test_evader_deploys_in_time():
    for seed in range(5):
        m = Match(MatchConfig(seed=seed, sensing='points'))
        m.run()
        assert any('DEPLOY -> HIDE' in e for _, e in m.events), seed


def test_diff_drive_spins_in_place_and_reaches_goals_around_a_block():
    cfg = CarConfig(drive='diff', length=.3, width=.3, max_speed=1.0, min_turn_radius=.15)
    car = Car('h', cfg)
    for _ in range(4):
        car.step(0., 0., .05, target_w=2.5)
    assert car.v == 0 and car.pose[2] > .1          # turned without moving (yaw accel limited)
    block = [(1.5, 0., 0., .41, .2)]
    for goal in ((-2., 0., None), (3., 0., None)):  # behind it; past a block in the way
        car, nav = Car('h', cfg), DiffFollower(cfg)
        nav.set_goal(goal)
        for _ in range(300):
            v, w = nav.command(car.pose, car.v, None, block)
            car.step(v, 0., .05, target_w=w)
            assert not any(point_in_box(c, b) for c in car.footprint() for b in block)
        assert math.dist(car.pose[:2], goal[:2]) < .2


def test_sensor_field_of_view_and_confirmation():
    cfg = MatchConfig()
    front = Tracker(None, cfg, (Sensor(10., 180.),))
    assert front.visible((0, 0), (3, 0), [], heading=0.)
    assert not front.visible((0, 0), (-3, 0), [], heading=0.)   # behind a front-180 LiDAR
    assert not front.visible((0, 0), (11, 0), [], heading=0.)
    slow = Tracker(None, cfg, (Sensor(6., 360., .5),))
    assert slow.confirm_s == .5


def test_opponent_profiles_build_and_finish():
    for opp in ('twin', 'typical', 'strong'):
        m = Match(opponent_config(opp, seed=3))
        assert m.run()
    m = Match(opponent_config('strong', seed=3))
    assert m.hunter.cfg.drive == 'diff' and m.hunter.cfg.max_speed > m.evader.cfg.max_speed


class _Car:
    def __init__(self, pose, cfg=None, active=True):
        self.pose, self.cfg, self.active = pose, cfg or CarConfig(), active


def _scan_sees(me, other, blocks, scans=5):
    cfg = MatchConfig()
    import random
    t = ScanTracker(random.Random(0), cfg, me.cfg, [])
    tracks = []
    for i in range(scans):
        tracks = t.observe(i * 0.1, me, other, [], blocks, include_blocks=True)
    return [tr for tr in tracks if not tr.grey_block]


def test_scan_sees_an_open_car_but_not_one_behind_a_block():
    me = _Car((0., 0., 0.))
    assert _scan_sees(me, _Car((5., 0., math.pi / 2)), [])                       # open, 5 m ahead
    assert not _scan_sees(me, _Car((5.4, 0., math.pi / 2)), [(5., 0., math.pi / 2, 0.41, 0.2)])  # behind a block
    assert not _scan_sees(me, _Car((-5., 0., 0.)), [])                           # behind us: front-only LiDAR
    assert _scan_sees(_Car((0., 0., 0.), diff_car()), _Car((-5., 0., 0.)), [])   # 360 deg opponent LiDAR


def test_scan_needs_three_returns_not_a_corner_glimpse():
    # A car whose one corner pokes 3 cm past a block edge: the old model counted that as seen.
    me = _Car((0., 0., 0.))
    block = (6., 0., math.pi / 2, 0.41, 0.2)
    car = _Car((6.45, 0.03, 0.))   # 0.4 x 0.3 car centred 0.45 m behind the block, its edge 0.03 past the block's
    assert not _scan_sees(me, car, [block])


def test_diff_drive_turns_in_place_and_turning_costs_speed():
    car = Car('d', diff_car(), pose=(0., 0., 0.))
    nav = DiffFollower(car.cfg)
    nav.set_goal((-3., 0., math.pi))
    for _ in range(30):                     # 1.5 s: turn round on the spot first
        v, w = nav.command(car.pose, car.v, None, [])
        car.step(v, 0., 0.05, target_w=w)
    assert math.hypot(car.pose[0], car.pose[1]) < 0.3 and abs(wrap(car.pose[2] - math.pi)) < 0.6
    fast = Car('f', diff_car())
    for _ in range(40):
        fast.step(1.2, 0., 0.05, target_w=3.)
    assert fast.v <= 1.2 - 3. * fast.cfg.track / 2 + 1e-6   # outer wheel at its limit
    assert abs(fast.v * fast.w) <= fast.cfg.lat_accel + 1e-6


def test_search_map_keeps_the_shadow_behind_a_cover_unknown():
    post = (6., 6., -3 * math.pi / 4, 0.81, 0.41)
    m = SearchMap([post])
    m.update((0., 0.), 0., 9., fov=2 * math.pi)
    behind = min(m.unseen, key=lambda k: math.hypot(m.cells[k][0] - 6.6, m.cells[k][1] - 6.6))
    assert math.hypot(m.cells[behind][0] - 6.6, m.cells[behind][1] - 6.6) < 0.4   # still unknown
    assert all(k not in m.unseen for k, p in enumerate(m.cells) if math.hypot(*p) < 8 and abs(p[0] - p[1]) > 2)
    view = m.next_view((0., 0., 0.), 9., 1.2)
    assert view is not None


def test_league_opponents_deploy_legally_and_play_a_match():
    import opponents
    for name in opponents.LEAGUE:
        m = Match(MatchConfig(seed=3, evader_model=name, sensing='points', hunter_sees_blocks=True))
        result = m.run()
        assert m.evader_sm.arrive is not None and m.evader_sm.arrive < 55, name
        assert 'rule' not in result and 'out_of_bounds' not in result, (name, result)
        assert m.evader_sm.state == 'FLEE' or result.startswith('hunter_wins_hit'), (name, result)


def test_unopposed_league_opponents_extract():
    import opponents
    from robot_navigation.event_common import Decision

    class Idle:
        def tick(self, o):
            return Decision('IDLE', velocity=(0., 0.))

    for name in opponents.LEAGUE:   # an idle Hunter parked at the edge: every opponent reaches the opposite zone
        m = Match(MatchConfig(seed=4, evader_model=name, sensing='points'), hunter_factory=lambda car: Idle())
        m.hunter.pose = (14.8, 0., math.pi / 2)
        assert m.run() == 'evader_wins_extracted', name


def test_announced_pinwheel_layout_is_the_coin_flip_of_event_blocks_json():
    seen = set()
    for seed in range(8):
        m = Match(MatchConfig(seed=seed, block_layout='pinwheel', n_blocks=1))
        seen.add(m.layout)
        assert len(m.blocks) == 4 and not m.cfg.evader_scans   # the field is announced: the Evader is given it
        for x, y, *_ in m.blocks:
            assert abs(math.hypot(x, y) - math.hypot(6.096, .6096)) < 1e-6
            assert x * y != 0 and min(abs(x), abs(y)) > .5        # 2 ft off the centerline: inside one zone
    assert seen == {'ccw', 'cw'}


def test_overblock_strip_matches_hand_geometry():
    """Robot parked right behind a block 6 m out: 10 in shows ~5 px over it, 8 in under 2 px (camera_geometry.json)."""
    from overblock import IN, OverBlockCamera
    block = (6.0, 0.0, math.pi / 2, 0.41, 0.20)          # long side across the line of sight
    target = (6.1 + 0.2 + 0.05, 0.0)                     # 0.4 m car, 5 cm behind the block's far face
    px10 = OverBlockCamera(10 * IN).strip((0., 0.), target, 0.4, [block], [])
    px8 = OverBlockCamera(8 * IN).strip((0., 0.), target, 0.4, [block], [])
    assert 4.0 < px10 < 6.0 and px8 < 2.0
    assert OverBlockCamera(10 * IN).strip((0., 0.), target, 0.4, [], []) is None          # no block: LiDAR's job
    post = (3.0, 0.0, 0.0, 0.4, 0.8)
    assert OverBlockCamera(10 * IN).strip((0., 0.), target, 0.4, [block], [post]) is None  # posts hide it


def test_tall_hunter_sees_over_a_block_short_does_not():
    import random
    cfg = MatchConfig(seed=1, n_blocks=0)
    block = (3., 0., math.pi / 2, .41, .20)
    target = ((3.6, 0., 0., .4, .3), 'car')
    for tall, want in ((False, False), (True, True)):
        st = ScanTracker(random.Random(0), cfg, diff_car(), [], range_m=10., fov_deg=360., see_over=tall)
        pts = st.scan((0., 0., 0.), [(block, 'block'), target])
        assert any(p[3] == 'car' for p in pts) == want


def test_match_runs_with_fused_cameras_and_tall_hunter():
    m = Match(opponent_config('typical', seed=3, block_layout='pinwheel', hunter_tall=True, evader_cameras=True,
                              evader_kwargs=dict(cover_hides=False, open_hide_r=(11., 12., 13.), max_escape=15.)))
    m.run()
    assert m.result is not None
    assert math.hypot(*m.evader_sm.hide) > 10.9
def _rear_cam_track(hunter_xy, occluders=(), steps=20, **kw):
    """Our car at the origin facing +x; a still opponent at hunter_xy; last camera output after `steps` ticks."""
    import random
    cam = RearCamera(random.Random(1), RearCamConfig(**kw))
    me = Car('evader', CarConfig())
    other = Car('hunter', CarConfig(length=.3, width=.3), pose=(*hunter_xy, 0.))
    out = []
    for k in range(steps):
        out = cam.observe(k * .05, me, other, list(occluders))
    return out


def test_rear_camera_sees_behind_only_and_ranges_from_the_ground_row():
    exact = dict(row_sigma_px=0., pitch_sigma_deg=0., bearing_sigma_deg=0., clearance_m=0., p_detect=1.)
    tr = _rear_cam_track((-2.26, 0.), **exact)          # centre 2.26 m back: near face 2.0 m from the lens
    assert len(tr) == 1 and tr[0].id == 'rearcam'
    assert abs(tr[0].x + 2.26) < .02 and abs(tr[0].y) < .02 and math.hypot(tr[0].vx, tr[0].vy) < .05
    assert _rear_cam_track((2.5, 0.), **exact) == []    # ahead: the LiDAR's job
    assert _rear_cam_track((-1.0, 2.5), **exact) == []  # 112 deg off the rear axis: outside the 72 deg view
    assert _rear_cam_track((-7.0, 0.), **exact) == []   # beyond the trusted 5 m
    block = (-1.2, 0., math.pi / 2, .4064, .2032)       # cinder block across the line of sight
    assert _rear_cam_track((-2.26, 0.), occluders=[block], **exact) == []
    # body clearance reads long by h / (h - c); confirm + latency delay the first report
    tr = _rear_cam_track((-2.26, 0.), **dict(exact, clearance_m=.02))
    assert -2.26 - .3 < tr[0].x < -2.26 - .15
    assert _rear_cam_track((-2.26, 0.), steps=3, **exact) == []


def test_rear_camera_off_by_default_and_on_only_for_our_evader():
    assert Match(MatchConfig(seed=1)).rear_cam is None
    assert Match(MatchConfig(seed=1, rear_cam=RearCamConfig())).rear_cam is not None
    assert Match(MatchConfig(seed=1, rear_cam=RearCamConfig(), evader_model='diff')).rear_cam is None


def test_evader_profiles_match_the_v10_bench():
    """event_node evader_profile must run exactly the kwargs evader_bench.py --v10 measured (EVADER_TUNING_LOG v10)."""
    from robot_navigation.evader import EVADER_PROFILES
    from rules_experiments import PER
    from scorecard import evader_kwargs_for
    import evader_bench as eb
    for name, opp, tall in (('typical', 'typical', False), ('typical', 'typical', True),
                            ('strong_short', 'strong', False), ('strong_tall', 'strong', True)):
        bench = evader_kwargs_for(opp, dict(eb.cell_kw({}, {}, {}, {}, opp, tall, v10=True), hide_pick='random'), PER)
        assert EVADER_PROFILES[name] == bench, (name, tall)


def test_friday_twin_replays_the_coppeliasim_scenario():
    """opponents.FridayEvader hides / escapes where event3_scenarios.friday_scenario puts the scripted Evader."""
    import importlib.util
    import opponents
    path = Path(__file__).resolve().parents[1] / 'coppeliasim/runtime/event3_scenarios.py'
    spec = importlib.util.spec_from_file_location('event3_scenarios', path)
    scen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(scen)
    for seed in range(1, 13):
        opp = scen.friday_scenario('hunter', seed, .17)['opponent']
        hide, escape = opponents.friday_hide_escape(seed)
        assert math.dist(hide, opp['hide']) < 1e-9 and math.dist(escape, opp['escape']) < 1e-9


def test_friday_twin_parks_then_flees_on_its_timer():
    m = Match(MatchConfig(seed=1, lidar_range=12., block_layout='pinwheel', hunter_sees_blocks=True,
                          evader_model='friday17', hunter_spawn_yaw=None))
    m.run()
    e = m.evader_sm
    assert e.arrive is not None and e.arrive < 30 and e.flee_reason is not None
    assert not m.result.startswith('hunter_wins_rule')


def _hybrid_sees(evader_xy, block_xy, profile='strong_hybrid', seconds=1.5):
    """Hunter at the origin facing +x; an Evader at evader_xy behind a cinder block at block_xy (both on +x)."""
    import random as _random
    from match2d import MultiScanTracker, OPPONENTS
    cfg = opponent_config(profile, seed=0)
    hunter = Car('hunter', cfg.hunter, pose=(0., 0., 0.))
    evader = Car('evader', CarConfig(), pose=(*evader_xy, math.pi / 2))
    block = (*block_xy, math.pi / 2, .4064, .2032)
    sens = OPPONENTS[profile]['hunter_sensors']
    rng = _random.Random(1)
    if any(s.see_over is not None for s in sens):
        tr = MultiScanTracker(ScanTracker(rng, cfg, cfg.hunter, [], range_m=s.range, fov_deg=s.fov_deg,
                                          see_over=bool(s.see_over)) for s in sens)
    else:
        tr = ScanTracker(rng, cfg, cfg.hunter, [], range_m=12., fov_deg=180.)
    seen, t = False, 0.
    while t < seconds:
        tracks = tr.observe(t, hunter, evader, [], [block], False)
        seen = seen or any(not (x.known_post or x.grey_block) for x in tracks)
        t += .1
    return seen


def test_strong_hybrid_camera_sees_over_a_block_lidar_does_not():
    from match2d import Match, MultiScanTracker, ScanTracker as ST
    assert _hybrid_sees((5.5, 0.), (5., 0.))                         # behind a block, 5.5 m: the high camera sees it
    assert not _hybrid_sees((10., 0.), (9.5, 0.))                    # behind a block, 10 m: beyond the 8 m camera
    assert _hybrid_sees((10., 0.), (9.5, 3.))                        # open, 10 m: the LiDAR sees it
    assert not _hybrid_sees((5.5, 0.), (5., 0.), profile='strong')   # old strong (short): blocked for every sensor
    assert isinstance(Match(opponent_config('strong_hybrid', seed=3)).trackers['hunter'], MultiScanTracker)
    assert isinstance(Match(opponent_config('strong', seed=3)).trackers['hunter'], ST)   # existing profiles unchanged


def test_camsim_lens_height_over_cover():
    """lens_h / target_h geometry. Block 6 m out, robot right behind it: a 30 cm robot shows over it, a 17 cm one does
    not at either lens height. Block 1.1 m from the lens, robot 6 m out: the 0.2355 m lens looks down over the block far
    enough to see a 17 cm robot, the old 0.205 m lens does not. No block: always seen."""
    import random
    from camsim import CameraSim

    def fp(t):
        return [(t[0] + dx, t[1] + dy) for dx in (-.15, .15) for dy in (-.15, .15)]

    def seen(lens_h, th, block, tgt):
        cs = CameraSim(random.Random(0), lens_h=lens_h, target_h=th)
        return cs._over_cover((0.17, 0.), tgt, fp(tgt), [block] if block else [], seg_hits_box)
    far_block, far_tgt = (6.0, 0.0, math.pi / 2, 0.41, 0.20), (6.35, 0.0)
    for lens_h in (0.205, 0.2355):
        assert seen(lens_h, 0.30, far_block, far_tgt)
        assert not seen(lens_h, 0.17, far_block, far_tgt)
        assert seen(lens_h, 0.17, None, far_tgt)
    near_block, tgt = (1.3, 0.0, math.pi / 2, 0.41, 0.20), (6.0, 0.0)
    assert seen(0.2355, 0.17, near_block, tgt)
    assert not seen(0.205, 0.17, near_block, tgt)
