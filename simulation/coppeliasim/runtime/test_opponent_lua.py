"""Friday opponent policies under Lua 5.4 (lupa) with a mocked `sim`.

Skipped without lupa (`uv pip install lupa`); no CoppeliaSim or ROS needed.
"""
import math

import pytest

from event3_scenarios import ROOT, friday_scenario

lupa = pytest.importorskip('lupa.lua54')
DT = .05


def table(lua, value):
    if isinstance(value, dict):
        result = lua.table()
        for key, item in value.items():
            result[key] = table(lua, item)
        return result
    if isinstance(value, (list, tuple)):
        return lua.table(*[table(lua, item) for item in value])
    return value


def run(cfg, own, end_s):
    """Step the script from simulation time 0 (referee start) to end_s; own(t) is our robot's (x, y)."""
    lua = lupa.LuaRuntime()
    clock, blocks, states = [0.], {}, []

    def write(handle, tag, value):
        blocks[handle, tag] = value
        if (handle, tag) == (2, 'SIM_OPPONENT_STATE'):
            states.append(dict(value.items()))

    sim = table(lua, dict(
        getObject={'..': 1, '/AGV': 2, '/AGV/base_link': 3}.get, readCustomDataBlock=lambda h, tag: blocks.get((h, tag)),
        writeCustomDataBlock=write, packTable=lambda t: t, unpackTable=lambda t: t, getSimulationTimeStep=lambda: DT,
        getSimulationTime=lambda: clock[0], getObjectPosition=lambda h, rel: table(lua, [*own(clock[0]), .1]),
        setObjectPosition=lambda *a: None, setObjectOrientation=lambda *a: None))
    lua.globals().package.loaded['sim'] = sim
    blocks[1, 'SIM_SCENARIO'] = table(lua, cfg)
    blocks[2, 'SIM_REFEREE'] = table(lua, dict(active=True, start_s=0.))
    lua.execute((ROOT / 'simulation/coppeliasim/lua/opponent.lua').read_text())
    lua.globals().sysCall_init()
    for i in range(round(end_s / DT) + 1):
        clock[0] = i * DT
        lua.globals().sysCall_actuation()
    return states


def hunter(kind):
    cfg = friday_scenario('evader', 1, .30 if kind == 'strong_hybrid' else .17, kind)['opponent']
    yaw = cfg['parked_yaw']
    return cfg, (3 * math.cos(yaw), 3 * math.sin(yaw))


def test_strong_hunter_only_sees_its_front_half():
    for kind, sees_behind in (('typical', True), ('strong_legacy', False), ('strong_hybrid', False)):
        cfg, ahead = hunter(kind)
        assert run(cfg, lambda t: ahead, 61.)[-1]['sees_our_robot']   # parked at the centre, scanning
        assert run(cfg, lambda t: (-ahead[0], -ahead[1]), 61.)[-1]['sees_our_robot'] == sees_behind


def test_strong_hunter_chases_the_last_seen_position_then_patrols():
    for kind in ('typical', 'strong_legacy', 'strong_hybrid'):
        cfg, ahead = hunter(kind)
        gone = (-4 * ahead[0], -4 * ahead[1])   # 12 m behind the centre: out of either sensor's range
        states = run(cfg, lambda t: ahead if t < 64. else gone, 70.)
        assert max(math.hypot(s['vx'], s['vy']) for s in states) == pytest.approx(cfg['speed_mps'])
        after = [s for s in states if s['time'] >= 64.]
        if kind == 'typical':
            assert after[0]['state'] == 'PATROL'
            continue
        assert after[0]['state'] == 'SEARCH_LAST_SEEN'
        patrol = next(i for i, s in enumerate(after) if s['state'] == 'PATROL')
        assert {s['state'] for s in after[:patrol]} == {'SEARCH_LAST_SEEN'}
        assert math.dist((after[patrol]['x'], after[patrol]['y']), ahead) < .6
        assert after[patrol]['time'] < 64. + cfg['memory_s']


def test_hybrid_hunter_reports_each_sensor_independently():
    cfg, _ = hunter('strong_hybrid')
    block = [2., 0., 0., .4, .2, .2032]
    cfg.update(parked_yaw=0., sensor_obstacles=[block], obstacles=[block])
    hidden = run(cfg, lambda t: (5., 0.), 61.)[-1]
    assert hidden['sees_our_robot'] and hidden['camera_sees_our_robot']
    assert not hidden['lidar_sees_our_robot']
    assert hidden['camera_first_seen_s'] == 60.
    assert 'lidar_first_seen_s' not in hidden

    outside_camera_range = run(cfg, lambda t: (9., 0.), 61.)[-1]
    assert not outside_camera_range['sees_our_robot']

    outside_camera_fov = run(cfg, lambda t: (3., 4.), 61.)[-1]
    assert outside_camera_fov['sees_our_robot'] and outside_camera_fov['lidar_sees_our_robot']
    assert not outside_camera_fov['camera_sees_our_robot']
    assert outside_camera_fov['lidar_first_seen_s'] == 60.
    assert 'camera_first_seen_s' not in outside_camera_fov


def test_hybrid_evader_hides_then_flees_on_camera_discovery_or_timer():
    cfg = friday_scenario('hunter', 1, .30, 'strong_hybrid')['opponent']
    block = [4., 0., 0., .4, .2, .2032]
    cfg.update(points=[[0., 0.]], parked_yaw=0., hide=[2., 0.], escape=[-2., 0.],
               sensor_obstacles=[block], obstacles=[block])
    front = run(cfg, lambda t: (8. - max(t - 61., 0.), 0.), 62.)
    assert front[round(61. / DT)]['state'] == 'HIDE'
    discovery = next(row for row in front if row['state'] == 'FLEE')
    assert discovery['camera_first_seen_s'] == 60.
    assert discovery['first_discovery_s'] == pytest.approx(61.35)
    assert discovery['discovery_sensor'] == 'camera'
    assert 'lidar_first_seen_s' not in discovery

    rear = run(cfg, lambda t: (-.5, 0.), 63.)
    timer = next(row for row in rear if row['state'] == 'FLEE')
    assert timer['time'] == pytest.approx(timer['hide_s'] + 60., abs=DT)
    assert 'first_discovery_s' not in timer
