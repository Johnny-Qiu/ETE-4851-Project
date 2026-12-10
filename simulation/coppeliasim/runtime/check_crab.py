"""Native crab (same-phase 4WS) check of the sim base plant (base.lua with cmd.crab, 2026-12-09, Event 4 passing).
Drives v = 0.6 m/s with vy = +-0.15 (crab) and the same vy without crab (must be rejected), measures the heading
change and the lateral/forward travel ratio. Expected with crab: heading constant, vy/vx = 0.25 (<= tan 15.84 deg = 0.28).
Needs a stopped dedicated simulator (no match running)."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ROOT = Path(__file__).resolve().parents[3]
for package in ('robot_navigation', 'robot_description'):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src' / package))
from robot_navigation.calibration import profile
sys.path.insert(0, str(Path(__file__).resolve().parent))
from acceptance import windows_path


def yaw_of(q):
    return math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))


def main():
    p = argparse.ArgumentParser(); p.add_argument('--host', default='127.0.0.1'); p.add_argument('--port', type=int, default=23010)
    p.add_argument('--output', required=True); a = p.parse_args()
    s = RemoteAPIClient(host=a.host, port=a.port).require('sim'); scene = ROOT / 'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
    if s.getSimulationState() != s.simulation_stopped:
        raise RuntimeError('Dedicated simulator must be stopped')
    g = json.loads((ROOT / 'johnny/config/robot_geometry.json').read_text()); rows = []

    def stop():
        if s.getSimulationState() != s.simulation_stopped:
            s.stopSimulation(); s.setStepping(False)
        while s.getSimulationState() != s.simulation_stopped:
            time.sleep(.01)
    try:
        for crab, vy_cmd in ((True, .15), (True, -.15), (False, .15)):
            s.loadScene(windows_path(scene)); body = s.getObject('/AGV'); base = s.getObject('/AGV/base_link')
            cfg = s.unpackTable(s.readCustomDataBlock(body, 'LYRICAL_CONFIG')); cfg['plant'] = profile(g, 'grass', drift_deg_per_5m=0.)
            s.writeCustomDataBlock(body, 'LYRICAL_CONFIG', s.packTable(cfg)); s.writeCustomDataBlock(body, 'SENSOR_OPTIONS', s.packTable(dict(images=False, visualize=False)))
            for name, file in (('LyricalBase', 'base.lua'), ('LyricalSensors', 'sensors.lua')):
                s.setScriptStringParam(s.getObject('/AGV/' + name), s.scriptstringparam_text, (ROOT / 'simulation/coppeliasim/lua' / file).read_text())
            v = .6; s.setStepping(True); s.startSimulation(); dt = s.getSimulationTimeStep(); start = None
            for i in range(round(4. / dt)):
                if i % 2 == 0:
                    s.writeCustomDataBlock(body, 'TWIST_COMMAND', s.packTable(dict(time=s.getSimulationTime(), vx=v, vy=vy_cmd, wz=0., steer_mode='4ws', crab=crab)))
                s.step(); st = s.unpackTable(s.readCustomDataBlock(body, 'SIM_STATE'))
                if start is None and st['time'] >= 1.5:
                    start = (st['pose'][:2], yaw_of(st['pose'][3:]))
            end = (st['pose'][:2], yaw_of(st['pose'][3:])); y0 = start[1]
            dx, dy = end[0][0] - start[0][0], end[0][1] - start[0][1]
            fwd = dx * math.cos(y0) + dy * math.sin(y0); lat = -dx * math.sin(y0) + dy * math.cos(y0)
            angles = {n: round(math.degrees(x), 2) for n, x in zip(st['jointNames'], st['jointPositions']) if n.endswith('_steer')}
            dyaw = math.degrees(math.atan2(math.sin(end[1] - y0), math.cos(end[1] - y0)))
            if crab:
                checks = dict(moves=fwd > 1., heading_constant=abs(dyaw) < 3., ratio=abs(lat / fwd - vy_cmd / v) < .06, side=lat * vy_cmd > 0)
            else:
                checks = dict(rejected=abs(fwd) < .2, status=st['status'] == 'crab disabled')
            row = dict(crab=crab, vy_cmd=vy_cmd, forward_m=round(fwd, 3), lateral_m=round(lat, 3), ratio=round(lat / fwd, 3) if abs(fwd) > 1e-3 else None,
                       heading_change_deg=round(dyaw, 2), status=st['status'], steer_deg=angles, checks=checks, passed=all(checks.values()))
            rows.append(row); print(json.dumps(row), flush=True); stop()
    finally:
        stop(); s.loadScene(windows_path(scene))
    result = dict(passed=all(r['passed'] for r in rows), runs=rows)
    Path(a.output).write_text(json.dumps(result, indent=2) + '\n')
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
