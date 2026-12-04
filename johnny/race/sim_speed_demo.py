"""Run and record the full-speed no-dwell CoppeliaSim demo in this folder.

Requires a stopped dedicated CoppeliaSim instance on --port (default 23010).
Uses the existing native plant/harness. Does not launch ROS or contact the Pi.
"""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

from PIL import Image, ImageDraw
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import zmq

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for package in ('robot_navigation', 'robot_description'):
    sys.path.insert(0, str(ROOT/'ros2_ws/src'/package))
from robot_navigation.bridge_math import image_bgr
from sim_continuous_reverse import ContinuousRace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=23010)
    parser.add_argument('--speed-fraction', type=float, default=1.)
    parser.add_argument('--scene', type=Path, default=HERE/'Event2_Speed_Demo.ttt')
    parser.add_argument('--replay', type=Path, default=HERE/'event2_full_speed.gif')
    parser.add_argument('--result', type=Path, default=HERE/'event2_full_speed_result.json')
    args = parser.parse_args()
    if not math.isfinite(args.speed_fraction) or not 0 < args.speed_fraction <= 1:
        parser.error('--speed-fraction must be in (0,1]')
    if not args.scene.is_file():
        parser.error('Scene file does not exist')
    if not all(path.resolve().parent.is_dir() for path in (args.replay, args.result)):
        parser.error('Output folders must already exist; this script creates no folders')

    native_path = ROOT/'simulation/coppeliasim/runtime/race_native.py'
    spec = importlib.util.spec_from_file_location('event2_native_demo', native_path)
    native = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(native)
    client = RemoteAPIClient(port=args.port)
    client.socket.setsockopt(zmq.RCVTIMEO, 10000)
    client.socket.setsockopt(zmq.LINGER, 0)
    sim = client.require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError('Stop the dedicated simulator before starting this demo')
    frames, motion, commands = [], [], []
    phase = {'name': 'IDLE'}

    class DemoRace(ContinuousRace):
        def tick(self, now, wall):
            cmd = super().tick(now, wall)
            phase['name'] = cmd.state
            commands.append(dict(t=now, state=cmd.state, command_vx=cmd.vx,
                                 wheel_vx=None if self.wheel is None else self.wheel['vx']))
            return cmd
    native.Race = DemoRace

    class RecordingSim:
        def __getattr__(self, name):
            return getattr(sim, name)

        def loadScene(self, path):
            sim.loadScene(path)
            self.base = sim.getObject('/AGV/base_link')
            self.body = sim.getObject('/AGV')
            self.camera = sim.getObject('/DemoReplayCamera')
            self.cfg = sim.unpackTable(sim.readCustomDataBlock(self.body, 'LYRICAL_CONFIG'))
            self.count = 0
            sim.adjustView(0, self.camera, 0, 'Event 2 full-speed simulation demo')

        def step(self):
            sim.step()
            self.count += 1
            if self.count % 5:
                return
            position = sim.getObjectPosition(self.base, -1)
            velocity, _ = sim.getObjectVelocity(self.body)
            motion.append(dict(t=sim.getSimulationTime(), position=position, velocity=velocity))
            eye = [position[0]-.6, position[1]-1.05, position[2]+.8]
            target = [position[0]+.15, position[1], position[2]+.1]
            z = [target[i]-eye[i] for i in range(3)]
            norm = math.sqrt(sum(v*v for v in z)); z = [v/norm for v in z]
            x = [-z[1], z[0], 0.]
            norm = math.sqrt(sum(v*v for v in x)); x = [v/norm for v in x]
            y = [z[1]*x[2]-z[2]*x[1], z[2]*x[0]-z[0]*x[2], z[0]*x[1]-z[1]*x[0]]
            self.last_matrix = [v for i in range(3) for v in (x[i], y[i], z[i], eye[i])]
            sim.setObjectMatrix(self.camera, -1, self.last_matrix)
            sim.handleVisionSensor(self.camera)
            raw, resolution = sim.getVisionSensorImg(self.camera)
            image = Image.frombytes('RGB', tuple(resolution), image_bgr(raw, *resolution), 'raw', 'BGR')
            labels = {'IDLE': 'Ready', 'LAUNCH': 'Starting uphill', 'UPHILL': 'Driving uphill',
                      'RETURN': 'Reversing downhill', 'FINISH': 'Stopping beyond bottom tape', 'DONE': 'Complete'}
            draw = ImageDraw.Draw(image)
            draw.rectangle((0, 0, image.width, 38), fill=(20, 24, 30))
            draw.text((15, 12), f"CoppeliaSim - {labels.get(phase['name'], phase['name'])} - "
                      f"{100*args.speed_fraction:g}% speed, no turnaround pause", fill='white')
            frames.append(image.convert('P', palette=Image.Palette.ADAPTIVE, colors=128))

    recorder = RecordingSim()
    baseline = native.run(recorder, args.scene.resolve(),
                          dict(name='full_speed_continuous_reverse', speed=args.speed_fraction), True)
    # Baseline endpoints assume a stopped RETURN handoff. Keep those results
    # intact instead of claiming the no-dwell variant passed that policy.
    checks = {k: v for k, v in baseline['checks'].items()
              if k not in ('stopped_before_reverse', 'turnaround_target')}
    checks['immediate_reverse_command'] = any(row['state'] == 'RETURN' and row['command_vx'] < 0
                                              and row['wheel_vx'] > .03 for row in commands)
    sources = [Path(__file__), HERE/'sim_continuous_reverse.py', native_path,
               ROOT/'ros2_ws/src/robot_navigation/robot_navigation/race.py',
               ROOT/'simulation/coppeliasim/lua/base.lua', args.scene.resolve()]
    result = dict(success=all(checks.values()), simulation_only=True, real_car_validated=False,
                  ros_transport_tested=False, speed_fraction=args.speed_fraction, checks=checks,
                  finish_sim_s=baseline['finish_time_s'], max_deviation_m=baseline['maximum_lane_centre_deviation_m'],
                  course=recorder.cfg['race'], baseline_stopped_policy_intentionally_changed=True,
                  baseline_acceptance=baseline, motion=motion, commands=commands,
                  source_revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
                  source_sha256={str(path.relative_to(ROOT)).replace('\\', '/'): hashlib.sha256(path.read_bytes()).hexdigest()
                                 for path in sources})
    args.result.write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    if not frames:
        raise RuntimeError('No replay frames captured')
    frames[0].save(args.replay, save_all=True, append_images=frames[1:], duration=100, loop=0, optimize=False)
    # Keep a useful image in the visible window after simulation reset.
    sim.setObjectMatrix(recorder.camera, -1, recorder.last_matrix)
    sim.handleVisionSensor(recorder.camera)
    print(json.dumps(dict(success=result['success'], finish_sim_s=result['finish_sim_s'],
                          max_deviation_m=result['max_deviation_m'], replay=str(args.replay)), indent=2))
    if not result['success']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
