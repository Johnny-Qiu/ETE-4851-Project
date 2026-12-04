"""Whole-match capture with a camera that frames both cars (demo clip only, not a benchmark).

Saves <out>/f_<elapsed>.jpg every 1/fps s of match time from the referee start until the
simulation stops (or --end), plus <out>/poses.jsonl (hunter/evader xy per frame).
"""
import argparse, json, math, os, time
import numpy as np, cv2
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

p = argparse.ArgumentParser()
p.add_argument('--host', required=True); p.add_argument('--port', type=int, default=23010)
p.add_argument('--out', required=True); p.add_argument('--end', type=float, default=181.)
p.add_argument('--fps', type=float, default=10.)
a = p.parse_args(); os.makedirs(a.out, exist_ok=True)
sim = RemoteAPIClient(host=a.host, port=a.port).require('sim')
print('waiting for a new simulation...', flush=True)
while sim.getSimulationState() != sim.simulation_stopped: time.sleep(.5)
while sim.getSimulationState() == sim.simulation_stopped: time.sleep(.2)
time.sleep(1.)
agv = sim.getObject('/AGV'); opp = sim.getObject('/ScriptedOpponent')

def look_at(eye, target):
    z = np.subtract(target, eye); z = z / np.linalg.norm(z)
    x = np.cross((0, 0, 1), z); x = x / np.linalg.norm(x); y = np.cross(z, x)
    return [x[0], y[0], z[0], eye[0], x[1], y[1], z[1], eye[1], x[2], y[2], z[2], eye[2]]

W, H = 1280, 720
cam = sim.createVisionSensor(1 | 2, [W, H, 0, 0], [0.05, 120., math.radians(60), .05, .05, .05, .55, .7, .85, 0, 0])
view = np.array([0., -.75, .66]); view /= np.linalg.norm(view)
centre = None; dist = None
nxt = 0.; saved = 0; log = open(os.path.join(a.out, 'poses.jsonl'), 'w')
while sim.getSimulationState() != sim.simulation_stopped:
    raw = sim.readCustomDataBlock(agv, 'SIM_REFEREE'); ref = sim.unpackTable(raw) if raw else {}
    if not ref.get('active'):
        time.sleep(.05); continue
    elapsed = sim.getSimulationTime() - ref['start_s']
    if elapsed > a.end: break
    if elapsed < nxt:
        time.sleep(.005); continue
    h = sim.getObjectPosition(agv, -1); e = sim.getObjectPosition(opp, -1)
    mid = np.array([(h[0] + e[0]) / 2, (h[1] + e[1]) / 2, 0.])
    want = min(24., max(6., 1.15 * math.hypot(h[0] - e[0], h[1] - e[1]) + 4.))
    centre = mid if centre is None else centre + .2 * (mid - centre)
    dist = want if dist is None else dist + .15 * (want - dist)
    sim.setObjectMatrix(cam, -1, look_at(centre + dist * view, centre))
    sim.handleVisionSensor(cam)
    img, res = sim.getVisionSensorImg(cam)
    frame = cv2.cvtColor(np.flipud(np.frombuffer(img, dtype=np.uint8).reshape(res[1], res[0], 3)), cv2.COLOR_RGB2BGR)
    cv2.imwrite(os.path.join(a.out, 'f_%07.2f.jpg' % elapsed), frame, [cv2.IMWRITE_JPEG_QUALITY, 88])
    log.write(json.dumps(dict(t=elapsed, hunter=h[:2], evader=e[:2])) + '\n')
    saved += 1; nxt += 1. / a.fps
print('saved', saved, 'frames', flush=True)
