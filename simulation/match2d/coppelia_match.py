"""Event 3 in CoppeliaSim: two copies of our car (Evader blue, Hunter red) on the Events 3/4 field.

The real Hunter and Evader state machines decide; match2d's GoalFollower (Nav2 stand-in), LiDAR-like visibility
and referee are reused. CoppeliaSim simulates the cars with the native car plant (lua/base.lua: measured 15.84 deg
4WS lock, speed response, coast), so motion, turning and collisions are physical. No ROS: this runs on Windows.
Truth poses replace localization; the sensor scripts are removed for speed.

Start a dedicated CoppeliaSim (left stopped), then from the repository root:
    & "C:\\Program Files\\CoppeliaRobotics\\CoppeliaSimEdu\\coppeliaSim.exe" -GzmqRemoteApi.rpcPort=23010
    python simulation/match2d/coppelia_match.py --seed 17 --out simulation/match2d/videos/event3_coppelia.mp4
"""
import argparse
import math
from pathlib import Path
import time

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import zmq

from match2d import BOUND, CarConfig, Match, MatchConfig

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'simulation/coppeliasim/scenes/AGV_Events34_Lyrical.ttt'
CTRL_DT = 0.04          # 25 Hz, the car's command rate
CAPTURE_DT = 0.2        # sim seconds between recorded frames
RES = (1280, 720)


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class CoppeliaMatch(Match):
    """Match whose cars are moved by CoppeliaSim physics instead of the 2D kinematic step."""

    def attach(self, sim):
        self.sim = sim
        sim.loadScene(str(SCENE))
        self.body = {'evader': sim.getObject('/AGV')}
        for path in ('/AGV/LyricalSensors', '/AGV/base_link/LidarRay', '/AGV/base_link/LidarScanDisplay'):
            sim.removeObjects([sim.getObject(path)])
        self.body['hunter'] = sim.copyPasteObjects([self.body['evader']], 1)[0]
        self.base = {'evader': sim.getObject('/AGV/base_link'), 'hunter': sim.getObject('/AGV[1]/base_link')}
        self.z0 = sim.getObjectPosition(self.body['evader'], -1)[2]
        self._place('hunter', (BOUND - 1., -BOUND + 1., 0.))  # parked in a corner until it is placed at 1:00
        for name, rgb in (('evader', [.15, .4, .95]), ('hunter', [.9, .15, .1])):
            for h in sim.getObjectsInTree(self.body[name], sim.sceneobject_shape, 0):
                if 'Wheel' not in sim.getObjectAlias(h) and 'wheel' not in sim.getObjectAlias(h):
                    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, rgb)
        for b in self.blocks:  # cinder blocks: static, respondable, grey
            h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [b[3], b[4], .2], 8 | 16)  # respondable, static
            sim.setObjectPosition(h, -1, [b[0], b[1], .1])
            sim.setObjectOrientation(h, -1, [0, 0, b[2]])
            sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, [.55, .55, .55])
        self.cam = sim.createVisionSensor(1 + 2, [RES[0], RES[1], 0, 0], [.05, 80, math.radians(55), .1, .1, .1,
                                                                        .62, .75, .9, 0, 0])
        self.cmd = {'evader': (0., 0.), 'hunter': (0., 0.)}

    def _place(self, name, pose):
        sim = self.sim
        sim.setObjectPosition(self.body[name], -1, [pose[0], pose[1], self.z0])
        sim.setObjectOrientation(self.body[name], -1, [0, 0, pose[2]])
        sim.resetDynamicObject(self.body[name] | sim.handleflag_model)

    def sync(self):
        sim = self.sim
        for name, car in (('evader', self.evader), ('hunter', self.hunter)):
            p = sim.getObjectPose(self.base[name], -1)
            yaw = yaw_of(p[3:])
            raw = sim.readCustomDataBlock(self.body[name], 'SIM_STATE')
            st = sim.unpackTable(raw) if raw else {}
            v = st.get('wheelVx', 0.)
            car.w = wrap_rate(yaw, car.pose[2], CTRL_DT) if car.pose else 0.
            car.pose, car.v = (p[0], p[1], yaw), v

    def _drive(self, name, car, d):
        nav = self.nav[name]
        if d.velocity is not None or d.state == 'DONE' or not car.active:
            nav.set_goal(None)
            self.goal[name] = None
            vx, wz = d.velocity if d.velocity is not None and d.state != 'DONE' and car.active else (0., 0.)
            tv, k = vx, (wz / vx if abs(vx) > 1e-3 else 0.)
        else:
            g = d.goal
            if g is not None:
                m = BOUND - 0.5
                g = (max(-m, min(m, g[0])), max(-m, min(m, g[1])), *g[2:])
            nav.set_goal(g)
            self.goal[name] = g
            tv, k = nav.command(car.pose, car.v, d.speed_limit, self.obstacles)
        self.cmd[name] = (tv, tv * k)

    def send(self):
        t = self.sim.getSimulationTime()
        for name, (vx, wz) in self.cmd.items():
            self.sim.writeCustomDataBlock(self.body[name], 'TWIST_COMMAND', self.sim.packTable(
                dict(time=t, vx=float(vx), vy=0., wz=float(wz), steer_mode='4ws')))

    def frame(self):
        """Camera framing both cars from behind-above, looking at their midpoint."""
        sim = self.sim
        cs = [self.evader.pose] + ([self.hunter.pose] if self.hunter.active else [])
        cx, cy = sum(c[0] for c in cs) / len(cs), sum(c[1] for c in cs) / len(cs)
        spread = max([2.5] + [math.hypot(c[0] - cx, c[1] - cy) for c in cs])
        dist = 2.2 + 1.6 * spread
        eye = [cx - .15 * dist, cy - .75 * dist, .9 * dist]
        target = [cx, cy, 0.]
        z = np.subtract(target, eye); z /= np.linalg.norm(z)
        x = np.cross([0, 0, 1], z); x /= np.linalg.norm(x)
        y = np.cross(z, x)
        sim.setObjectMatrix(self.cam, -1, [x[0], y[0], z[0], eye[0], x[1], y[1], z[1], eye[1],
                                           x[2], y[2], z[2], eye[2]])
        sim.handleVisionSensor(self.cam)
        raw, res = sim.getVisionSensorImg(self.cam)
        img = np.frombuffer(raw, dtype=np.uint8).reshape(res[1], res[0], 3)[::-1]
        return img


def wrap_rate(a, b, dt):
    return math.atan2(math.sin(a - b), math.cos(a - b)) / dt


def minimap(d, m, history, x0, y0, size=250):
    """Top-down field in the corner: zones, safe zone, posts, blocks, car trails and positions."""
    s = size / (2 * BOUND)
    px = lambda p: (x0 + (p[0] + BOUND) * s, y0 + (BOUND - p[1]) * s)
    d.rectangle((x0, y0, x0 + size, y0 + size), fill=(46, 78, 38), outline='white', width=2)
    hx, hy = m.evader_sm.home
    a, b = px((-hx * BOUND, -hy * BOUND)), px((0, 0))
    d.rectangle((min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])), fill=(48, 92, 120))
    d.line((px((-BOUND, 0)), px((BOUND, 0))), fill=(230, 220, 90), width=1)
    d.line((px((0, -BOUND)), px((0, BOUND))), fill=(230, 220, 90), width=1)
    for box, col in [(p, (150, 95, 70)) for p in m.posts] + [(b, (170, 170, 170)) for b in m.blocks]:
        c = px(box[:2])
        d.rectangle((c[0] - 3, c[1] - 3, c[0] + 3, c[1] + 3), fill=col)
    for key, col in (('ep', (70, 140, 255)), ('hp', (240, 60, 40))):
        pts = [px(h[key]) for h in history if h.get(key)]
        if len(pts) > 1:
            d.line(pts, fill=col, width=2)
        if pts:
            c = pts[-1]
            d.ellipse((c[0] - 6, c[1] - 6, c[0] + 6, c[1] + 6), fill=col, outline='white')


def overlay(img, f, result_text, speedup, m=None, history=()):
    im = Image.fromarray(img)
    d = ImageDraw.Draw(im)
    if m is not None:
        minimap(d, m, history, im.width - 265, 98)
    try:
        font = ImageFont.truetype('arial.ttf', 26)
        small = ImageFont.truetype('arial.ttf', 22)
        big = ImageFont.truetype('arialbd.ttf', 46)
    except OSError:
        font = small = big = ImageFont.load_default()
    d.rectangle((0, 0, im.width, 84), fill=(18, 22, 30))
    mm, ss = divmod(f['t'], 60)
    d.text((16, 8), f'CoppeliaSim  Event 3 Search & Destroy   clock {int(mm)}:{ss:04.1f} / 3:00   ~{speedup:.0f}x',
           fill='white', font=font)
    d.text((16, 46), f"Evader (blue): {f['es']:<16}   Hunter (red): {f['hs']:<14}   shots {f['shots']}/3",
           fill=(220, 225, 235), font=small)
    if result_text:
        w = d.textlength(result_text, font=big)
        d.rectangle(((im.width - w) / 2 - 20, im.height - 110, (im.width + w) / 2 + 20, im.height - 40),
                    fill=(255, 255, 255))
        d.text(((im.width - w) / 2, im.height - 105), result_text, fill='black', font=big)
    return np.asarray(im)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seed', type=int, default=17)
    ap.add_argument('--blocks', type=int, default=3)
    ap.add_argument('--hunter', default='tour')
    ap.add_argument('--port', type=int, default=23010)
    ap.add_argument('--out', default='event3_coppelia.mp4')
    ap.add_argument('--seconds', type=float, default=14.)
    ap.add_argument('--fps', type=int, default=30)
    a = ap.parse_args()

    car = CarConfig(min_turn_radius=0.5)  # model lock radius 0.40 m + margin
    m = CoppeliaMatch(MatchConfig(seed=a.seed, n_blocks=a.blocks, hunter_style=a.hunter, dt=CTRL_DT,
                                  hunter=car, evader=CarConfig(min_turn_radius=0.5)))
    client = RemoteAPIClient(port=a.port)
    client.socket.setsockopt(zmq.RCVTIMEO, 60000)
    sim = client.require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise SystemExit('Stop the dedicated simulator first')
    m.attach(sim)
    steps = round(CTRL_DT / sim.getSimulationTimeStep())
    sim.setStepping(True)
    sim.startSimulation()
    captured, wall = [], time.time()
    try:
        m.sync()
        while m.result is None:
            if not m.hunter.active and m.t >= m.cfg.hunter_spawn_s:
                m._place('hunter', (0., 0., 0.))
            m.sync()
            m.step()          # strategy + referee (Match.step calls our _drive, which only records commands)
            m.send()
            for _ in range(steps):
                sim.step()
            if not captured or m.t - captured[-1]['t'] >= CAPTURE_DT - 1e-6 or m.result:
                captured.append(dict(t=m.t, img=m.frame(), es=m.state['evader'], hs=m.state['hunter'],
                                     shots=len(m.shots), ep=m.evader.pose[:2],
                                     hp=m.hunter.pose[:2] if m.hunter.active else None))
        for _ in range(int(1.0 / CAPTURE_DT)):  # a second after the end, both cars stopped
            m.cmd = {'evader': (0., 0.), 'hunter': (0., 0.)}
            m.send()
            for _ in range(round(CAPTURE_DT / sim.getSimulationTimeStep())):
                sim.step()
            m.sync()
            captured.append(dict(captured[-1], t=captured[-1]['t'], img=m.frame()))
    finally:
        sim.stopSimulation()
    print(f'result {m.result} at {m.t:.1f} s sim, {time.time() - wall:.0f} s wall, {len(captured)} frames')
    for t, e in m.events:
        print(f'{t:7.2f}  {e}')

    # Video: deployment 25 % of the clip, the hunt the rest, then a 1.5 s hold on the result.
    n = int(a.seconds * a.fps)
    hold = int(1.5 * a.fps)
    n_dep = int(.25 * (n - hold))
    n_hunt = n - hold - n_dep
    end = captured[-1]['t']
    spawn = m.cfg.hunter_spawn_s
    times = list(np.linspace(0, spawn, n_dep, endpoint=False)) + list(np.linspace(spawn, end, n_hunt))
    ts = np.array([c['t'] for c in captured])
    text = {'hunter_wins_hit': 'HUNTER WINS: valid shot', 'evader_wins_extracted': 'EVADER WINS: reached safe zone',
            'hunter_wins_timeout': 'HUNTER WINS: time out'}.get(m.result, m.result)
    w = imageio.get_writer(a.out, fps=a.fps, macro_block_size=1)
    for i, t in enumerate(times):
        j = int(np.argmin(abs(ts - t)))
        c = captured[j]
        speed = spawn / (n_dep / a.fps) if t < spawn else (end - spawn) / (n_hunt / a.fps)
        w.append_data(overlay(c['img'], c, None, speed, m, captured[:j + 1]))
    for _ in range(hold):
        w.append_data(overlay(captured[-1]['img'], captured[-1], text, 1, m, captured))
    w.close()
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
