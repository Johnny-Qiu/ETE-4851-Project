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
CAPTURE_DT = 0.1        # sim seconds between recorded frames from 58 s (0.4 s before)
LIDAR_RAYS, LIDAR_RANGE = 360, 10.   # 1 deg like a real 2D LiDAR; every 4th miss is drawn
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

    def lidar(self):
        """Evader's 2D LiDAR (from its centre, as the match logic uses): ray ends and whether they hit the Hunter."""
        x, y = self.evader.pose[:2]
        hunter = (*self.hunter.pose, self.cfg.hunter.length, self.cfg.hunter.width) if self.hunter.active else None
        rays = []
        for i in range(LIDAR_RAYS):
            a = 2 * math.pi * i / LIDAR_RAYS
            end = (x + LIDAR_RANGE * math.cos(a), y + LIDAR_RANGE * math.sin(a))
            best, hit = 1., False
            for box, is_h in [(b, False) for b in self.obstacles] + ([(hunter, True)] if hunter else []):
                t = ray_box_t((x, y), end, box)
                if t is not None and t < best:
                    best, hit = t, is_h
            rays.append(((x + best * (end[0] - x), y + best * (end[1] - y)), hit))
        return rays

    def sensing_lines(self, eye, x, y, z):
        """LiDAR rays (red where they hit the Hunter) and the tracked Hunter velocity, projected into the image."""
        W, H = RES
        f = (W / 2) / math.tan(math.radians(55) / 2)
        def proj(p):
            v = np.subtract(p, eye)
            pz = v @ z
            return None if pz < .2 else (W / 2 - f * (v @ x) / pz, H / 2 - f * (v @ y) / pz)
        lines = []
        ex, ey = self.evader.pose[:2]
        a = proj((ex, ey, .12))
        for i, ((px, py), hit) in enumerate(self.lidar()):
            if not hit and i % 4:
                continue
            b = proj((px, py, .12))
            if a and b:
                lines.append((a, b, (255, 60, 40) if hit else (90, 255, 210), 4 if hit else 1))
        for tr in self.last_tracks['evader']:
            if not tr.grey_block and math.hypot(tr.vx, tr.vy) > .05:  # tracked Hunter velocity, 1.5 s ahead
                p, q = proj((tr.x, tr.y, .3)), proj((tr.x + 1.5 * tr.vx, tr.y + 1.5 * tr.vy, .3))
                if p and q:
                    lines.append((p, q, (255, 230, 40), 6))
        return lines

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
        self.last_lines = self.sensing_lines(eye, x, y, z)
        return img


def ray_box_t(a, b, box):
    """Entry parameter (0..1) of segment a-b into an oriented box, or None."""
    cx, cy, yaw, L, W = box
    c, s = math.cos(-yaw), math.sin(-yaw)
    x0, y0 = (a[0] - cx) * c - (a[1] - cy) * s, (a[0] - cx) * s + (a[1] - cy) * c
    x1, y1 = (b[0] - cx) * c - (b[1] - cy) * s, (b[0] - cx) * s + (b[1] - cy) * c
    t0, t1 = 0., 1.
    for p, q in ((x0 - x1, x0 + L / 2), (x1 - x0, L / 2 - x0), (y0 - y1, y0 + W / 2), (y1 - y0, W / 2 - y0)):
        if p == 0:
            if q < 0:
                return None
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return None
    return t0


def sensing_text(m):
    """What the Evader's LiDAR tracker and HIDE->FLEE rule are doing right now (one line)."""
    e = m.evader_sm
    if e.state == 'SCAN' or (m.t < 2 and e.state == 'DEPLOY'):
        return 'Evader LiDAR: scanning for cinder blocks', (200, 230, 255)
    if e.state.startswith('FLEE') and e.flee_reason:
        return f'Evader: FLEE  ({e.flee_reason})', (255, 120, 100)
    if not m.hunter.active:
        return 'Evader LiDAR: watching for the Hunter (spawns at 1:00)', (200, 230, 255)
    hunters = [t for t in m.last_tracks['evader'] if not t.grey_block]
    if not hunters:
        return 'Evader LiDAR: Hunter not in view', (200, 230, 255)
    h = hunters[0]
    d = math.hypot(h.x - m.evader.pose[0], h.y - m.evader.pose[1])
    if e.approach_s > 0:
        return f'Evader LiDAR: Hunter at {d:.1f} m, heading at us {min(e.approach_s, 1.):.1f} / 1.0 s', (255, 225, 80)
    return f'Evader LiDAR: Hunter seen at {d:.1f} m, not heading at us', (200, 230, 255)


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
    im = Image.fromarray(img).convert('RGBA')
    layer = Image.new('RGBA', im.size, (0, 0, 0, 0))
    dl = ImageDraw.Draw(layer)
    for p, q, col, width in f.get('lines', []):
        dl.line((p, q), fill=(*col, 110 if width == 1 else 255), width=width)
    im = Image.alpha_composite(im, layer).convert('RGB')
    d = ImageDraw.Draw(im)
    if m is not None:
        minimap(d, m, history, im.width - 265, 134)
    try:
        font = ImageFont.truetype('arial.ttf', 26)
        small = ImageFont.truetype('arial.ttf', 22)
        big = ImageFont.truetype('arialbd.ttf', 46)
    except OSError:
        font = small = big = ImageFont.load_default()
    d.rectangle((0, 0, im.width, 120), fill=(18, 22, 30))
    d.text((16, 84), f['sense'], fill=f['sense_col'], font=font)
    mm, ss = divmod(f['t'], 60)
    d.text((16, 8), f'CoppeliaSim  Event 3 Search & Destroy   clock {int(mm)}:{ss:04.1f} / 3:00   ~{speedup:.1f}x' if speedup < 1.95 else f'CoppeliaSim  Event 3 Search & Destroy   clock {int(mm)}:{ss:04.1f} / 3:00   ~{speedup:.0f}x',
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
    ap.add_argument('--hunter-set', default='', help='Hunter attribute overrides, e.g. close_m=0,close_min_speed=0.5')
    ap.add_argument('--hunter-sees-blocks', action='store_true', help='as hunter_bench.py (the real tracker will)')
    ap.add_argument('--no-video', action='store_true', help='only print the result and events')
    a = ap.parse_args()

    car = CarConfig(min_turn_radius=0.5)  # model lock radius 0.40 m + margin
    m = CoppeliaMatch(MatchConfig(seed=a.seed, n_blocks=a.blocks, hunter_style=a.hunter, dt=CTRL_DT,
                                  hunter=car, evader=CarConfig(min_turn_radius=0.5),
                                  hunter_sees_blocks=a.hunter_sees_blocks))
    for k, v in (p.split('=') for p in a.hunter_set.split(',') if p):
        setattr(m.hunter_sm, k, float(v))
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
            every = CAPTURE_DT if m.t >= 58 else 4 * CAPTURE_DT
            if not captured or m.t - captured[-1]['t'] >= every - 1e-6 or m.result:
                sense, col = sensing_text(m)
                img = m.frame()
                captured.append(dict(t=m.t, img=img, lines=m.last_lines, es=m.state['evader'], hs=m.state['hunter'], sense=sense, sense_col=col,
                                     shots=len(m.shots), ep=m.evader.pose[:2],
                                     hp=m.hunter.pose[:2] if m.hunter.active else None))
        for _ in range(int(1.0 / CAPTURE_DT)):  # a second after the end, both cars stopped
            m.cmd = {'evader': (0., 0.), 'hunter': (0., 0.)}
            m.send()
            for _ in range(round(CAPTURE_DT / sim.getSimulationTimeStep())):
                sim.step()
            m.sync()
            img = m.frame()
            captured.append(dict(captured[-1], t=captured[-1]['t'], img=img, lines=m.last_lines))
    finally:
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(.1)
        sim.closeScene()  # unsaved changes left loaded make the next loadScene show a blocking dialog
    print(f'result {m.result} at {m.t:.1f} s sim, {time.time() - wall:.0f} s wall, {len(captured)} frames')
    for t, e in m.events:
        print(f'{t:7.2f}  {e}')
    if a.no_video:
        return

    # Video: deployment fast, the hunt fast, slow motion from 3 s before the flee trigger to 2 s after it,
    # the chase, then a 2 s hold on the result. --seconds is ignored when there is a flee trigger.
    end = captured[-1]['t']
    spawn = m.cfg.hunter_spawn_s
    tf = next((c['t'] for c in captured if c['es'].startswith('FLEE')), None)
    if tf is None:
        segs = [(0, spawn, 3.), (spawn, end, a.seconds - 4.5)]
    else:
        a0, a1 = max(spawn, tf - 3.), min(end, tf + 2.)
        segs = [(0, spawn, 3.), (spawn, a0, 3.), (a0, a1, 6.), (a1, end, max(2., (end - a1) / 2.5))]
    times, speeds = [], []
    for t0, t1, dur in segs:
        k = max(1, int(dur * a.fps)) if t1 > t0 else 0
        times += list(np.linspace(t0, t1, k, endpoint=False))
        speeds += [(t1 - t0) / max(dur, 1e-6)] * k
    hold = int(2 * a.fps)
    ts = np.array([c['t'] for c in captured])
    text = {'hunter_wins_hit': 'HUNTER WINS: valid shot', 'evader_wins_extracted': 'EVADER WINS: reached safe zone',
            'hunter_wins_timeout': 'HUNTER WINS: time out'}.get(m.result, m.result)
    w = imageio.get_writer(a.out, fps=a.fps, macro_block_size=1)
    for t, speed in zip(times, speeds):
        j = int(np.argmin(abs(ts - t)))
        c = captured[j]
        w.append_data(overlay(c['img'], c, None, speed, m, captured[:j + 1]))
    for _ in range(hold):
        w.append_data(overlay(captured[-1]['img'], captured[-1], text, 1, m, captured))
    w.close()
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
