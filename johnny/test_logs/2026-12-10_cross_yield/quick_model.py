"""Quick geometry check of the crossing guard (no Trader heat): we drive straight at 1 m/s, one robot meets our line.
Compares guard off / straight prediction / unicycle prediction on straight, curving and passing-clear robots, with the
bench's tracker noise. Also replays the J36 empty-field recording for false holds.   python quick_model.py [n]"""
import gzip, json, math, random, sys
from pathlib import Path
R = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(R / 'ros2_ws/src/robot_navigation'))
from robot_navigation import trader as T  # noqa: E402
from robot_navigation.event_common import Observation, Track, corners, exterior_gap  # noqa: E402
POSTS = json.loads((R / 'ros2_ws/src/robot_navigation/config/event_posts.json').read_text())
FIT = T.turn_rate


def case(rng, kind):
    """Robot states backwards and forwards from the meeting point at x = 3..5 m on our line."""
    t_hit = rng.uniform(3, 5)
    u, h = rng.uniform(.4, 1.), rng.choice((-1, 1)) * math.radians(rng.uniform(50, 130))
    w = rng.choice((-1, 1)) * rng.uniform(.3, .7) if kind == 'curve' else 0.
    late = rng.uniform(-.3, .3) if kind != 'clear' else rng.choice((-1, 1)) * rng.uniform(1.8, 2.8)
    def at(t):
        s = t - (t_hit + late)
        if abs(w) < 1e-6:
            return t_hit + u * s * math.cos(h), u * s * math.sin(h), h
        a = h + w * s
        return t_hit + u / w * (math.sin(a) - math.sin(h)), -u / w * (math.cos(a) - math.cos(h)), a
    return at, u


def oncoming(rng):
    """Head-on within 10 deg, passing 0.3-0.7 m to our side: not a crosser, a hold here is a false one."""
    u, h = rng.uniform(.4, 1.), math.pi + math.radians(rng.uniform(-10, 10))
    off, tm = rng.choice((-1, 1)) * rng.uniform(.3, .7), rng.uniform(3, 5)
    return (lambda t: (tm + u * (t - tm) * math.cos(h), off + u * (t - tm) * math.sin(h), h)), u


def run(at, u, seed, on):
    rng = random.Random(seed)
    core = T.TradingPost((0, 0), POSTS, cross_yield=on)
    x, v, t, n, gap, held, hit_v, hist = 0., 1., 0., [0., 0.], 9., 0., None, []
    while t < 11:
        rx, ry, rh = at(t)
        f = math.exp(-.05 / .5)
        n = [a * f + rng.gauss(0, .15) * math.sqrt(1 - f * f) for a in n]
        hist.append((rx, ry, rh))
        ox, oy, oh = hist[max(0, len(hist) - 5)]                      # 0.2 s old
        vx, vy = u * math.cos(oh), u * math.sin(oh)
        tr = Track('r', ox + vx * .2, oy + vy * .2, vx=vx + n[0], vy=vy + n[1], yaw=oh, length=.341, width=.28, moving_for=min(t, 2.))
        tracks = [tr] if abs(math.atan2(ry, rx - x)) < math.radians(125) else []
        d = core.cross_guard(Observation(now=t, pose=(x, 0., 0.), tracks=tracks, linear_speed_mps=v), T.Decision('GO_TO_POST', goal=(12., 0., 0.), speed_limit=1.))
        stop = d.state == 'CROSS_YIELD'
        held += .05 * stop
        v += max(-.1, min(.1, (0. if stop else 1.) - v))
        x += v * .05
        g = exterior_gap(corners((x, 0., 0.), .341, .28), corners((rx, ry, rh), .341, .28))
        gap = min(gap, g)
        if g <= 0 and hit_v is None:
            hit_v = v
        t += .05
    return hit_v, held


def main(n):
    for kind in ('straight', 'curve', 'clear', 'oncoming'):
        out = {}
        for name in ('off', 'straight model', 'unicycle'):
            T.turn_rate = (lambda _h: 0.) if name == 'straight model' else FIT
            res = []
            for i in range(n):
                rng = random.Random(f'{kind}/{i}')
                at, u = oncoming(rng) if kind == 'oncoming' else case(rng, kind)
                res.append(run(at, u, i, name != 'off'))
            out[name] = res
            hits = [h for h, _ in res if h is not None]
            print(f'{kind:8s} {name:14s} hits {len(hits):4d}/{n}  while we moved > 0.1 m/s {sum(h > .1 for h in hits):4d}  heats held {sum(b > 0 for _, b in res):4d}  mean hold {sum(b for _, b in res) / n:.2f} s')
    T.turn_rate = FIT
    rows = [json.loads(l) for l in gzip.open(R / 'johnny/test_logs/2026-12-09_j30_hunter_ground_clutter/j36_tracks_car_still.jsonl.gz', 'rt')]
    t0 = rows[0]['t']
    rows = [r for r in rows if 5 <= r['t'] - t0 < 90]
    for b in (-40, -30, -20, -10, 0, 10, 20, 30, 40):
        core, held = T.TradingPost((0, 0), POSTS, cross_yield=True), 0
        for r in rows:
            o = Observation(now=r['t'] - t0, pose=(0., 0., math.radians(b)), tracks=[Track(**k) for k in r['msg']['tracks']], linear_speed_mps=1.)
            held += core.cross_guard(o, T.Decision('GO_TO_POST', goal=(9., 0., 0.), speed_limit=1.)).state == 'CROSS_YIELD'
        print(f'J36 empty field, heading {b:+3d} deg: held {100 * held / len(rows):5.1f} % of scans, {core.cross_holds} holds, {core.cross_timeouts} gave up')


if __name__ == '__main__':
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 300)
