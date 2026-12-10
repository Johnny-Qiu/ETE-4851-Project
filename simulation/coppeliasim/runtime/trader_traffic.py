"""Event 4 Trader matches with other robots on the field (heat 2 has three) and the proposed blocks.

The other two robots are scripted "dumb" traders: each runs its own four-post heat on a fixed timetable
(drive, pivot in place, dock straight in, beep, reverse out, next post, exit) and never reacts to our car.
They are respondable boxes the size of our footprint, so our LiDAR, Nav2 costmap and contact counter see them.

  rival  : same first post as ours, faster on the legs, so it is usually docked there when we arrive
  counter: our post order reversed (meets us head-on on the loop)

Bases are not set by the organizers. Assumption here: ours near the centre (as event_benchmark), the others 1.5 m out
toward their own first post (a first leg across another robot's base just measures a crash at the start).
Scenario draws reuse match_benchmark.scenarios (same seed => same Trader start poses as event_benchmark.py).

Base safety (2026-12-09, claude/e4n-creep): the car's base_node LiDAR reflex (robot_hardware.safety, front corridor
stop + safety_creep_mps 0.10, J38) runs on the sim base by default (--base-safety-creep 0.10); --no-base-safety = the
runs before it (E4N traffic s20261201 0/4, s20261202 2/4). result.json records it as base_safety.

Build only:  python3 trader_traffic.py --seed 20261201 --n 2 --build-only --output <dir>
Run:         python3 trader_traffic.py --sim-host <host> --seed 20261201 --n 2 --output <fresh dir>
"""
import argparse
import json
import math
from pathlib import Path
import random
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'ros2_ws/src/robot_navigation/config'
POSTS = json.loads((CONFIG / 'event_posts.json').read_text())
BY_ID = {p['id']: p for p in POSTS}
BOUND = 15.24
RING_M = 10.2          # loop waypoints on each centerline, outside the proposed blocks (29.5 ft = 8.99 m)
PRE_M = 1.0            # straight run-in to staging, like a careful team's approach
BASE_M = 1.5           # opponent bases: this far from the centre toward their first post
SIDE_M = 1.1           # passing point beside a post when coming from the inner square
SIZE = dict(length_m=.341, width_m=.280, height_m=.25)   # our Nav2 footprint; taller than our 7.4 in scan plane


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def post_angle(post):
    return math.atan2(post['center'][1], post['center'][0])


class Timetable:
    """Keyframes [t, x, y, yaw]: straight legs at a speed, pivots in place at a turn rate."""

    def __init__(self, t, pose, speed, turn_rate=1.5):
        self.frames = [[t, *pose]]
        self.speed, self.turn_rate = speed, turn_rate

    @property
    def pose(self):
        return self.frames[-1][1:]

    def wait(self, seconds):
        t, x, y, yaw = self.frames[-1]
        self.frames.append([t + seconds, x, y, yaw])

    def turn_to(self, yaw):
        t, x, y, old = self.frames[-1]
        d = abs(wrap(yaw - old))
        if d > 1e-3:
            self.frames.append([t + d / self.turn_rate, x, y, old + wrap(yaw - old)])

    def drive(self, x, y, speed=None, reverse=False):
        t, ox, oy, yaw = self.frames[-1]
        length = math.hypot(x - ox, y - oy)
        if length < 1e-3:
            return
        heading = math.atan2(y - oy, x - ox) + (math.pi if reverse else 0.)
        self.turn_to(heading)
        t, _, _, yaw = self.frames[-1]
        self.frames.append([t + length / (speed or self.speed), x, y, yaw])


def ring_points(a, b, direction):
    """Centerline loop points from angle a to angle b going direction (+1 ccw, -1 cw)."""
    points, angle = [], a
    span = (b - a) % (2 * math.pi) if direction > 0 else (a - b) % (2 * math.pi)
    for k in range(1, 4):
        mid = a + direction * k * math.pi / 2 - direction * math.pi / 4
        if (mid - a) * direction > 0 and abs(mid - a) < span:
            points.append((RING_M * math.cos(mid), RING_M * math.sin(mid)))
    return points


def dumb_trader(name, base, order, *, speed, start_s, direction, dock_speed=.12, dwell_s=1.5, reverse_speed=.25):
    tt = Timetable(0., base, speed)
    tt.wait(start_s)
    previous = None
    for pid in order:
        post = BY_ID[pid]
        nx, ny = post['outward']
        sx, sy, syaw = post['staging']
        pre = (sx + nx * PRE_M, sy + ny * PRE_M)
        if previous is None:
            # leave the inner square beside the post (the post itself blocks the diagonal)
            px, py = -ny * direction, nx * direction
            cx, cy = post['center']
            tt.drive(cx + px * SIDE_M, cy + py * SIDE_M)
        else:
            for p in ring_points(post_angle(previous), post_angle(post), direction):
                tt.drive(*p)
        tt.drive(*pre)
        tt.drive(sx, sy, speed=min(speed, .4))
        tt.turn_to(syaw)
        ox, oy = post['opening']
        tt.drive(ox - nx * .01, oy - ny * .01, speed=dock_speed)     # nose ~3 cm off the back wall
        tt.wait(dwell_s)                                             # beep
        tt.drive(sx, sy, speed=reverse_speed, reverse=True)
        previous = post
    # exit straight out along the last post's axis, then leave the field
    nx, ny = previous['outward']
    sx, sy, _ = previous['staging']
    out = (BOUND + .6 - abs(sx)) * math.sqrt(2)
    tt.drive(sx + nx * out, sy + ny * out)
    return dict(id=name, keyframes=[[round(v, 4) for v in f] for f in tt.frames], speed_mps=speed,
                order=list(order), direction=direction, **SIZE)


def our_order(start):
    sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_navigation'))
    from robot_navigation.trader import plan_posts
    return plan_posts(tuple(start[:2]), POSTS)[1]


def parked_trader(name, pid, hold_s=600.):
    """A robot docked in post `pid` (same docked pose as dumb_trader) that never moves all heat."""
    post = BY_ID[pid]
    nx, ny = post['outward']
    _, _, syaw = post['staging']
    ox, oy = post['opening']
    x, y = round(ox - nx * .01, 4), round(oy - ny * .01, 4)
    return dict(id=name, keyframes=[[0., x, y, round(syaw, 4)], [hold_s, x, y, round(syaw, 4)]], speed_mps=0.,
                order=[pid], direction=0, parked=True, **SIZE)


def add_traffic(scenario, seed, blocks='proposal', mode='both', index=0):
    rng = random.Random(f'{seed}:{scenario["name"]}')
    ours = our_order(scenario['start_pose'])
    turn = 1 if (post_angle(BY_ID[ours[1]]) - post_angle(BY_ID[ours[0]])) % (2 * math.pi) < math.pi else -1
    def base(first):
        # BASE_M out from the centre toward the robot's own first post, so no first leg crosses another base
        a = post_angle(BY_ID[first])
        return (BASE_M * math.cos(a), BASE_M * math.sin(a), rng.uniform(-math.pi, math.pi))
    rival = dumb_trader('rival', base(ours[0]), ours,
                        speed=rng.uniform(.8, .95), start_s=rng.uniform(0., 2.), direction=turn)
    counter = dumb_trader('counter', base(ours[-1]), list(reversed(ours)),
                          speed=rng.uniform(.5, .65), start_s=rng.uniform(0., 4.), direction=-turn)
    # mode (2026-12-10 James Thursday row, harness only): both = rival + counter (worst case, the default);
    # one = a single robot ("lucky draw"): rival on even heats, counter on odd heats, so both kinds are covered;
    # parked = no moving traffic, one robot docked in post_(index % 4 + 1) all heat (stuck-post rule; every post covered).
    if mode == 'both':
        traders, suffix = [rival, counter], '_traffic'
    elif mode == 'one':
        traders, suffix = [(rival, counter)[index % 2]], '_one' + ('rival', 'counter')[index % 2]
    elif mode == 'parked':
        pid = sorted(BY_ID)[index % len(BY_ID)]
        traders, suffix = [parked_trader('parked', pid)], f'_parked{pid}'
    else:
        raise ValueError(mode)
    value = dict(scenario, name=scenario['name'] + suffix, traders=traders, our_planned_order=ours, traffic_mode=mode,
                 trader_detection_range_m=12.)
    if blocks:
        cfg = json.loads((CONFIG / 'event4_blocks.json').read_text())
        size = cfg['block_size_m']
        value['covers'] = [dict(x=b['x'], y=b['y'], yaw=b['yaw_rad'], length_m=size['length'], width_m=size['width'],
                                height_m=size['height']) for b in cfg['layouts'][blocks]]
        value['trader_block_layout'] = blocks
    value['maximum_wall_s'] = 600.
    value['traffic_note'] = ('Scripted dumb traders on fixed timetables; they never react to our car. Bases 1.5 m from the '
                             'centre toward their first post are an assumption (organizers have not set them).')
    return value


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', required=True)
    p.add_argument('--sim-host')
    p.add_argument('--n', type=int, default=2)
    p.add_argument('--seed', type=int, default=20261201)
    p.add_argument('--blocks', default='proposal', help="event4_blocks.json layout, or '' for none")
    p.add_argument('--controller', choices=['mppi', 'simple'], default='mppi', help='simple = the car follower (Friday Event 4 stack)')
    p.add_argument('--base-safety-creep', type=float, default=.10, metavar='MPS',
                   help='base_node LiDAR safety reflex on the sim base, as on the car (J38 Event 4 stack: creep 0.10)')
    p.add_argument('--no-base-safety', action='store_true', help='no reflex (runs before 2026-12-09 claude/e4n-creep)')
    p.add_argument('--allow-crab', action='store_true', help='base_node allow_crab on the sim base (crab passing, FOURTH)')
    p.add_argument('--inject-base-lua', action='store_true', help='crab-off arm of a paired crab test: same base.lua as --allow-crab')
    p.add_argument('--no-drive-model', action='store_true', help='sim base honours any speed (old clock, no 15 %% throttle floor)')
    p.add_argument('--build-only', action='store_true')
    p.add_argument('--traffic', choices=['both', 'one', 'parked'], default='both',
                   help='both = rival + counter (default); one = one of them per heat (seeded); parked = one robot docked in post_(i %% 4 + 1) all heat')
    a = p.parse_args()
    sys.path.insert(0, str(ROOT / 'ros2_ws/src/robot_navigation'))
    from robot_navigation.match_benchmark import scenarios
    here = Path(__file__).resolve().parent
    templates = {role: json.loads((here / f'event_{role}.json').read_text()) for role in ('evader', 'hunter', 'trader')}
    values = [add_traffic(s, a.seed, a.blocks, a.traffic, i) for i, s in enumerate(x for x in scenarios(templates, a.n, a.seed) if x['role'] == 'trader')]
    out = Path(a.output)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'scenarios.json').write_text(json.dumps(values, indent=2) + '\n')
    if a.build_only:
        for v in values:
            print(v['name'], 'ours', v['our_planned_order'],
                  *[(t['id'], t['order'], round(t['keyframes'][-1][0], 1)) for t in v['traders']])
        return
    if not a.sim_host:
        p.error('--sim-host is required unless --build-only')
    results = []
    for scenario in values:
        directory = out / scenario['name']
        directory.mkdir(parents=True, exist_ok=True)
        source = directory / 'scenario.json'
        source.write_text(json.dumps(scenario, indent=2) + '\n')
        if not (directory / 'result.json').exists():
            with (directory / 'match.log').open('w') as log:
                subprocess.run([sys.executable, str(here / 'event_match.py'), '--sim-host', a.sim_host, '--scenario', str(source),
                                '--output', str(directory), '--tuning-file', str(CONFIG / 'mppi_tuned.json'), '--controller', a.controller,
                                *([] if a.no_base_safety else ['--base-safety-creep', str(a.base_safety_creep)]),
                                *(['--no-drive-model'] if a.no_drive_model else []),
                                *(['--allow-crab'] if a.allow_crab else []),
                                *(['--inject-base-lua'] if a.inject_base_lua else [])],
                               stdout=log, stderr=subprocess.STDOUT, check=False)
        r = json.loads((directory / 'result.json').read_text())
        results.append(r)
        row = {k: r.get(k) for k in ('success', 'outcome', 'won', 'collision_steps', 'undock_passed', 'route_reverse_passed',
                                     'timing_passed', 'delivery_passed', 'real_time_factor', 'base_safety', 'error')}
        row['trades'] = len((r.get('referee') or {}).get('referee_visited') or [])
        row['contact_steps_by_kind'] = (r.get('contact_classes') or {}).get('steps')   # C12, with E4N_CONTINUE_ON_CONTACT=1
        print(scenario['name'], json.dumps(row), flush=True)
    (out / 'result.json').write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()
