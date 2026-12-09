"""Event 3 rule / field-layout experiments (2026-12-06, Claude web session for Johnny). Results: SHARED_NOTES.md
2026-12-06 "Event 3 rules change". Does not change match2d defaults: layouts and Hunter starts are patched in here.

    python simulation/match2d/rules_experiments.py                       # all variants, 50 layouts x 2 opponents
    python simulation/match2d/rules_experiments.py --only "origin, pinwheel ccw" --seeds 120
    python simulation/match2d/rules_experiments.py --block-hunter         # Hunter that checks the 4 blocks first

Variants = (block layout, Hunter start radius, Evader free at 1:00). Hunter start r > 0: middle of a random side at
radius r (drawn from the seed, after the Evader has parked). The Evader gets the true block boxes (evader_scans=False:
the field is fixed and announced) and the v8 match-day settings per opponent.
"""
import argparse, collections, json, math, multiprocessing as mp, os, random, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros2_ws', 'src', 'robot_navigation'))
import match2d
from match2d import Match, opponent_config, BOUND, wrap
from scorecard import v6_layout, evader_kwargs_for

V8 = dict(wide_routes=True, stealth=True, stall=True, stall_hold_undiscovered=True, stall_min_cover_m=.7,
          stall_retreat=False)
PER = {'typical': dict(leave_mode='early', hunter_range=12., **V8), 'strong': dict(leave_mode='early', hunter_fov_deg=180.)}
_random_field = match2d.make_field
BLOCKS_JSON = os.path.join(HERE, '..', '..', 'ros2_ws', 'src', 'robot_navigation', 'config', 'event_blocks.json')


def json_layout(name):
    cfg = json.load(open(BLOCKS_JSON)); size = cfg['block_size_m']
    def f(rng, n):
        posts, _ = _random_field(rng, 0)
        return posts, [(b['x'], b['y'], b['yaw_rad'], size['length'], size['width']) for b in cfg['layouts'][name]]
    return f


def axis_layout(r):   # blocks centred ON the centerlines (rejected: no hide wholly inside one zone)
    def f(rng, n):
        posts, _ = _random_field(rng, 0)
        return posts, [(r * math.cos(a), r * math.sin(a), a + math.pi / 2, .41, .20) for a in (0, math.pi / 2, math.pi, 1.5 * math.pi)]
    return f


LAYOUTS = {'random': lambda: _random_field, 'pinwheel ccw': lambda: json_layout('ccw'),
           'pinwheel cw': lambda: json_layout('cw'), 'axis 4 m': lambda: axis_layout(4.)}
EDGE, INNER = BOUND - .6, 7.62
VARIANTS = {
    'origin, random': ('random', 0., False),
    'origin, random, free at 1:00': ('random', 0., True),
    'edge, random': ('random', EDGE, False),
    'edge, random, free at 1:00': ('random', EDGE, True),
    'inner side, random': ('random', INNER, False),
    'origin, pinwheel ccw': ('pinwheel ccw', 0., False),
    'origin, pinwheel cw': ('pinwheel cw', 0., False),
    'edge, pinwheel ccw': ('pinwheel ccw', EDGE, False),
    'inner side, pinwheel ccw': ('pinwheel ccw', INNER, False),
}


class RuleMatch(Match):
    def __init__(self, cfg, spawn_r=0., free=False):
        super().__init__(cfg); self.spawn_r, self.free, self.k, self.hide = spawn_r, free, None, None

    def step(self):
        if self.k is None and self.t >= self.cfg.hunter_spawn_s:
            self.k = random.Random(self.cfg.seed * 31 + 7).randrange(4)
            self.hide = self.evader.pose[:2]
            if self.spawn_r:
                a = self.k * math.pi / 2
                self.hunter.pose = (self.spawn_r * math.cos(a), self.spawn_r * math.sin(a), a + math.pi)
            if self.free and self.evader_sm.arrive is not None:
                self.evader_sm.arrive = min(self.evader_sm.arrive, self.t - 60.)   # stationary minute ends at release
        return super().step()


def block_hunter_points(style, rng, _orig=match2d.hunter_search_points):
    if style != 'blocks':
        return _orig(style, rng)
    cfg = json.load(open(BLOCKS_JSON))
    pts = [(b['x'] * 1.4, b['y'] * 1.4) for b in cfg['layouts']['ccw']]   # look behind each block from outside it
    return rng.sample(pts, 4) + [(0., 0.)]


def one(args):
    seed, opp, name, block_hunter = args
    lay, spawn_r, free = VARIANTS[name]
    match2d.make_field = LAYOUTS[lay]()
    style, blocks = v6_layout(seed)
    if block_hunter:
        match2d.hunter_search_points = block_hunter_points; style = 'blocks'
    m = RuleMatch(opponent_config(opp, seed=seed, hunter_style=style, n_blocks=blocks, evader_scans=False,
                                  evader_kwargs=evader_kwargs_for(opp, {}, PER)), spawn_r, free)
    m.run()
    hx, hy = m.hide
    near_hide = [hx > 0, hy > 0, hx < 0, hy < 0][m.k]   # drawn side borders the hide zone (else the safe zone)
    return dict(name=name, seed=seed, opp=opp, result=m.result, win=m.result.startswith('evader_wins'),
                t=m.t, near_hide=near_hide)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seeds', type=int, default=50); ap.add_argument('--first-seed', type=int, default=5000)
    ap.add_argument('--only', action='append', default=[], help='variant name (repeatable)')
    ap.add_argument('--block-hunter', action='store_true', help="Hunter tour checks behind each pinwheel block first")
    a = ap.parse_args()
    names = a.only or (['origin, pinwheel ccw'] if a.block_hunter else list(VARIANTS))
    jobs = [(s, o, n, a.block_hunter) for n in names for o in ('typical', 'strong')
            for s in range(a.first_seed, a.first_seed + a.seeds)]
    with mp.Pool() as p:
        rows = p.map(one, jobs, chunksize=2)
    print(f'Evader wins, {a.seeds} layouts from seed {a.first_seed}' + (' (block-checking Hunter)' if a.block_hunter else ''))
    for n in names:
        out = [f'{n:30s}']
        for o in ('typical', 'strong'):
            rs = [r for r in rows if r['name'] == n and r['opp'] == o]
            w = sum(r['win'] for r in rs); nh = [r for r in rs if r['near_hide']]; ns = [r for r in rs if not r['near_hide']]
            s = f"{o} {w}/{len(rs)} ({100 * w / len(rs):.0f}%)"
            if VARIANTS[n][1]:
                s += f" [side by hide {sum(r['win'] for r in nh)}/{len(nh)}, by safe zone {sum(r['win'] for r in ns)}/{len(ns)}]"
            out.append(s)
        print(' | '.join(out))
    other = collections.Counter((r['name'], r['result']) for r in rows if r['result'] not in ('hunter_wins_hit', 'evader_wins_extracted'))
    if other:
        print('other results:', dict(other))


if __name__ == '__main__':
    main()


# ---------------------------------------------------------------- pinwheel radius sweep (mixed Hunter searches)
FT = 0.3048
SWEEP_STYLES = ('guard', 'square', 'tour', 'shuffle', 'posts', 'spiral', 'zigzag', 'outside_in', 'blocks')


def pinwheel(r_m, off_m=2 * FT, mirror=False):
    """mirror=True: the 'cw' coin-flip layout (ccw reflected in the x axis)."""
    def f(rng, n):
        posts, _ = _random_field(rng, 0)
        out = []
        for k in range(4):
            a = k * math.pi / 2; c, s = math.cos(a), math.sin(a)
            x, y, yaw = r_m * c - off_m * s, r_m * s + off_m * c, a + math.pi / 2
            out.append((x, -y, -yaw, .4064, .2032) if mirror else (x, y, yaw, .4064, .2032))
        return posts, out
    return f


def sweep_points(style, rng, blocks=(), _orig=match2d.hunter_search_points):
    """Other teams' likely searches. zigzag = roomba-like lawnmower rows; outside_in = spiral from the edge in;
    blocks = knows the announced layout and looks behind each block first, then spirals."""
    if style == 'zigzag':
        rows = [-12 + 4 * i for i in range(7)]
        if rng.random() < .5: rows = rows[::-1]
        pts = []
        for i, y in enumerate(rows):
            xs = (-12., 12.) if i % 2 == 0 else (12., -12.)
            pts += [(xs[0], y), (xs[1], y)]
        return pts if rng.random() < .5 else [(y, x) for x, y in pts]
    if style == 'outside_in':
        pts, a0 = [], rng.uniform(0, 2 * math.pi)
        for i in range(16):
            r = 12. - 0.65 * i; a = a0 + i * math.pi / 2
            pts.append((r * math.cos(a), r * math.sin(a)))
        return pts + [(0., 0.)]
    if style == 'blocks':
        pts = [(b[0] * (1 + 1.5 / math.hypot(b[0], b[1])), b[1] * (1 + 1.5 / math.hypot(b[0], b[1]))) for b in blocks]
        return rng.sample(pts, len(pts)) + [(0., 0.)]
    return _orig(style, rng)


def sweep_one(args):
    seed, opp, lay, *rest = args
    extra = dict(rest[0]) if rest else {}           # Evader tunables
    match_kw = dict(rest[1]) if len(rest) > 1 else {}   # MatchConfig fields, e.g. hunter_spawn_yaw=None
    coin = match_kw.pop('coin_flip', False)          # referee coin flip: mirror the pinwheel on odd draws
    mirror = coin and random.Random(seed * 13 + 5).random() < .5
    face_hide = match_kw.pop('face_hide', False)     # we place our car at the origin facing its chosen hide
    if extra.get('hide_pick') == 'random':
        extra.setdefault('hide_seed', seed * 7919 + (opp == 'strong'))
    style = SWEEP_STYLES[seed % len(SWEEP_STYLES)]
    _, n_blocks = v6_layout(seed)
    make = _random_field if lay == 'random' else pinwheel(lay * FT, mirror=mirror)
    match2d.make_field = make
    blocks = make(random.Random(0), 4)[1] if lay != 'random' else []
    match2d.hunter_search_points = lambda st, rng: sweep_points(st, rng, blocks)
    if style == 'blocks' and lay == 'random':
        style = 'spiral'
    m = Match(opponent_config(opp, seed=seed, hunter_style=style, n_blocks=n_blocks, evader_scans=False,
                              evader_kwargs=evader_kwargs_for(opp, extra, PER), **match_kw))
    if face_hide:
        hx, hy = m.evader_sm.hide
        flip = math.pi if face_hide == 'away' else 0.   # 'away': the scan turn (180 deg) leaves us facing it
        m.evader.pose = (*m.evader.pose[:2], wrap(math.atan2(hy - m.evader.pose[1], hx - m.evader.pose[0]) + flip))
    m.run()
    hide = tuple(round(v, 2) for v in m.evader_sm.hide)
    return dict(seed=seed, opp=opp, lay=lay, hide=hide, mirror=mirror, style=SWEEP_STYLES[seed % len(SWEEP_STYLES)], result=m.result,
                win=m.result.startswith('evader_wins'))


def sweep(seeds=126, first=5000, radii_ft=('random', 18, 20, 22, 24), out=None, extra=None, match_kw=None):
    jobs = [(s, o, l, extra or {}, match_kw or {}) for l in radii_ft for o in ('typical', 'strong') for s in range(first, first + seeds)]
    with mp.Pool() as p:
        rows = p.map(sweep_one, jobs, chunksize=3)
    if out:
        json.dump(rows, open(out, 'w'))
    return rows
