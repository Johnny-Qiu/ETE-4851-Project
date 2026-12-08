"""Where is the Hunter relative to our car in the last 3 s before a hit? (v9 step 1 diagnostic, rear camera on.)
    python loss_geometry.py <match2d dir> <seeds>
Sectors from our heading: front (LiDAR, +-90 deg), rear (camera, 180 +- 36 deg), blind (between them)."""
import collections, json, math, multiprocessing as mp, os, random, sys
sys.path.insert(0, sys.argv[1])
import match2d, rules_experiments as R  # noqa: E402
from match2d import Match, opponent_config, RearCamConfig, wrap  # noqa: E402
from scorecard import evader_kwargs_for  # noqa: E402


def one(args):
    seed, opp = args
    mirror = random.Random(seed * 13 + 5).random() < .5
    match2d.make_field = R.pinwheel(20 * R.FT, mirror=mirror)
    blocks = match2d.make_field(random.Random(0), 4)[1]
    match2d.hunter_search_points = lambda st, rng: R.sweep_points(st, rng, blocks)
    style, n = R.SWEEP_STYLES[seed % len(R.SWEEP_STYLES)], 4
    extra = dict(hide_pick='random', hide_seed=seed * 7919 + (opp == 'strong'))
    m = Match(opponent_config(opp, seed=seed, hunter_style=style, n_blocks=n, evader_scans=False, hunter_spawn_yaw=None,
                              evader_kwargs=evader_kwargs_for(opp, extra, R.PER), rear_cam=RearCamConfig()))
    hx, hy = m.evader_sm.hide
    m.evader.pose = (0., 0., wrap(math.atan2(hy, hx) + math.pi))
    m.run()
    if m.result != 'hunter_wins_hit':
        return None
    last = [f for f in m.frames if f.hunter and m.t - f.t <= 3.]
    sect = collections.Counter()
    for f in last:
        e, h = f.evader, f.hunter
        rel = abs(wrap(math.atan2(h[1] - e[1], h[0] - e[0]) - e[2]))
        sect['front' if rel <= math.pi / 2 else 'rear' if rel >= math.pi - math.radians(36) else 'blind'] += 1
    flee = next((t for t, s in m.events if 'evader: HIDE -> FLEE' in s), None)
    return dict(seed=seed, opp=opp, sect=dict(sect), state=m.state['evader'], flee_t=flee, hit_t=m.t,
                fled=flee is not None)


if __name__ == '__main__':
    seeds = int(sys.argv[2])
    with mp.Pool() as p:
        rows = [r for r in p.map(one, [(s, o) for o in ('typical', 'strong') for s in range(5000, 5000 + seeds)]) if r]
    json.dump(rows, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'loss_geometry.json'), 'w'))
    print(f'{len(rows)} hits')
    print('evader state at the hit:', dict(collections.Counter(r['state'] for r in rows)))
    fled = [r for r in rows if r['fled']]
    print('hits after leaving the hide:', len(fled), ' still hiding:', len(rows) - len(fled))
    for name, rs in (('all hits', rows), ('after leaving', fled)):
        tot = collections.Counter()
        for r in rs:
            tot.update(r['sect'])
        n = sum(tot.values()) or 1
        print(f'{name}: Hunter sector in the last 3 s:', {k: f'{100 * v / n:.0f}%' for k, v in tot.items()})
    mostly_rear = [r for r in fled if r['sect'].get('rear', 0) + r['sect'].get('blind', 0) > sum(r['sect'].values()) / 2]
    print('after leaving, Hunter mostly behind / beside us (chase from behind):', len(mostly_rear))
