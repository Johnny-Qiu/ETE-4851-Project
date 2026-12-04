"""Run many Event 3 head-to-head matches and report outcomes (the tuning loop).

    python simulation/match2d/batch.py --seeds 100
    python simulation/match2d/batch.py --seeds 100 --blocks 0 --json out.json
    python simulation/match2d/batch.py --seeds 100 --evader hide_offset=1.0 --evader hide_pick=farthest
"""
import argparse
import ast
import collections
import json
import statistics
import time

from match2d import Match, MatchConfig


def run(seeds, blocks, evader_kwargs=None, first_seed=0):
    rows = []
    for seed in range(first_seed, first_seed + seeds):
        m = Match(MatchConfig(seed=seed, n_blocks=blocks, evader_kwargs=evader_kwargs or {}))
        result = m.run()
        rows.append({'seed': seed, 'result': result, 't_end': round(m.t, 2), 'shots': len(m.shots),
                     'contacts': m.contacts, 'hide': [round(v, 2) for v in m.evader_sm.hide],
                     'evader_deployed': any('DEPLOY -> HIDE' in e for _, e in m.events)})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=50)
    ap.add_argument('--blocks', type=int, default=3)
    ap.add_argument('--first-seed', type=int, default=0)
    ap.add_argument('--evader', action='append', default=[], metavar='KEY=VALUE',
                    help='Evader(...) tunable, repeatable; value parsed as a Python literal or kept as text')
    ap.add_argument('--json')
    a = ap.parse_args()
    t0 = time.time()
    kw = {}
    for item in a.evader:
        k, v = item.split('=', 1)
        try:
            kw[k] = ast.literal_eval(v)
        except (ValueError, SyntaxError):
            kw[k] = v
    rows = run(a.seeds, a.blocks, kw, a.first_seed)
    counts = collections.Counter(r['result'] for r in rows)
    print(f'{a.seeds} matches, {a.blocks} blocks, {time.time() - t0:.1f} s wall')
    for k, n in counts.most_common():
        print(f'  {k:28s} {n:4d}  {100 * n / len(rows):5.1f} %')
    hunter = sum(n for k, n in counts.items() if k.startswith('hunter_wins') or k == 'evader_out_of_bounds')
    print(f'Hunter wins {100 * hunter / len(rows):.0f} %, Evader wins {100 - 100 * hunter / len(rows):.0f} %')
    print(f'evader deployed in time {sum(r["evader_deployed"] for r in rows)}/{len(rows)}, '
          f'mean shots {statistics.mean(r["shots"] for r in rows):.2f}, '
          f'matches with contact {sum(r["contacts"] > 0 for r in rows)}')
    if a.json:
        json.dump(rows, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
