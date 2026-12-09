"""Paired sign test of two evader_bench --losses outputs over the same seeds (match2d 12 m LiDAR re-baseline).
evader_bench --compare cannot vary hunter_range for typical (rules_experiments.PER overrides it), so the variant is a
second run (--match hunter_range=12.) and the pairing is done here from the 'loss seed' lines.

    python pair.py base.txt variant.txt [seeds=126] [first=5000]
"""
import math
import re
import sys


def losses(path):
    out = {}
    for line in open(path, encoding='utf-8', errors='replace'):
        m = re.match(r'\s+loss seed (\d+) (\w+) (short|tall) \S+: (\S+)', line)
        if m:
            out[(int(m[1]), m[2], m[3])] = m[4]
    return out


def sign_p(a, b):
    n, k = a + b, min(a, b)
    if n == 0:
        return 1.
    return min(1., 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)


def main():
    base, var = losses(sys.argv[1]), losses(sys.argv[2])
    seeds = int(sys.argv[3]) if len(sys.argv) > 3 else 126
    first = int(sys.argv[4]) if len(sys.argv) > 4 else 5000
    groups = {}
    for s in range(first, first + seeds):
        for opp in ('typical', 'strong'):
            for h in ('short', 'tall'):
                k = (s, opp, h)
                w0, w1 = k not in base, k not in var
                for g in ('all', opp, f'{opp}/{h}'):
                    x = groups.setdefault(g, [0, 0, 0, 0, 0])
                    x[0] += w0; x[1] += w1; x[2] += w0 and not w1; x[3] += w1 and not w0; x[4] += 1
    for g, (w0, w1, a, b, n) in groups.items():
        print(f'  {g:15s} base {w0:3d}/{n}  variant {w1:3d}/{n}  only base {a:3d}  only variant {b:3d}  p = {sign_p(a, b):.3f}')


if __name__ == '__main__':
    main()
