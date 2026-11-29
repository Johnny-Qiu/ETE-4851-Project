#!/usr/bin/env python3
"""Convert the field STL (binary, inches) into ROS map_server maps (PGM + YAML).

Writes two maps, origin at the field centre, STL x/y axes, metres:
  grass_games_lidar  objects taller than --min-height-in (LiDAR-visible: cinder blocks)
  grass_games_all    everything incl. ropes (reference for camera line detection)

Usage: python3 stl_to_map.py "Grass Games Map.stl" [--out DIR] [--res 0.05] [--min-height-in 1.0]
Standard library only.
"""
import argparse, math, struct
from pathlib import Path

IN = 0.0254


def load(path):
    d = Path(path).read_bytes()
    n = struct.unpack('<I', d[80:84])[0]
    if len(d) != 84 + 50 * n:
        raise SystemExit('Not a binary STL (or ASCII STL): size mismatch')
    return [[struct.unpack('<3f', d[96 + 50 * i + 12 * j:108 + 50 * i + 12 * j]) for j in range(3)] for i in range(n)]


def seg_dist(a, b, x, y):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / L))
    return math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)


def tri_dist(P, x, y):
    s = [(P[(k + 1) % 3][0] - P[k][0]) * (y - P[k][1]) - (P[(k + 1) % 3][1] - P[k][1]) * (x - P[k][0]) for k in range(3)]
    if all(v >= 0 for v in s) or all(v <= 0 for v in s):
        return 0.0
    return min(seg_dist(P[k], P[(k + 1) % 3], x, y) for k in range(3))


def raster(tris, W, ox, res, zmin):
    """Mark every cell whose centre is within res/2 of a horizontal face at height >= zmin (inches)."""
    g = bytearray(W * W)
    for t in tris:
        if not all(abs(p[2] - t[0][2]) < 1e-3 for p in t) or t[0][2] < zmin:
            continue
        P = [(p[0] * IN, p[1] * IN) for p in t]
        xs, ys = [p[0] for p in P], [p[1] for p in P]
        for r in range(int((min(ys) - ox) / res) - 1, int((max(ys) - ox) / res) + 2):
            for c in range(int((min(xs) - ox) / res) - 1, int((max(xs) - ox) / res) + 2):
                if 0 <= r < W and 0 <= c < W and not g[r * W + c]:
                    if tri_dist(P, ox + (c + .5) * res, ox + (r + .5) * res) <= res / 2:
                        g[r * W + c] = 1
    return g


def save(g, W, ox, res, out, name, note):
    with open(out / f'{name}.pgm', 'wb') as f:
        f.write(b'P5\n# %s\n%d %d\n255\n' % (note.encode(), W, W))
        for r in range(W - 1, -1, -1):  # PGM row 0 = top = +y
            f.write(bytes(0 if g[r * W + c] else 254 for c in range(W)))
    (out / f'{name}.yaml').write_text(
        f'image: {name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox:.4f}, {ox:.4f}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'{name}: {W}x{W} cells, {sum(g)} occupied')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('stl')
    ap.add_argument('--out', default=str(Path(__file__).parent))
    ap.add_argument('--res', type=float, default=0.05, help='metres per cell')
    ap.add_argument('--min-height-in', type=float, default=1.0, help='LiDAR map keeps faces at or above this height')
    a = ap.parse_args()
    tris = load(a.stl)
    half = max(abs(c) for t in tris for p in t for c in p[:2]) * IN
    W = int(math.ceil(2 * half / a.res)) + 2
    W += 1 - W % 2  # odd: field centre lines fall on a cell centre
    ox = -W * a.res / 2
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    print(f'field extent +/-{half / IN:.3f} in (+/-{half:.3f} m)')
    save(raster(tris, W, ox, a.res, a.min_height_in), W, ox, a.res, out, 'grass_games_lidar', 'cinder blocks (LiDAR-visible)')
    save(raster(tris, W, ox, a.res, 0.0), W, ox, a.res, out, 'grass_games_all', 'blocks + ropes (camera reference)')


if __name__ == '__main__':
    main()
