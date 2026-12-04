import sys, numpy as np, collections
p = sys.argv[1]
d = open(p, 'rb').read()
n = int(np.frombuffer(d[80:84], np.uint32)[0])
rec = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
V = rec['v'].astype(float)
print('triangles', n)
P = V.reshape(-1, 3)
print('bbox min', P.min(0).round(3), 'max', P.max(0).round(3), 'size', (P.max(0) - P.min(0)).round(3))
a, b, c = V[:, 0], V[:, 1], V[:, 2]
cr = np.cross(b - a, c - a)
area = np.linalg.norm(cr, axis=1) / 2
N = cr / np.maximum(np.linalg.norm(cr, axis=1, keepdims=True), 1e-12)
vol = np.einsum('ij,ij->i', a, np.cross(b, c)).sum() / 6
cen = (a + b + c) / 3
print('area mm2', area.sum().round(1), 'volume mm3', round(vol, 1))
cm = (np.einsum('ij,ij->i', a, np.cross(b, c))[:, None] * (a + b + c)).sum(0) / 24 / vol
print('centroid', cm.round(2))
# planar faces: group by rounded normal + offset
groups = collections.defaultdict(float)
gpts = collections.defaultdict(list)
for i in range(n):
    nn = tuple(np.round(N[i], 2))
    off = round(float(N[i] @ cen[i]), 1)
    groups[(nn, off)] += area[i]
    gpts[(nn, off)].append(V[i])
print('\nLargest planar groups (normal, offset, area, extent):')
for k, A in sorted(groups.items(), key=lambda x: -x[1])[:30]:
    pts = np.concatenate(gpts[k])
    print(k[0], k[1], round(A, 1), pts.min(0).round(1), pts.max(0).round(1))
np.save(sys.argv[2], V)
