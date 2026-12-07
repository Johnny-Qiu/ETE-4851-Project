"""Parse the Bambu G-code, then find the rotation that maps STL coords -> print coords."""
import numpy as np, re
G = 'g3mf/Metadata/plate_1.gcode'
x = y = z = 0.0; feat = ''; rel_e = False
pts = []; feats = []
num = re.compile(r'([XYZE])(-?\d*\.?\d+)')
for line in open(G):
    if line.startswith('; FEATURE:'): feat = line[10:].strip(); continue
    if line.startswith('M83'): rel_e = True
    if not (line.startswith('G1 ') or line.startswith('G0 ') or line.startswith('G2') or line.startswith('G3')): continue
    code = line.split(';')[0]
    d = dict((k, float(v)) for k, v in num.findall(code))
    nx, ny, nz = d.get('X', x), d.get('Y', y), d.get('Z', z)
    if d.get('E', 0) > 0 and feat in ('Outer wall', 'Inner wall', 'Sparse infill', 'Internal solid infill', 'Top surface',
                                     'Bottom surface', 'Gap infill', 'Floating vertical shell', 'Overhang wall', 'Bridge'):
        pts.append((nx, ny, nz)); feats.append(feat)
    x, y, z = nx, ny, nz
P = np.array(pts); feats = np.array(feats)
ow = P[feats == 'Outer wall']
print('extrusion pts', len(P), 'bbox', P.min(0).round(2), P.max(0).round(2), 'size', (P.max(0) - P.min(0)).round(2))
np.save('gpts.npy', P); np.save('gfeat.npy', feats)

V = np.load('tris.npy'); S = V.reshape(-1, 3)
# dense surface sample of STL
a, b, c = V[:, 0], V[:, 1], V[:, 2]
ar = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
rng = np.random.default_rng(0)
idx = rng.choice(len(V), 20000, p=ar / ar.sum())
r1, r2 = rng.random((2, 20000)); m = r1 + r2 > 1; r1[m], r2[m] = 1 - r1[m], 1 - r2[m]
samp = a[idx] + r1[:, None] * (b[idx] - a[idx]) + r2[:, None] * (c[idx] - a[idx])

def rot_to(u, t):
    u = u / np.linalg.norm(u); t = t / np.linalg.norm(t); v = np.cross(u, t); s = np.linalg.norm(v); cc = u @ t
    if s < 1e-9: return np.eye(3) if cc > 0 else np.diag([1, -1, -1.]) if abs(u[0]) < .9 else np.diag([-1, 1, -1.])
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 - cc) / s ** 2

gs = P.max(0) - P.min(0)
# candidate "down" normals: all distinct triangle normals with decent area
cr = np.cross(b - a, c - a); N = cr / np.linalg.norm(cr, axis=1, keepdims=True)
cands = {}
for nn, A in zip(np.round(N, 2), ar):
    cands[tuple(nn)] = cands.get(tuple(nn), 0) + A
cands = [np.array(k) for k, A in cands.items() if A > 20]
best = []
for nd in cands:
    R0 = rot_to(nd, np.array([0, 0, -1.]))
    for ang in np.radians(np.arange(0, 360, 1)):
        Rz = np.array([[np.cos(ang), -np.sin(ang), 0], [np.sin(ang), np.cos(ang), 0], [0, 0, 1]])
        R = Rz @ R0; Q = S @ R.T; sz = Q.max(0) - Q.min(0)
        best.append((np.abs(sz - gs).sum(), R))
best.sort(key=lambda t: t[0])
print('best bbox mismatches', [round(t[0], 2) for t in best[:5]])

# ICP on top few candidates (also try mirrored? no)
from numpy.linalg import svd
gsub = P[rng.choice(len(P), min(15000, len(P)), replace=False)]
def nn_dist(A, B):  # brute force in chunks, returns nearest B for each A
    out = np.empty(len(A), int); dd = np.empty(len(A))
    for i in range(0, len(A), 500):
        d = ((A[i:i + 500, None, :] - B[None]) ** 2).sum(-1); j = d.argmin(1); out[i:i + 500] = j; dd[i:i + 500] = d[np.arange(len(j)), j]
    return out, np.sqrt(dd)
results = []
seen = []
for err, R in best[:40]:
    if any(np.abs(R - R2).max() < 0.05 for R2 in seen): continue
    seen.append(R)
    Q = samp @ R.T; t = (P.min(0) + P.max(0)) / 2 - (Q.min(0) + Q.max(0)) / 2
    Rc, tc = R.copy(), t.copy()
    src = gsub[::3]
    for it in range(25):
        model = samp @ Rc.T + tc
        j, d = nn_dist(src, model)
        keep = d < np.percentile(d, 90)
        A = samp[j[keep]]; B = src[keep]
        ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, _, Vt = svd(H)
        D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); Rc = Vt.T @ D @ U.T; tc = cb - Rc @ ca
    j, d = nn_dist(src, samp @ Rc.T + tc)
    results.append((np.median(d), Rc, tc))
    print('cand bbox err', round(err, 2), '-> ICP median dist', round(np.median(d), 3))
    if len(seen) >= 6: break
results.sort(key=lambda r: r[0])
med, R, t = results[0]
print('BEST median dist', round(med, 3)); print('R=\n', R.round(4)); print('t=', t.round(3))
np.save('R_stl_to_print.npy', np.hstack([R, t[:, None]]))
print('print build direction (+Z) expressed in STL coords:', (R.T @ np.array([0, 0, 1.])).round(4))
