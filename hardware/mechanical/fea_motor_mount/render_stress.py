"""Render surface voxel faces coloured by stress. usage: python render_stress.py <case tag> <out.png>"""
import numpy as np, cv2, sys
tag, outp = sys.argv[1], sys.argv[2]
m = np.load('mesh.npz'); el, org, h = m['el_ijk'], m['org'], float(m['h']); wall = m['wall']
res = np.load(f'res_{tag}.npy')               # vm, layer-normal, p1
shape = tuple(m['solid_shape']); grid = -np.ones(shape, int); grid[tuple(el.T)] = np.arange(len(el))
S = 560
dirs = [(np.array([1, 0, 0]), [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)]), (np.array([-1, 0, 0]), [(0, 0, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1)]),
        (np.array([0, 1, 0]), [(0, 1, 0), (1, 1, 0), (1, 1, 1), (0, 1, 1)]), (np.array([0, -1, 0]), [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]),
        (np.array([0, 0, 1]), [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]), (np.array([0, 0, -1]), [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)])]
faces = []; fvals = []; fn = []
for nrm, quad in dirs:
    nb = el + nrm
    inside = np.all((nb >= 0) & (nb < np.array(shape)), 1)
    occ = np.zeros(len(el), bool); occ[inside] = grid[tuple(nb[inside].T)] >= 0
    sel = np.nonzero(~occ)[0]
    faces.append((el[sel][:, None, :] + np.array(quad)[None]) * h + org); fvals.append(sel); fn.append(np.repeat(nrm[None], len(sel), 0))
F = np.concatenate(faces); idx = np.concatenate(fvals); N = np.concatenate(fn).astype(float)

def colormap(v, vmax, diverging):
    if diverging:  # blue (compression) - white - red (tension across layers)
        t = np.clip(v / vmax, -1, 1)
        r = np.where(t > 0, 255, 255 * (1 + t)); g = 255 * (1 - np.abs(t)); b = np.where(t < 0, 255, 255 * (1 - t))
        return np.stack([b, g, r], 1)
    t = np.clip(v / vmax, 0, 1)
    cm = cv2.applyColorMap((t * 255).astype(np.uint8)[:, None], cv2.COLORMAP_TURBO)[:, 0]
    return cm.astype(float)

def view(el_, az, vals, vmax, diverging, title):
    e, a = np.radians(el_), np.radians(az)
    f = -np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    rgt = np.cross(f, [0, 0, 1.]); rgt /= np.linalg.norm(rgt); u = np.cross(rgt, f)
    P = F.reshape(-1, 3); c = (P.min(0) + P.max(0)) / 2; R = np.linalg.norm(P.max(0) - P.min(0)) / 2
    vis = (N @ f) < 0
    FF, VV, NN = F[vis], vals[idx[vis]], N[vis]
    col = colormap(VV, vmax, diverging) * (0.55 + 0.45 * (-(NN @ f)))[:, None]
    depth = ((FF.mean(1) - c) @ f)
    img = np.full((S, S, 3), 255, np.uint8)
    for k in np.argsort(-depth):
        q = FF[k] - c
        pts = np.stack([S / 2 + q @ rgt / R * S * .46, S / 2 - q @ u / R * S * .46], 1).astype(np.int32)
        cv2.fillConvexPoly(img, pts, tuple(int(x) for x in col[k]))
    cv2.putText(img, title, (8, 20), 0, .5, (0, 0, 0), 1)
    return img

def bar(vmax, diverging, label):
    img = np.full((60, S * 2, 3), 255, np.uint8)
    v = np.linspace(-vmax if diverging else 0, vmax, 400)
    c = colormap(v, vmax, diverging).astype(np.uint8)
    for i in range(400): cv2.line(img, (S - 200 + i, 10), (S - 200 + i, 30), tuple(int(x) for x in c[i]), 1)
    cv2.putText(img, f'{-vmax if diverging else 0:.0f}', (S - 225, 48), 0, .45, (0, 0, 0), 1)
    cv2.putText(img, f'{vmax:.0f} MPa', (S + 185, 48), 0, .45, (0, 0, 0), 1)
    cv2.putText(img, label, (10, 25), 0, .5, (0, 0, 0), 1)
    return img

vm, sb = res[:, 0], res[:, 1]
vm_max = float(sys.argv[3]) if len(sys.argv) > 3 else 15.0
sb_max = float(sys.argv[4]) if len(sys.argv) > 4 else 8.0
rows = [np.hstack([view(30, 120, vm, vm_max, False, 'von Mises, motor side'), view(30, -60, vm, vm_max, False, 'von Mises, shaft side')]),
        bar(vm_max, False, 'von Mises (MPa)'),
        np.hstack([view(30, 120, sb, sb_max, True, 'across-layer stress, motor side'), view(30, -60, sb, sb_max, True, 'across-layer stress, shaft side')]),
        bar(sb_max, True, 'red = pulling layers apart')]
cv2.imwrite(outp, np.vstack(rows))
