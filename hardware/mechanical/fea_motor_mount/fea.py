"""Voxel (hex8) linear-elastic FEA of the V5 motor mount, as printed (ASA, 3 walls, 15 % infill).
STL frame, mm, N, MPa. Extrusion: x[-20,0], z[-20.8,-0.8], along Y. +Z up."""
import numpy as np, scipy.sparse as sp, pyamg, time, sys, json
from scipy.ndimage import distance_transform_edt
h = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5
t0 = time.time()
V = np.load('tris.npy')

# ---------------- voxelize (grid planes on x=0, y=0, z=-0.8) ----------------
lo, hi = V.reshape(-1, 3).min(0), V.reshape(-1, 3).max(0)
org = np.array([np.floor(lo[0] / h) * h, np.floor(lo[1] / h) * h, -0.8 + np.floor((lo[2] + 0.8) / h) * h])
nx, ny, nz = (np.ceil((hi - org) / h) + 1).astype(int)
cx = org[0] + (np.arange(nx) + .5) * h + 1.3e-4
cy = org[1] + (np.arange(ny) + .5) * h + 2.7e-4
cz = org[2] + (np.arange(nz) + .5) * h
hits = [[] for _ in range(nx * ny)]
for tri in V:
    (x0, y0, _), (x1, y1, _), (x2, y2, _) = tri
    i0, i1 = np.searchsorted(cx, min(x0, x1, x2)), np.searchsorted(cx, max(x0, x1, x2))
    j0, j1 = np.searchsorted(cy, min(y0, y1, y2)), np.searchsorted(cy, max(y0, y1, y2))
    if i1 <= i0 or j1 <= j0: continue
    X, Y = np.meshgrid(cx[i0:i1], cy[j0:j1], indexing='ij')
    d = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
    if abs(d) < 1e-12: continue
    l0 = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / d
    l1 = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / d
    l2 = 1 - l0 - l1
    m = (l0 >= 0) & (l1 >= 0) & (l2 >= 0)
    Z = l0 * tri[0, 2] + l1 * tri[1, 2] + l2 * tri[2, 2]
    for a, b, zz in zip(*np.nonzero(m), Z[m]):
        hits[(i0 + a) + nx * (j0 + b)].append(zz)
solid = np.zeros((nx, ny, nz), bool)
for c, zs in enumerate(hits):
    if len(zs) < 2: continue
    zs = np.sort(zs)
    if len(zs) % 2: zs = zs[:-1]
    i, j = c % nx, c // nx
    for za, zb in zs.reshape(-1, 2):
        solid[i, j, (cz > za) & (cz < zb)] = True
nel = solid.sum()
print(f'h={h} grid {nx}x{ny}x{nz}, solid voxels {nel}, volume {nel*h**3:.0f} mm3 (STL 17267)')

# ---------------- infill vs wall ----------------
depth = distance_transform_edt(np.pad(solid, 1))[1:-1, 1:-1, 1:-1] * h   # centre-to-outside distance
WALL = 1.3                       # 3 walls ~1.3 mm; top/bottom shells 0.6-1.0 mm
E0, nu, Einf_frac, rho_inf = 2200.0, 0.35, 0.05, 0.15
wall = solid & (depth <= WALL + h / 2)
el_ijk = np.argwhere(solid)
Escale = np.where(wall[solid], 1.0, Einf_frac)
mass = (wall.sum() + rho_inf * (solid & ~wall).sum()) * h ** 3 * 1.04e-3
print(f'wall voxels {wall.sum()}, infill voxels {(solid&~wall).sum()}, model mass {mass:.1f} g (slicer: 10.81 g)')

# ---------------- mesh ----------------
corners = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
gid = lambda ijk: ijk[..., 0] + (nx + 1) * (ijk[..., 1] + (ny + 1) * ijk[..., 2])
en_full = gid(el_ijk[:, None, :] + corners[None])
used, en = np.unique(en_full, return_inverse=True); en = en.reshape(-1, 8)
nn = len(used)
nijk = np.stack([used % (nx + 1), (used // (nx + 1)) % (ny + 1), used // ((nx + 1) * (ny + 1))], 1)
XYZ = org + nijk * h
print(f'nodes {nn}, dof {3*nn}')

# hex8 stiffness, unit E
def hex_ke(h, nu):
    lam, mu = nu / ((1 + nu) * (1 - 2 * nu)), 1 / (2 * (1 + nu))
    D = np.zeros((6, 6)); D[:3, :3] = lam; D[np.arange(3), np.arange(3)] += 2 * mu; D[3:, 3:] = np.eye(3) * mu
    s = np.array([-1, 1]) / np.sqrt(3); xi = corners * 2 - 1
    Ke = np.zeros((24, 24))
    def Bmat(g):
        dN = np.stack([xi[:, k] * np.prod([1 + xi[:, m] * g[m] for m in range(3) if m != k], 0) for k in range(3)], 1) / 8 * (2 / h)
        B = np.zeros((6, 24))
        for a in range(8):
            dx, dy, dz = dN[a]; c = 3 * a
            B[0, c], B[1, c + 1], B[2, c + 2] = dx, dy, dz
            B[3, c], B[3, c + 1] = dy, dx; B[4, c + 1], B[4, c + 2] = dz, dy; B[5, c], B[5, c + 2] = dz, dx
        return B
    for a in s:
        for b in s:
            for c in s:
                B = Bmat((a, b, c)); Ke += B.T @ D @ B * (h / 2) ** 3
    return Ke, D, Bmat((0, 0, 0))
Ke, D, B0 = hex_ke(h, nu)
edof = (3 * en[:, :, None] + np.arange(3)).reshape(-1, 24)
K = sp.csr_matrix((3 * nn, 3 * nn))
for c0 in range(0, len(edof), 20000):
    e = edof[c0:c0 + 20000]
    data = (Escale[c0:c0 + 20000, None, None] * E0 * Ke[None]).ravel()
    K = K + sp.coo_matrix((data, (np.repeat(e, 24, 1).ravel(), np.tile(e, (1, 24)).ravel())), shape=K.shape).tocsr()
print(f'assembled K nnz {K.nnz}  ({time.time()-t0:.0f}s)')

# ---------------- supports ----------------
tol = 1e-6
x, y, z = XYZ.T
onbot = (np.abs(z + 0.8) < tol) & (x <= tol) & (x >= -20 - tol)      # sits on extrusion top
onside = (np.abs(x) < tol) & (z <= -0.8 + tol) & (z >= -20.8 - tol)  # against extrusion side
# a node is on the contact face only if it belongs to a voxel on the solid side
bot_el = np.zeros(nn, bool); side_el = np.zeros(nn, bool)
ijk = el_ijk
isbotlayer = np.isclose(org[2] + ijk[:, 2] * h, -0.8)
bot_el[np.unique(en[isbotlayer][:, :4])] = True
issidelayer = np.isclose(org[0] + ijk[:, 0] * h, 0.0)
side_el[np.unique(en[issidelayer][:, [0, 3, 4, 7]])] = True
onbot &= bot_el; onside &= side_el
bolts = {'top A': ((-9.66, -25.19), 'z'), 'top B': ((-10.0, 9.0), 'z'), 'side': ((11.07, -10.8), 'x')}
clamp = np.zeros(nn, bool)
for name, ((p, q), ax) in bolts.items():
    r = np.hypot(x - p, y - q) if ax == 'z' else np.hypot(y - p, z - q)
    clamp |= ((onbot if ax == 'z' else onside) & (r <= 5.0))   # washer / T-nut footprint, bolt clamp + friction
print('contact nodes bottom', onbot.sum(), 'side', onside.sum(), 'bolt clamp nodes', clamp.sum())

# ---------------- motor load zone (6 screw holes, RBE3) ----------------
c15, s15 = np.cos(np.radians(15)), np.sin(np.radians(15))
n_ax = np.array([-s15, c15, 0.]); u_ax = np.array([c15, s15, 0.]); ez = np.array([0, 0, 1.])
Cface = 18.3 * u_ax + 18.5 * ez + 2.0 * n_ax           # bolt-circle centre on motor-side face
holes = [(10.55, 5.08), (10.55, 31.92), (2.80, 18.5), (26.07, 5.05), (26.07, 31.95), (33.80, 18.5)]
loadn = np.zeros(nn, bool)
pn = XYZ @ n_ax
for (hu, hv) in holes:
    cpt = hu * u_ax + hv * ez
    rr = np.linalg.norm((XYZ - cpt) - np.outer((XYZ - cpt) @ n_ax, n_ax), axis=1)
    loadn |= (rr <= 3.3) & (pn >= -0.3) & (pn <= 2.3)
print('load-zone nodes', loadn.sum())
L = np.nonzero(loadn)[0]; rc = XYZ[L].mean(0); R_ = XYZ[L] - rc
J = (R_ ** 2).sum() * np.eye(3) - R_.T @ R_
def rbe3(F, M_about_c):
    w = np.linalg.solve(J, M_about_c)
    f = np.zeros(3 * nn); fl = F / len(L) + np.cross(w, R_)
    f[(3 * L[:, None] + np.arange(3)).ravel()] = fl.ravel(); return f

# ---------------- loads ----------------
m_motor, g, shock_g = 0.19, 9.81, 10.0
T = 2450.0                                   # N*mm, gearbox instantaneous limit (stall ~2350)
Pcg = Cface + 30.0 * n_ax
Fsh = np.array([0, 0, -m_motor * g * shock_g])
cases = {
    'A+ stall torque +2.45 N*m': (np.zeros(3), T * n_ax),
    'A- stall torque -2.45 N*m': (np.zeros(3), -T * n_ax),
    'B  10 g bump (motor 0.19 kg)': (Fsh, np.cross(Pcg - Cface, Fsh)),
    'C+ stall + bump': (Fsh, T * n_ax + np.cross(Pcg - Cface, Fsh)),
    'C- stall + bump': (Fsh, -T * n_ax + np.cross(Pcg - Cface, Fsh)),
}
# loads given about Cface -> move moment to rbe3 centroid c
def load_vec(F, Mface): return rbe3(F, Mface + np.cross(Cface - rc, F))

# rigid body modes for AMG
def rbm(pts):
    Bm = np.zeros((3 * len(pts), 6)); p = pts - pts.mean(0)
    for k in range(3): Bm[k::3, k] = 1
    Bm[0::3, 3], Bm[1::3, 3] = -p[:, 1], p[:, 0]
    Bm[1::3, 4], Bm[2::3, 4] = -p[:, 2], p[:, 1]
    Bm[0::3, 5], Bm[2::3, 5] = p[:, 2], -p[:, 0]
    return Bm
Brbm = rbm(XYZ)

def solve(f):
    active_b = onbot & ~clamp; active_s = onside & ~clamp
    for it in range(15):
        fixed = np.zeros(3 * nn, bool)
        fixed[(3 * np.nonzero(clamp)[0][:, None] + np.arange(3)).ravel()] = True
        fixed[3 * np.nonzero(active_b)[0] + 2] = True
        fixed[3 * np.nonzero(active_s)[0] + 0] = True
        fr = ~fixed
        A = K[fr][:, fr].tocsr()
        ml = pyamg.smoothed_aggregation_solver(A, B=Brbm[fr], max_coarse=500)
        u = np.zeros(3 * nn)
        res = []
        u[fr] = ml.solve(f[fr], tol=1e-9, accel='cg', maxiter=400, residuals=res)
        Rf = K @ u - f
        # release tensile contact, re-engage penetrating
        nb = onbot & ~clamp; ns = onside & ~clamp
        new_b = nb & np.where(active_b, Rf[2::3] > 0, u[2::3] < 0)
        new_s = ns & np.where(active_s, Rf[0::3] > 0, u[0::3] < 0)
        changed = (new_b != active_b).sum() + (new_s != active_s).sum()
        active_b, active_s = new_b, new_s
        if changed == 0: break
    return u, Rf, it, len(res), active_b.sum() + active_s.sum()

b_dir = np.array([-0.0007, 0.6827, -0.7307]); b_dir /= np.linalg.norm(b_dir)   # print build direction (layer normal)
Bc = B0
def stresses(u):
    ue = u[edof]
    eps = ue @ Bc.T                       # (nel,6) engineering strains
    sig = (eps @ D.T) * (Escale * E0)[:, None]
    sx, sy, sz, txy, tyz, txz = sig.T
    vm = np.sqrt(0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2) + 3 * (txy ** 2 + tyz ** 2 + txz ** 2))
    S = np.stack([np.stack([sx, txy, txz], -1), np.stack([txy, sy, tyz], -1), np.stack([txz, tyz, sz], -1)], 1)
    sb = np.einsum('i,nij,j->n', b_dir, S, b_dir)          # normal stress across layer lines
    p1 = np.linalg.eigvalsh(S)[:, -1]                         # max principal
    return vm, sb, p1

ctr = org + (el_ijk + .5) * h
out = {}
wmask = wall[solid]
for name, (F, M) in cases.items():
    f = load_vec(F, M)
    u, Rf, its, cg_its, nact = solve(f)
    vm, sb, p1 = stresses(u)
    # rigid motion of the load zone -> deflection at motor CG
    UL = u.reshape(-1, 3)[L]; A_ = np.zeros((3 * len(L), 6)); A_[0::3, 0] = A_[1::3, 1] = A_[2::3, 2] = 1
    for k, rr in enumerate(R_):
        A_[3 * k:3 * k + 3, 3:] = -np.array([[0, -rr[2], rr[1]], [rr[2], 0, -rr[0]], [-rr[1], rr[0], 0]])
    sol = np.linalg.lstsq(A_, UL.ravel(), rcond=None)[0]; tr, th = sol[:3], sol[3:]
    dcg = tr + np.cross(th, Pcg - rc)
    reac = Rf.reshape(-1, 3)
    def top(v, q=99.5):
        vv = v[wmask]; return float(np.percentile(vv, q)), float(vv.max()), ctr[wmask][vv.argmax()].round(1).tolist()
    out[name] = dict(contact_iters=its + 1, cg_iters=cg_its, contact_nodes=int(nact),
                     vm_p995=top(vm)[0], vm_max=top(vm)[1], vm_max_at=top(vm)[2],
                     layer_tension_p995=top(sb)[0], layer_tension_max=top(sb)[1], layer_tension_at=top(sb)[2],
                     p1_max=top(p1)[1], max_disp=float(np.abs(u.reshape(-1, 3)).max()),
                     cg_deflection_mm=float(np.linalg.norm(dcg)), flange_tilt_deg=float(np.degrees(np.linalg.norm(th))),
                     reaction_sum=reac.sum(0).round(2).tolist())
    np.save(f'res_{name[:2].strip()}.npy', np.stack([vm, sb, p1], 1))
    print(f'\n[{name}]  ({time.time()-t0:.0f}s)'); [print(f'  {k}: {v}') for k, v in out[name].items()]
np.savez('mesh.npz', el_ijk=el_ijk, org=org, h=h, wall=wmask, solid_shape=solid.shape)
json.dump(out, open(f'fea_results_h{h}.json', 'w'), indent=1)
