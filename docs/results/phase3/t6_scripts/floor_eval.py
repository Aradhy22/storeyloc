#!/usr/bin/env python3
"""Per-floor registration + map quality for a StrataSLAM map. usage: floor_eval.py <map_dir> <seq_dir> <prefix> <oracle_prefix> [out.json]  (t6 copy: only keyframes kept by the map-server connectivity filter,
bridge edges ignored, island < 20 keyframes dropped; <prefix>_floor{k}_floorframe.pcd must come from export_floor_pcd with the same filter)
Per floor k: umeyama SE3 fit of floor-k keyframes (floor frame) to GT (interpolated at kf times) -> T_world_floor_k;
floor-frame cloud <prefix>_floor{k}_floorframe.pcd -> <prefix>_floor{k}_world.pcd; compare with <prefix>_oracle_floor{k}.pcd.
Also compares the fit with the fused placement (mapped to world by the all-floor fused-keyframe fit)."""
import sys, json
from pathlib import Path
import numpy as np, yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[4] / 'src/storeyloc_localization/scripts'))
from register_map import read_pcd, write_pcd, T4
from evo.core import geometry
mapd, seq, pre, opre = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3], sys.argv[4]
MINC = 20
gt = np.loadtxt(seq/'groundtruth.tum')
man = yaml.safe_load((mapd/'manifest.yaml').read_text())
fz = {int(f['floor']): T4(R.from_euler('z', f['theta']).as_matrix(), f['t']) for f in yaml.safe_load((mapd/'fused'/'floor_transforms.yaml').read_text())['floors']}
def fit(P, g):
    Rm, t, _ = geometry.umeyama_alignment(P.T, g.T, with_scale=False); return T4(Rm, t)
def app(T, P): return P@T[:3, :3].T+T[:3, 3]
def kept_mask(d, ids):
    # connected components over odometry+loop edges (as StrataMap::load): keep the largest, drop others < MINC
    par = {int(i): int(i) for i in ids}
    def f(a):
        while par[a] != a: par[a] = par[par[a]]; a = par[a]
        return a
    for ln in (d/'edges.csv').read_text().splitlines()[1:]:
        c = ln.split(',')
        if c[0] in ('odometry', 'loop') and int(c[1]) in par and int(c[2]) in par: par[f(int(c[1]))] = f(int(c[2]))
    root = np.array([f(int(i)) for i in ids]); u, cnt = np.unique(root, return_counts=True)
    big = u[np.argmax(cnt)]; sz = dict(zip(u, cnt))
    return np.array([r == big or sz[r] >= MINC for r in root])
KF = {}; NDROP = {}
for f in man['floors']:
    k = np.loadtxt(mapd/f['dir']/'keyframes.csv', delimiter=',', skiprows=1, ndmin=2)
    m = kept_mask(mapd/f['dir'], k[:, 0]); NDROP[f['id']] = int((~m).sum()); k = k[m]
    t = k[:, 1]*1e-9; ok = (t >= gt[0, 0]) & (t <= gt[-1, 0]); k, t = k[ok], t[ok]
    g = np.array([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2, 3)]).T
    KF[f['id']] = (k[:, 3:6], g)
# map->world from all fused keyframes
Pm = np.vstack([app(fz[i], KF[i][0]) for i in KF]); Gm = np.vstack([KF[i][1] for i in KF]); Twm = fit(Pm, Gm)
def plane(p):
    z = p[:, 2]; h, e = np.histogram(z, bins=np.arange(z.min(), z.max()+0.05, 0.05))
    lvl = e[np.argmax(h >= 0.25*h.max())]  # lowest dense level
    s = p[(z > lvl-0.15) & (z < lvl+0.3-0.15+0.0)]
    s = p[np.abs(z-(lvl+0.025)) < 0.3]
    c = s.mean(0); u, sv, vt = np.linalg.svd(s-c, full_matrices=False); n = vt[2]*np.sign(vt[2][2])
    res = (s-c)@n
    return dict(n_pts=int(len(s)), level_z=round(float(lvl), 3), tilt_deg=round(float(np.degrees(np.arccos(n[2]))), 3),
                z_std_m=round(float(s[:, 2].std()), 4), plane_resid_std_m=round(float(res.std()), 4), z_p5_p95_m=[round(float(x), 3) for x in np.percentile(s[:, 2], [5, 95])])
out = {}
for k in sorted(KF):
    P, g = KF[k]; T = fit(P, g); e = app(T, P)-g
    D = np.linalg.inv(Twm@fz[k])@T  # fit vs fused placement (both T_world_floor)
    Dw = T@np.linalg.inv(Twm@fz[k])
    r = dict(n_kf=len(P), n_dropped=NDROP[k], fit_resid_rmse_m=round(float(np.sqrt((e**2).sum(1).mean())), 4), resid_rmse_xy_m=round(float(np.sqrt((e[:, :2]**2).sum(1).mean())), 4),
             resid_z_median_m=round(float(np.median(e[:, 2])), 4), resid_z_rmse_m=round(float(np.sqrt((e[:, 2]**2).mean())), 4),
             T_world_floor=T.tolist(), fit_yaw_deg=round(float(np.degrees(R.from_matrix(T[:3, :3]).as_euler('zyx')[0])), 3),
             fit_tiltroll_deg=[round(float(x), 3) for x in np.degrees(R.from_matrix(T[:3, :3]).as_euler('zyx')[1:])],
             fused_in_world_t=(Twm@fz[k])[:3, 3].round(3).tolist())
    r['diff_fit_vs_fused_trans_m'] = round(float(np.linalg.norm(Dw[:3, 3])), 4); r['diff_xyz_m'] = Dw[:3, 3].round(4).tolist()
    r['diff_fit_vs_fused_yaw_deg'] = round(float(np.degrees(R.from_matrix(Dw[:3, :3]).as_euler('zyx')[0])), 3)
    r['diff_fit_vs_fused_rot_deg'] = round(float(np.degrees(np.linalg.norm(R.from_matrix(Dw[:3, :3]).as_rotvec()))), 3)
    np.savetxt(f'{pre}_floor{k}_T_world_floor.txt', T, fmt='%.9f')
    pts, h = read_pcd(f'{pre}_floor{k}_floorframe.pcd'); w = pts.copy(); w[:, :3] = app(T, pts[:, :3]); write_pcd(f'{pre}_floor{k}_world.pcd', w, h)
    ora, _ = read_pcd(f'{opre}_oracle_floor{k}.pcd')
    d = cKDTree(ora[:, :3]).query(w[:, :3])[0]; d2 = cKDTree(w[:, :3]).query(ora[:, :3])[0]
    c = (w[:, 0] >= 3) & (w[:, 0] <= 19) & (abs(w[:, 1]) < 1.5)
    st = lambda x: dict(n=int(len(x)), median_m=round(float(np.median(x)), 4), p95_m=round(float(np.percentile(x, 95)), 4), p99_m=round(float(np.percentile(x, 99)), 4))
    r['map_to_oracle'] = {'all': st(d), 'corridor': st(d[c]), 'rest': st(d[~c])}
    r['oracle_to_map_all'] = st(d2)
    r['plane_map'] = plane(w[:, :3]); r['plane_oracle'] = plane(ora[:, :3])
    out[k] = r
    print(k, json.dumps({a: b for a, b in r.items() if a != 'T_world_floor'}, indent=1))
if len(sys.argv) > 5: Path(sys.argv[5]).write_text(json.dumps(out, indent=1))
