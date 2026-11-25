#!/usr/bin/env python3
"""Done-check for a StrataSLAM map. usage: check_map.py <map_dir> <sim_seq_dir> [json_out]
Keyframes -> map frame with fused/floor_transforms.yaml (theta about z + t), matched to groundtruth.tum by stamp (<=0.02 s),
SE3 alignment without scale (evo umeyama, as `evo_ape -a` in eval_run.py), then ATE, per-floor median z error (aligned est z - GT z),
per-floor GT majority, and the transitions (type, delta_z vs the true floor-height multiple)."""
import sys, json, csv
from pathlib import Path
import numpy as np, yaml
from scipy.spatial.transform import Rotation as Rot
from evo.core import geometry
mapd, seq = Path(sys.argv[1]), Path(sys.argv[2])
man = yaml.safe_load((mapd/'manifest.yaml').read_text())
fz = {int(f['floor']): (float(f['theta']), np.array(f['t'], float)) for f in yaml.safe_load((mapd/'fused'/'floor_transforms.yaml').read_text())['floors']}
gt = np.loadtxt(seq/'groundtruth.tum')
fl = list(csv.DictReader(open(seq/'floors.csv'))); ft = np.array([float(r['t']) for r in fl]); ftrue = np.array([int(r['true_floor']) for r in fl])
E, G, F, T = [], [], [], []
for f in man['floors']:
    k = np.loadtxt(mapd/f['dir']/'keyframes.csv', delimiter=',', skiprows=1, ndmin=2)
    th, t = fz[f['id']]; Rz = Rot.from_euler('z', th)
    for r in k:
        ts = r[1]*1e-9; j = np.argmin(abs(gt[:, 0]-ts))
        if abs(gt[j, 0]-ts) > 0.02: continue
        E.append(Rz.apply(r[3:6])+t); G.append(gt[j, 1:4]); F.append(f['id']); T.append(ts)
E, G, F, T = map(np.array, (E, G, F, T))
R, t, _ = geometry.umeyama_alignment(E.T, G.T, with_scale=False)
A = (R@E.T).T+t
err = A-G; ate = float(np.sqrt((err**2).sum(1).mean()))
res = {'map': mapd.name, 'seq': seq.name, 'n_kf': int(len(E)), 'ATE_rmse_fused_m': round(ate, 4), 'floors': {}, 'transitions': []}
tf = np.array([ftrue[np.argmin(abs(ft-x))] for x in T])
for f in sorted(set(F)):
    m = F == f
    vals, cnt = np.unique(tf[m], return_counts=True)
    res['floors'][int(f)] = {'n': int(m.sum()), 'true_floor_majority': int(vals[np.argmax(cnt)]),
        'median_z_err_m': round(float(np.median(err[m, 2])), 4), 'mean_est_z_m': round(float(A[m, 2].mean()), 3), 'mean_gt_z_m': round(float(G[m, 2].mean()), 3),
        'median_xy_err_m': round(float(np.median(np.hypot(err[m,0],err[m,1]))), 3), 'rmse_3d_m': round(float(np.sqrt((err[m]**2).sum(1).mean())), 3)}
for tr in yaml.safe_load((mapd/'transitions.yaml').read_text())['transitions']:
    res['transitions'].append({'type': tr['type'], 'from': tr['from'], 'to': tr['to'], 'delta_z': round(tr['delta_z'], 3)})
# extra (informative): gravity-aligned 4-DoF alignment (yaw + translation), no tilt freedom
def align4(E, G):
    me, mg = E.mean(0), G.mean(0); a = E[:, :2]-me[:2]; b = G[:, :2]-mg[:2]
    th = np.arctan2((a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]).sum(), (a*b).sum()); c, s_ = np.cos(th), np.sin(th)
    R2 = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]]); return (R2@(E-me).T).T+mg
A4 = align4(E, G); e4 = A4-G
res['ATE_rmse_4dof_m'] = round(float(np.sqrt((e4**2).sum(1).mean())), 4)
res['ATE_rmse_xy_4dof_m'] = round(float(np.sqrt((e4[:, :2]**2).sum(1).mean())), 4)
for f in sorted(set(F)):
    res['floors'][int(f)]['median_z_err_4dof_m'] = round(float(np.median(e4[F == f, 2])), 4)
# raw, no alignment: the map frame is the world frame here (first floor-0 keyframe = rig start pose = world origin, yaw 0)
e0 = E-G
res['ATE_rmse_unaligned_m'] = round(float(np.sqrt((e0**2).sum(1).mean())), 4)
for f in sorted(set(F)):
    res['floors'][int(f)]['median_z_err_unaligned_m'] = round(float(np.median(e0[F == f, 2])), 4)
# transitions vs truth (floor-height multiples: 3.5 per storey)
print(json.dumps(res, indent=1))
if len(sys.argv) > 3: Path(sys.argv[3]).write_text(json.dumps(res, indent=1))
