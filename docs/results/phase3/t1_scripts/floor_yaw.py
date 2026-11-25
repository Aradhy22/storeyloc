#!/usr/bin/env python3
"""Per-floor planar fit (yaw + xy shift) of map-frame keyframes (fused transforms) to ground truth: how wrong is each floor's placement. usage: floor_yaw.py <map_dir> <seq_dir>"""
import sys, numpy as np, yaml
from pathlib import Path
from scipy.spatial.transform import Rotation as Rot
mapd, seq = Path(sys.argv[1]), Path(sys.argv[2])
man = yaml.safe_load((mapd/'manifest.yaml').read_text()); gt = np.loadtxt(seq/'groundtruth.tum')
fz = {int(f['floor']): (float(f['theta']), np.array(f['t'], float)) for f in yaml.safe_load((mapd/'fused'/'floor_transforms.yaml').read_text())['floors']}
for f in man['floors']:
    k = np.loadtxt(mapd/f['dir']/'keyframes.csv', delimiter=',', skiprows=1, ndmin=2); th, t = fz[f['id']]; Rz = Rot.from_euler('z', th)
    P = np.array([Rz.apply(r[3:6])+t for r in k]); G = np.array([gt[np.argmin(abs(gt[:, 0]-r[1]*1e-9)), 1:4] for r in k])
    a = P[:, :2]-P[:, :2].mean(0); b = G[:, :2]-G[:, :2].mean(0)
    d = np.arctan2((a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]).sum(), (a*b).sum())
    c, s = np.cos(d), np.sin(d); R = np.array([[c, -s], [s, c]]); sh = G[:, :2].mean(0)-R@P[:, :2].mean(0)
    print(f"floor {f['id']}: n={len(k)} placement yaw error {np.degrees(d):6.2f} deg (rotate map->gt about origin), xy shift after rotation {np.round(sh,2)}, "
          f"rmse xy after own-fit {np.sqrt(((R@P[:, :2].T).T+sh-G[:, :2])**2).mean()*1:.3f}  (raw median xy err {np.median(np.hypot(*(P[:, :2]-G[:, :2]).T)):.2f} m)")
