#!/usr/bin/env python3
"""Rebuild a floor cloud from clouds/<id>.pcd (base frame) with keyframes.csv poses (floor frame), voxel 0.1, and compare
with floor_cloud.pcd (voxel 0.1) by nearest neighbour. usage: rebuild_cloud_check.py <map_dir> <floor_dir>"""
import sys, numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[4] / 'src/storeyloc_localization/scripts'))
from register_map import read_pcd
d = Path(sys.argv[1])/sys.argv[2]
k = np.loadtxt(d/'keyframes.csv', delimiter=',', skiprows=1, ndmin=2)
P = []
for r in k:
    p, _ = read_pcd(str(d/'clouds'/f'{int(r[0])}.pcd')); p = p[:, :3]
    P.append(p@R.from_quat(r[6:10]).as_matrix().T+r[3:6])
P = np.vstack(P)
def vox(p, l=0.1):
    _, i = np.unique(np.floor(p/l).astype(np.int64), axis=0, return_index=True); return p[i]
Rb = vox(P); F, _ = read_pcd(str(d/'floor_cloud.pcd')); F = F[:, :3]
Fv = vox(F)
st = lambda x: dict(median=round(float(np.median(x)), 4), p95=round(float(np.percentile(x, 95)), 4), p99=round(float(np.percentile(x, 99)), 4), max=round(float(x.max()), 4), frac_gt_0p1=round(float((x > 0.1).mean()), 4))
print(sys.argv[2], 'rebuilt raw', len(P), 'vox', len(Rb), '| floor_cloud raw', len(F), 'vox', len(Fv))
print(' rebuilt->floor_cloud', st(cKDTree(F).query(Rb)[0]))
print(' floor_cloud->rebuilt', st(cKDTree(Rb).query(F)[0]))
