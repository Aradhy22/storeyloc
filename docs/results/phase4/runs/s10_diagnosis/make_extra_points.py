#!/usr/bin/env python3
"""Oracle map completion for the diagnosis: points of room N0 (floor 2) taken from DEV scans (default s09; GT pose used only to place them), in the floor-2 frame.
usage: make_extra_points.py <scans.bin> <poses.csv> <out.bin> [--floor 2] [--region x0,x1,y0,y1 (world)] [--voxel 0.1]"""
import argparse, csv, struct, sys, numpy as np
sys.path.insert(0, '.')
from load_gt import Tw
ap = argparse.ArgumentParser(); ap.add_argument('scans'); ap.add_argument('poses'); ap.add_argument('out')
ap.add_argument('--floor', type=int, default=2); ap.add_argument('--region', default='-12.5,-7.6,0.9,4.5'); ap.add_argument('--voxel', type=float, default=0.1)
ap.add_argument('--tspan', default='', help='comma list lo,hi[,lo,hi...] of sim stamps to use (default all)')
ap.add_argument('--near', default='-12.5,-7.0,0.8,4.5', help='world region the robot must be in for a scan to be used')
a = ap.parse_args()
spans = [float(v) for v in a.tspan.split(',')] if a.tspan else []
spans = list(zip(spans[0::2], spans[1::2]))
reg = [float(v) for v in a.region.split(',')]; near = [float(v) for v in a.near.split(',')]
P = {int(r['idx']): r for r in csv.DictReader(open(a.poses))}
T = Tw[a.floor]; Ti = np.linalg.inv(T)
f = open(a.scans, 'rb'); n = struct.unpack('<i', f.read(4))[0]
keep = []; used = 0
for i in range(n):
    t, m = struct.unpack('<di', f.read(12)); pts = np.frombuffer(f.read(12 * m), dtype=np.float32).reshape(-1, 3).astype(np.float64)
    r = P[i]
    if spans and not any(lo <= t <= hi for lo, hi in spans): continue
    if int(r['floor']) != a.floor or int(r['in_transition']): continue
    x, y, z, yaw = float(r['x']), float(r['y']), float(r['z']), float(r['yaw'])
    w = T @ np.array([x, y, 0, 1.0])
    if not (near[0] <= w[0] <= near[1] and near[2] <= w[1] <= near[3]): continue
    c, s = np.cos(yaw), np.sin(yaw)
    b = pts + np.array([0, 0, 0.3])
    F = np.column_stack([x + c * b[:, 0] - s * b[:, 1], y + s * b[:, 0] + c * b[:, 1], z + b[:, 2]])
    W = (T[:3, :3] @ F.T).T + T[:3, 3]
    m_ = (W[:, 0] >= reg[0]) & (W[:, 0] <= reg[1]) & (W[:, 1] >= reg[2]) & (W[:, 1] <= reg[3])
    keep.append(F[m_]); used += 1
K = np.vstack(keep) if keep else np.zeros((0, 3))
q = np.floor(K / a.voxel).astype(np.int64)
_, ui = np.unique(q, axis=0, return_index=True)
K = K[ui].astype(np.float32)
K.tofile(a.out)
print('%s: %d scans used, %d points (voxel %.2f) written' % (a.scans, used, len(K), a.voxel))
