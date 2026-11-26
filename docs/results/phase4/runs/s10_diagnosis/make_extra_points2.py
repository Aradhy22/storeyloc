#!/usr/bin/env python3
"""Oracle map completion of room N0 on floor 2 from DEV recordings that visited N0 on any floor (the floors are geometrically identical; floor-relative heights are kept).
usage: make_extra_points2.py <out.bin> s01:0 s05:0 s08:0,1,2 s09:1,2 ...   (recording:source floors). GT only places the dev scans."""
import csv, struct, sys, numpy as np
sys.path.insert(0, '.')
from load_gt import Tw, SP
out = sys.argv[1]; specs = sys.argv[2:]
DST = 2; Ti2 = np.linalg.inv(Tw[DST])
reg = (-12.5, -7.6, 0.9, 4.5); near = (-12.5, -7.0, 0.8, 4.5)
keep = []; stats = []
for sp in specs:
    rec, fl = sp.split(':'); floors = [int(v) for v in fl.split(',')]
    P = {int(r['idx']): r for r in csv.DictReader(open(SP + rec + '.poses.csv'))}
    f = open(SP + rec + '.scans.bin', 'rb'); n = struct.unpack('<i', f.read(4))[0]; used = {k: 0 for k in floors}
    for i in range(n):
        t, m = struct.unpack('<di', f.read(12)); pts = np.frombuffer(f.read(12 * m), dtype=np.float32).reshape(-1, 3).astype(np.float64)
        r = P[i]; fs = int(r['floor'])
        if fs not in floors or int(r['in_transition']): continue
        T = Tw[fs]
        x, y, z, yaw = float(r['x']), float(r['y']), float(r['z']), float(r['yaw'])
        w0 = T @ np.array([x, y, 0, 1.0])
        if not (near[0] <= w0[0] <= near[1] and near[2] <= w0[1] <= near[3]): continue
        c, s = np.cos(yaw), np.sin(yaw)
        b = pts + np.array([0, 0, 0.3])
        F = np.column_stack([x + c * b[:, 0] - s * b[:, 1], y + s * b[:, 0] + c * b[:, 1], z + b[:, 2]])
        W = (T[:3, :3] @ F.T).T + T[:3, 3]
        m_ = (W[:, 0] >= reg[0]) & (W[:, 0] <= reg[1]) & (W[:, 1] >= reg[2]) & (W[:, 1] <= reg[3])
        Wk = W[m_].copy(); Wk[:, 2] += Tw[DST][2, 3] - T[2, 3]      # same floor-relative height on the destination floor
        keep.append((Ti2[:3, :3] @ Wk.T).T + Ti2[:3, 3]); used[fs] += 1
    stats.append('%s %s' % (rec, used))
K = np.vstack(keep); q = np.floor(K / 0.1).astype(np.int64); _, ui = np.unique(q, axis=0, return_index=True); K = K[ui].astype(np.float32); K.tofile(out)
print('scans used: %s -> %d points (voxel 0.1) in %s' % ('; '.join(stats), len(K), out))
