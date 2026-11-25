#!/usr/bin/env python3
"""Plane fit of floor-surface points at the TRUE floor level (z = 3.5*k, +-0.3 m) for map-world and oracle PCDs. usage: plane_true_level.py <prefix> <oracle_prefix>"""
import sys, numpy as np
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[4] / 'src/storeyloc_localization/scripts'))
from register_map import read_pcd
pre, opre = sys.argv[1], sys.argv[2]
for k in range(3):
    for nm in ('floor%d_world' % k, 'oracle_floor%d' % k):
        p, _ = read_pcd(f'{(opre if nm.startswith("oracle") else pre)}_{nm}.pcd'); p = p[:, :3]; s = p[abs(p[:, 2]-3.5*k) < 0.3]
        c = s.mean(0); n = np.linalg.svd(s-c, full_matrices=False)[2][2]; n *= np.sign(n[2]); r = (s-c)@n
        print(k, nm, 'n', len(s), 'mean z %.3f' % s[:, 2].mean(), 'tilt %.3f deg' % np.degrees(np.arccos(n[2])), 'resid std %.3f' % r.std(), 'z p5/p95 %.3f %.3f' % tuple(np.percentile(s[:, 2], [5, 95])))
