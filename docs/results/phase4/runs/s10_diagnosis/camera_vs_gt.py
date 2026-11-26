#!/usr/bin/env python3
"""Camera relocalizer outputs (coordinator events.log 'camera' lines) of the full-mode s10 trials vs ground truth (floor frame). READ-ONLY on the held-out results."""
import re, json, math, numpy as np, sys
sys.path.insert(0, '.')
from load_gt import Tw
WS = '/home/aradhy/major_slam_ws/'
H = WS + 'data/results/phase4/heldout/kidnap/full/'
gt = np.loadtxt(WS + 'data/sim/three_floor_identical/s10/groundtruth.tum')
Ti = {k: np.linalg.inv(v) for k, v in Tw.items()}
def gt_floor(t, f):
    p = np.array([np.interp(t, gt[:, 0], gt[:, k]) for k in (1, 2, 3)])
    q = Ti[f] @ np.append(p, 1.0)
    return q[0], q[1], p
def in_N0(p):   # world frame: room N0 interior (unmapped on all floors)
    return -11.5 <= p[0] <= -8.0 and p[1] >= 1.6
rows = []
for trial in ['cold_s10_11', 'cold_s10_12', 'cold_s10_13', 'kidnap_s10_11', 'kidnap_s10_12', 'kidnap_s10_13', 'cold_s10_10', 'cold_s10_14', 'cold_s10_15', 'kidnap_s10_14', 'kidnap_s10_15']:
    for ln in open(H + trial + '/events.log'):
        m = re.match(r'(\S+) coordinator (\{.*\})', ln)
        if not m: continue
        e = json.loads(m.group(2))
        if e.get('type') != 'camera': continue
        t = e['t']; txt = e['text']
        if trial.startswith('kidnap') and t < 300: continue
        x, y, p = gt_floor(t, 2)
        mm = re.search(r'(candidate|ambiguous candidate) inliers (\d+) conf ([\d.]+) pose \(([-\d.]+), ([-\d.]+), yaw ([-\d.]+)\)', txt)
        if mm:
            cx, cy = float(mm.group(4)), float(mm.group(5))
            rows.append(dict(trial=trial, t=t, kind='ambiguous' if mm.group(1).startswith('amb') else 'candidate', inl=int(mm.group(2)), conf=float(mm.group(3)), cx=cx, cy=cy,
                             err=math.hypot(cx - x, cy - y), gx=x, gy=y, in_room=bool(in_N0(p))))
        else:
            kind = 'no result' if 'no result' in txt else 'other'
            rows.append(dict(trial=trial, t=t, kind=kind, inl=None, conf=None, cx=None, cy=None, err=None, gx=x, gy=y, in_room=bool(in_N0(p)), txt=txt[:80]))
json.dump(rows, open('data/camera_vs_gt.json', 'w'))
for trial in ['cold_s10_11', 'cold_s10_12', 'cold_s10_13', 'kidnap_s10_11', 'kidnap_s10_12', 'kidnap_s10_13', 'cold_s10_10', 'cold_s10_14', 'cold_s10_15', 'kidnap_s10_14', 'kidnap_s10_15']:
    for where, sel in (('GT inside unmapped room N0', True), ('GT outside it', False)):
        R = [r for r in rows if r['trial'] == trial and r['in_room'] == sel]
        if not R: continue
        c = [r for r in R if r['kind'] in ('candidate', 'ambiguous')]
        good = [r for r in c if r['err'] < 1.0]; conf_ok = [r for r in c if r['conf'] >= 0.5]
        print('%-14s %-28s camera events %3d: no result %3d, candidates %3d (ambiguous %2d); within 1.0 m of GT %3d, within 0.5 m %3d; median candidate error %s m (conf>=0.5: %d, of which wrong >1 m: %d)' % (
            trial, where, len(R), sum(r['kind'] == 'no result' for r in R), len(c), sum(r['kind'] == 'ambiguous' for r in c), len(good), sum(r['err'] < 0.5 for r in c),
            '%.1f' % np.median([r['err'] for r in c]) if c else 'n/a', len(conf_ok), sum(r['err'] > 1.0 for r in conf_ok)))
