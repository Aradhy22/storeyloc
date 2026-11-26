#!/usr/bin/env python3
"""For every scan (all recordings, true floor, GT pose): fit of the true pose (refined) vs the best WRONG whole-floor candidate (> 1 m from GT) under different ceiling pairs."""
import numpy as np, csv, sys, json
sys.path.insert(0, '.')
from load_gt import *
WS = '/home/aradhy/major_slam_ws/'
KF = {}
for f in range(3):
    kf = np.genfromtxt(WS + 'data/maps/p3_s06b/floor_00%d/keyframes.csv' % f, delimiter=',', names=True); KF[f] = np.column_stack([kf['x'], kf['y']])
rows = []
for s in ['s10', 's09', 's07', 's04', 's03', 's06']:
    P = {r['idx']: r for r in csv.DictReader(open(SP + s + '.poses.csv'))}
    for r in csv.DictReader(open('data/grid/gt_grid_%s.csv' % s)):
        p = P[r['idx']]
        if p['segment'] == 'settle': continue
        g = lambda k: float(r[k]) if r[k] != '' else np.nan
        f = int(r['floor']); x, y = g('x'), g('y')
        cands = []   # wrong candidates (> 1 m from GT): (cost, inlier)
        if not np.isnan(g('g1_dist')) and g('g1_dist') > 1.0: cands.append((g('g1_cost'), g('g1_inlier')))
        if not np.isnan(g('g2_dist')) and g('g2_dist') > 1.0: cands.append((g('g2_cost'), g('g2_inlier')))
        wc = min(cands) if cands else (np.nan, np.nan)
        rows.append(dict(s=s, t=g('stamp'), floor=f, rc=g('r_cost'), ri=g('r_inlier'), wc=wc[0], wi=wc[1], kfd=float(np.min(np.hypot(KF[f][:, 0] - x, KF[f][:, 1] - y))),
                         g1d=g('g1_dist'), g1c=g('g1_cost')))
json.dump(rows, open('data/ceiling_rows.json', 'w'))
mapped = [r for r in rows if r['kfd'] < 1.0 and not np.isnan(r['wc'])]
unm = [r for r in rows if r['kfd'] >= 2.0 and not np.isnan(r['wc'])]
dwell = [r for r in rows if r['s'] == 's10' and r['floor'] == 2 and 311.5 <= r['t'] <= 333 and not np.isnan(r['wc'])]
print('scans with a wrong candidate available: mapped (nearest keyframe < 1 m) %d, unmapped (>= 2 m, all recordings) %d, s10 N0 dwell %d' % (len(mapped), len(unm), len(dwell)))
print('best wrong-place candidate (>1 m from GT) cost: mapped median %.3f (min %.3f, p5 %.3f) | unmapped median %.3f (min %.3f)' % (
    np.median([r['wc'] for r in mapped]), min(r['wc'] for r in mapped), np.percentile([r['wc'] for r in mapped], 5), np.median([r['wc'] for r in unm]), min(r['wc'] for r in unm)))
print('true pose refined cost: mapped median %.3f | unmapped median %.3f' % (np.median([r['rc'] for r in mapped]), np.median([r['rc'] for r in unm])))
print('\nceiling (cost<=, inlier>=) | MAPPED space: true passes / a wrong place passes | UNMAPPED (>=2 m from a keyframe): true passes / a wrong place passes | N0 dwell: true / wrong')
for c, i in ((0.05, 0.9), (0.06, 0.88), (0.07, 0.85), (0.08, 0.85), (0.10, 0.80), (0.12, 0.78), (0.13, 0.75), (0.15, 0.70)):
    T = lambda L: 100 * np.mean([r['rc'] <= c and r['ri'] >= i for r in L])
    Wf = lambda L: 100 * np.mean([r['wc'] <= c and r['wi'] >= i for r in L])
    print('  %.2f / %.2f               |  %5.1f%% / %5.1f%%               |  %5.1f%% / %5.1f%%                     |  %5.1f%% / %5.1f%%' % (c, i, T(mapped), Wf(mapped), T(unm), Wf(unm), T(dwell), Wf(dwell)))
print('\nambiguity test (true pose must beat the best wrong place by >= 1.3x in cost): passes on %.0f%% of mapped scans, %.0f%% of unmapped scans, %.0f%% of dwell scans' % (
    100 * np.mean([r['wc'] >= 1.3 * r['rc'] for r in mapped]), 100 * np.mean([r['wc'] >= 1.3 * r['rc'] for r in unm]), 100 * np.mean([r['wc'] >= 1.3 * r['rc'] for r in dwell])))
print('in the dwell the best wrong place has LOWER cost than the true pose on %.0f%% of scans (median ratio true/wrong %.2f)' % (100 * np.mean([r['wc'] < r['rc'] for r in dwell]), np.median([r['rc'] / r['wc'] for r in dwell])))
# unmapped but not the s10 dwell: other recordings / places
for s in ['s10', 's09']:
    L = [r for r in unm if r['s'] == s]
    if L: print('%s unmapped scans: n=%d, true cost median %.3f, best wrong cost median %.3f, wrong beats true on %.0f%%' % (s, len(L), np.median([r['rc'] for r in L]), np.median([r['wc'] for r in L]), 100 * np.mean([r['wc'] < r['rc'] for r in L])))
