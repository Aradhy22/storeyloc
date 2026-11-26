#!/usr/bin/env python3
"""Figures of the P4-T7c-diag diagnosis. Everything in WORLD coordinates unless stated (floor frame -> world with the survey registration, 180 deg rotated)."""
import json, sys, numpy as np, csv
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0, '.')
from load_gt import *
WS = '/home/aradhy/major_slam_ws/'
OUT = 'plots/'
KF = {}
for f in range(3):
    kf = np.genfromtxt(WS + 'data/maps/p3_s06b/floor_00%d/keyframes.csv' % f, delimiter=',', names=True); KF[f] = np.column_stack([kf['x'], kf['y']])
def kfdist(f, x, y): return float(np.min(np.hypot(KF[f][:, 0] - x, KF[f][:, 1] - y)))
S = {s: load(s) for s in ['s10', 's09', 's07', 's04', 's03', 's06']}
for s in S:
    for r in S[s]: r['kfd'] = kfdist(r['floor'], r['x'], r['y'])
GREY = '#999999'

# ---------------- fig1: cost / inlier vs time ----------------
fig, ax = plt.subplots(4, 1, figsize=(13, 15))
R = [r for r in S['s10'] if 296 <= r['t'] <= 346 and r['floor'] == 2]
t = np.array([r['t'] for r in R])
unm = np.array([r['kfd'] > 1.5 for r in R])
def shade(a):
    ys = np.where(unm)[0]
    if len(ys): a.axvspan(t[ys[0]], t[ys[-1]], color='#ffd0d0', alpha=0.6, label='true pose > 1.5 m from every mapping keyframe (room N0, unmapped)')
a = ax[0]; shade(a)
a.plot(t, [r['cost'] for r in R], color='#7799cc', lw=0.8, label='GT pose, scorer cost (no refinement)')
a.plot(t, [r['rc'] for r in R], color='#1144aa', lw=1.4, label='GT pose after bounded refinement (0.5 m / 10 deg)')
G = [r for r in R if not np.isnan(r['g1c'])]
a.scatter([r['t'] for r in G], [r['g1c'] for r in G], s=14, c=['g' if r['g1d'] < 1.0 else 'r' for r in G], zorder=5, label='best whole-floor grid candidate (green: at GT, red: wrong place >1 m)')
for y, nm, c in ((0.05, 'strict accept ceiling 0.05', 'k'), (0.10, 'hypothesis keep ceiling 0.10', 'orange'), (0.12, 'hypothesis propose ceiling 0.12', 'brown')):
    a.axhline(y, color=c, ls='--', lw=1); a.text(296.3, y + 0.002, nm, fontsize=8, color=c)
a.set_ylabel('mean clipped point-to-map distance [m]'); a.set_title('s10 floor 2, GT t 296-346 s: fit of the TRUE pose against the floor-2 map (coordinator scorer, floor-frame GT)'); a.legend(fontsize=7, loc='upper right'); a.set_ylim(0, 0.17)
a = ax[1]; shade(a)
a.plot(t, [r['inl'] for r in R], color='#7799cc', lw=0.8); a.plot(t, [r['ri'] for r in R], color='#1144aa', lw=1.4)
a.scatter([r['t'] for r in G], [r['g1i'] for r in G], s=14, c=['g' if r['g1d'] < 1.0 else 'r' for r in G], zorder=5)
for y, nm, c in ((0.9, 'strict inlier ceiling 0.90', 'k'), (0.75, 'keep 0.75', 'orange'), (0.7, 'propose 0.70', 'brown')):
    a.axhline(y, color=c, ls='--', lw=1); a.text(296.3, y + 0.004, nm, fontsize=8, color=c)
for tt, nm in ((310, 'cold 11'), (318, 'cold 12'), (326, 'cold 13'), (309, 'kid 11'), (316, 'kid 12'), (322, 'kid 13')):
    a.axvline(tt, color='purple', lw=0.6, alpha=0.5); a.text(tt, 0.66, nm, fontsize=6, rotation=90, color='purple')
a.set_ylabel('inlier fraction (<= 0.2 m)'); a.set_ylim(0.6, 1.02)
a.set_title('inlier fraction; purple: t0 / tk of the six failed trials')
a = ax[2]
Rall = [r for r in S['s10'] if not np.isnan(r['rc'])]
cols = {0: '#2255cc', 1: '#22aa44', 2: '#cc4422'}
for f in range(3):
    L = [r for r in Rall if r['floor'] == f]
    a.scatter([r['t'] for r in L], [r['rc'] for r in L], s=3, color=cols[f], label='floor %d' % f)
a.axhline(0.05, color='k', ls='--', lw=1); a.set_yscale('symlog', linthresh=0.01); a.set_ylabel('GT refined cost'); a.legend(fontsize=8, markerscale=3)
a.annotate('room S2, floor 1\n(unmapped, excluded from the trials)', (190, 0.12), (150, 0.4), arrowprops=dict(arrowstyle='->'), fontsize=8)
a.annotate('room N0, floor 2\n(unmapped, NOT excluded)', (320, 0.12), (345, 0.4), arrowprops=dict(arrowstyle='->'), fontsize=8)
a.set_title('whole s10 run: GT refined cost per scan (every 4th scan; floors 0/1/2 coloured)')
a = ax[3]
for s, c in (('s09', '#cc7700'), ('s07', '#119999'), ('s04', '#777777'), ('s03', '#aa44aa')):
    L = [r for r in S[s] if not np.isnan(r['rc']) and r['floor'] == 2]
    a.scatter([r['t'] for r in L], [r['rc'] for r in L], s=4, color=c, label='%s floor 2' % s)
a.axhline(0.05, color='k', ls='--', lw=1); a.set_yscale('symlog', linthresh=0.01); a.set_xlabel('GT time [s]'); a.set_ylabel('GT refined cost'); a.legend(fontsize=8, markerscale=3)
a.set_title('dev recordings, floor 2: GT refined cost (only s09, at its N0 visit t 460-470 s, ever leaves the strict ceiling; s03/s04/s07 never do)')
plt.tight_layout(); plt.savefig(OUT + 'fig1_gt_cost_vs_time.png', dpi=110); plt.close()

# ---------------- fig2: top-down coverage ----------------
M = np.fromfile('data/floor2_map.bin', dtype=np.float32).reshape(-1, 3)
Mw = (Tw[2][:3, :3] @ M.T).T + Tw[2][:3, 3]
z0 = 8.0
sel = (Mw[:, 2] > z0 + 0.3) & (Mw[:, 2] < z0 + 1.8)
gt = np.loadtxt(WS + 'data/sim/three_floor_identical/s10/groundtruth.tum')
fc = np.genfromtxt(WS + 'data/sim/three_floor_identical/s10/floors.csv', delimiter=',', names=True, dtype=None, encoding=None)
fl = np.round(np.interp(gt[:, 0], fc['t'], fc['true_floor'])).astype(int)
KW = {f: np.column_stack([(Tw[f][:2, :2] @ KF[f].T).T[:, 0] + Tw[f][0, 3], (Tw[f][:2, :2] @ KF[f].T).T[:, 1] + Tw[f][1, 3]]) for f in range(3)}
D = np.genfromtxt('data/pts/pts_940_6.csv', delimiter=',', names=True)
Pd = (Tw[2][:3, :3] @ np.column_stack([D['x'], D['y'], D['z']]).T).T + Tw[2][:3, 3]
out = D['d'] > 0.2
fig, ax = plt.subplots(1, 2, figsize=(18, 8), gridspec_kw={'width_ratios': [1.35, 1]})
a = ax[0]
a.scatter(Mw[sel, 0], Mw[sel, 1], s=0.3, color=GREY, alpha=0.5, label='floor-2 map points (0.3-1.8 m above base)')
a.plot(KW[2][:, 0], KW[2][:, 1], '.', ms=2, color='#1f4fd8', label='mapping run (s06) keyframes, floor 2')
m2 = fl == 2
a.plot(gt[m2, 1], gt[m2, 2], '-', color='#d62728', lw=1.2, label='s10 ground-truth path on floor 2')
for s, c in (('s09', '#2ca02c'), ('s07', '#17becf'), ('s04', '#9467bd'), ('s03', '#8c564b')):
    g2 = np.loadtxt(WS + 'data/sim/three_floor_identical/%s/groundtruth.tum' % s); f2 = np.genfromtxt(WS + 'data/sim/three_floor_identical/%s/floors.csv' % s, delimiter=',', names=True, dtype=None, encoding=None)
    ff = np.round(np.interp(g2[:, 0], f2['t'], f2['true_floor'])).astype(int)
    a.plot(g2[ff == 2, 1], g2[ff == 2, 2], '.', ms=1, color=c, label='%s floor-2 path (dev)' % s)
a.add_patch(plt.Rectangle((-11.5, 1.6), 3.1, 4.4, fill=False, ec='red', lw=1.5)); a.text(-11.3, 6.2, 'room N0 (never mapped)', color='red', fontsize=10)
a.set_xlim(-30, 12); a.set_ylim(-9, 9); a.set_aspect('equal'); a.legend(fontsize=7, loc='lower right'); a.set_title('floor 2, world frame: map points, mapping path and test paths')
a = ax[1]
zz = (Pd[:, 2] > z0 - 3)
a.scatter(Mw[sel, 0], Mw[sel, 1], s=1.0, color=GREY, alpha=0.5, label='floor-2 map points')
a.plot(KW[2][:, 0], KW[2][:, 1], '.', ms=4, color='#1f4fd8', label='mapping keyframes (none inside N0)')
a.scatter(Pd[~out, 0], Pd[~out, 1], s=2, color='#9ecae1', label='scan points at t=320 explained by the map (<= 0.2 m)', alpha=0.7)
a.scatter(Pd[out, 0], Pd[out, 1], s=5, color='red', label='scan points at t=320 with NO map point within 0.2 m (%.0f%%)' % (100 * out.mean()))
g = gt[m2 & (gt[:, 0] > 296) & (gt[:, 0] < 346)]
a.plot(g[:, 1], g[:, 2], '-', color='#d62728', lw=1.5, label='s10 GT path 296-346 s')
for tt in (305, 310, 316, 326, 333, 336, 340):
    j = np.argmin(abs(gt[:, 0] - tt)); a.annotate('%d s' % tt, (gt[j, 1], gt[j, 2]), fontsize=8, color='#d62728', xytext=(3, 3), textcoords='offset points')
j = np.argmin(abs(gt[:, 0] - 320)); a.plot(gt[j, 1], gt[j, 2], 'k*', ms=14, label='robot at t=320')
for s, c in (('s09', '#2ca02c'),):
    g2 = np.loadtxt(WS + 'data/sim/three_floor_identical/%s/groundtruth.tum' % s); f2 = np.genfromtxt(WS + 'data/sim/three_floor_identical/%s/floors.csv' % s, delimiter=',', names=True, dtype=None, encoding=None)
    ff = np.round(np.interp(g2[:, 0], f2['t'], f2['true_floor'])).astype(int)
    a.plot(g2[ff == 2, 1], g2[ff == 2, 2], '.', ms=2, color=c, label='s09 floor-2 path')
a.set_xlim(-13.5, -5.5); a.set_ylim(-3.5, 6.5); a.set_aspect('equal'); a.legend(fontsize=7, loc='lower left'); a.set_title('zoom: room N0 (door x=-8.42), scan at t=320 projected top-down at the GT pose')
plt.tight_layout(); plt.savefig(OUT + 'fig2_coverage_topdown.png', dpi=110); plt.close()

# ---------------- fig3: cost vs keyframe distance / yaw rate ----------------
fig, ax = plt.subplots(1, 2, figsize=(15, 6))
a = ax[0]
colr = {'s10': '#d62728', 's09': '#ff7f0e', 's07': '#17becf', 's04': '#9467bd', 's03': '#8c564b', 's06': '#999999'}
for s in S:
    L = [r for r in S[s] if not np.isnan(r['rc']) and r['seg'] != 'settle']
    a.scatter([r['kfd'] for r in L], [r['rc'] for r in L], s=5, color=colr[s], alpha=0.6, label=s)
bins = [0, 0.5, 1, 1.5, 2, 2.5, 3, 4]
allr = [r for s in S for r in S[s] if not np.isnan(r['rc']) and r['seg'] != 'settle']
for lo, hi in zip(bins[:-1], bins[1:]):
    L = [r['rc'] for r in allr if lo <= r['kfd'] < hi]
    if len(L) > 3: a.plot([lo, hi], [np.median(L)] * 2, 'k-', lw=3)
a.axhline(0.05, color='k', ls='--'); a.set_xlabel('distance of the GT position to the nearest mapping keyframe [m]'); a.set_ylabel('refined GT cost [m]'); a.set_yscale('symlog', linthresh=0.01); a.legend(fontsize=8, markerscale=3)
a.set_title('fit of the true pose vs map coverage (black: bin medians)')
a = ax[1]
cov = [r for r in allr if r['kfd'] < 1.5]
edges = [0, 0.05, 0.3, 0.7, 1.2, 3.5]
data = [[r['rc'] for r in cov if lo <= abs(r['rate']) < hi] for lo, hi in zip(edges[:-1], edges[1:])]
a.boxplot(data, labels=['%.2f-%.2f' % (lo, hi) for lo, hi in zip(edges[:-1], edges[1:])], showfliers=False)
dw = [r for r in S['s10'] if 315.5 <= r['t'] <= 331 and r['floor'] == 2]
for nm, L, x, c in (('N0 dwell, turning', [r for r in dw if abs(r['rate']) > 0.3], 4.0, 'r'), ('N0 dwell, still', [r for r in dw if abs(r['rate']) < 0.05], 1.0, 'm')):
    a.scatter([x] * len(L), [r['rc'] for r in L], s=8, color=c, label=nm)
a.set_yscale('symlog', linthresh=0.01); a.set_xlabel('|yaw rate| [rad/s] (map-covered scans only: nearest keyframe < 1.5 m)'); a.set_ylabel('refined GT cost [m]'); a.legend(fontsize=8)
a.set_title('yaw rate has no effect: in the dwell turning == still (0.125 vs 0.125); covered scans 0.007 -> 0.009')
plt.tight_layout(); plt.savefig(OUT + 'fig3_cost_vs_coverage_and_yawrate.png', dpi=110); plt.close()

# ---------------- fig4: camera vs GT ----------------
C = json.load(open('data/camera_vs_gt.json'))
fig, ax = plt.subplots(2, 3, figsize=(16, 7), sharey=True)
for a, tr in zip(ax.ravel(), ['cold_s10_11', 'cold_s10_12', 'cold_s10_13', 'kidnap_s10_11', 'kidnap_s10_12', 'kidnap_s10_13']):
    L = [c for c in C if c['trial'] == tr and c['kind'] in ('candidate', 'ambiguous')]
    N = [c for c in C if c['trial'] == tr and c['kind'] == 'no result']
    a.scatter([c['t'] for c in L], [max(c['err'], 0.03) for c in L], s=14, c=[('#d62728' if c['in_room'] else '#2ca02c') for c in L], marker='o')
    a.scatter([c['t'] for c in L if c['kind'] == 'ambiguous'], [max(c['err'], 0.03) for c in L if c['kind'] == 'ambiguous'], s=30, facecolors='none', edgecolors='k', lw=0.7)
    a.scatter([c['t'] for c in N], [0.03] * len(N), s=14, marker='x', color='k')
    a.axhline(1.0, color='k', ls='--', lw=1); a.set_yscale('log'); a.set_title('%s: camera candidates vs GT (red: GT inside unmapped N0)' % tr, fontsize=8)
    if tr.startswith('cold'): a.set_ylabel('candidate position error [m]')
    a.set_xlabel('time [s]')
plt.tight_layout(); plt.savefig(OUT + 'fig4_camera_vs_gt.png', dpi=110); plt.close()

# ---------------- fig5: acceptance statistics ----------------
A = json.load(open('data/acceptances.json'))
fig, ax = plt.subplots(1, 2, figsize=(15, 6))
a = ax[0]
for setn, mk, c in (('dev', 'o', '#1f77b4'), ('s10', 's', '#2ca02c')):
    L = [r for r in A if r['set'] == setn and r['err'] is not None and r['err'] <= 1.0]
    a.scatter([r['cost'] for r in L], [r['inlier'] for r in L], marker=mk, s=20, color=c, alpha=0.6, label='%s: accepted, correct (<= 1 m) n=%d' % (setn, len(L)))
    W = [r for r in A if r['set'] == setn and r['err'] is not None and r['err'] > 1.0]
    a.scatter([r['cost'] for r in W], [r['inlier'] for r in W], marker='x', s=50, color='red', label='%s: accepted, WRONG (> 1 m) n=%d (all legacy single-shot mode)' % (setn, len(W)))
dwl = [r for r in S['s10'] if 311.5 <= r['t'] <= 333 and not np.isnan(r['rc'])]
a.scatter([r['rc'] for r in dwl], [r['ri'] for r in dwl], s=6, color='k', alpha=0.5, label='TRUE pose, N0 dwell (refined)')
a.axvline(0.05, color='k', ls='--'); a.axhline(0.9, color='k', ls='--'); a.set_xlabel('cost at acceptance [m]'); a.set_ylabel('inlier fraction at acceptance'); a.legend(fontsize=7, loc='lower left')
a.set_xlim(0, 0.16); a.set_ylim(0.72, 1.01); a.set_title('accepted relocalizations (dev + s10, all modes) vs the true pose inside the unmapped room')
a = ax[1]
a.hist([r['cost'] for r in A if r['set'] == 'dev' and r['mode'] != 'legacy'], bins=np.arange(0, 0.06, 0.004), alpha=0.6, label='dev full+lidar_hyp')
a.hist([r['cost'] for r in A if r['set'] == 's10' and r['mode'] != 'legacy'], bins=np.arange(0, 0.06, 0.004), alpha=0.6, label='s10 full+lidar_hyp')
a.axvline(0.05, color='k', ls='--'); a.set_xlabel('cost at acceptance'); a.set_ylabel('count'); a.legend(); a.set_title('distribution of accepted costs (hypothesis modes)')
plt.tight_layout(); plt.savefig(OUT + 'fig5_acceptance_stats.png', dpi=110); plt.close()
print('figures written')
