#!/usr/bin/env python3
import json, csv, numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
def rd(p):
    R = {}
    for r in csv.DictReader(open(p)):
        g = lambda k: float(r[k]) if r[k] != '' else np.nan
        R[round(g('stamp'), 3)] = (g('r_cost'), g('r_inlier'))
    return R
sets = [('original map', rd('data/gt_s10.csv'), 'k'), ('+ N0 from dev s01,s05,s08,s09 (other visits, door axis)', rd('data/gt_s10_win_aug_dev4.csv'), '#ff7f0e'),
        ('+ s10 entry/exit legs only (door-axis view)', rd('data/gt_s10_win_aug_s10entryexit.csv'), '#2ca02c'), ('+ s10 dwell 311.5-321 s (same viewpoint)', rd('data/gt_s10_win_aug_s10first.csv'), '#d62728')]
fig, ax = plt.subplots(1, 3, figsize=(21, 6))
for nm, R, c in sets:
    ts = sorted(t for t in R if 300 <= t <= 342 and t in sets[3][1])
    ax[0].plot(ts, [R[t][0] for t in ts], color=c, lw=1.3, label=nm); ax[1].plot(ts, [R[t][1] for t in ts], color=c, lw=1.3)
ax[0].axvspan(311.5, 321, color='#ddd', alpha=0.5); ax[0].axhline(0.05, color='k', ls='--'); ax[0].set_ylabel('refined GT cost'); ax[0].set_xlabel('GT time [s]'); ax[0].legend(fontsize=7)
ax[0].set_title('oracle map completion of room N0 (floor 2): fit of the true pose in the s10 dwell\n(grey: scans used as completion data in the red variant; evaluation on 321.5-333)', fontsize=9)
ax[1].axhline(0.9, color='k', ls='--'); ax[1].set_ylabel('inlier fraction'); ax[1].set_xlabel('GT time [s]'); ax[1].set_title('inlier fraction')
rows = json.load(open('data/ceiling_rows.json'))
mapped = [r for r in rows if r['kfd'] < 1.0 and not np.isnan(r['wc'])]; unm = [r for r in rows if r['kfd'] >= 2.0 and not np.isnan(r['wc'])]
cl = [(0.05, 0.9), (0.07, 0.85), (0.10, 0.80), (0.13, 0.75)]
x = np.arange(len(cl)); w = 0.2
T = lambda L, c, i: 100 * np.mean([r['rc'] <= c and r['ri'] >= i for r in L]); W = lambda L, c, i: 100 * np.mean([r['wc'] <= c and r['wi'] >= i for r in L])
ax[2].bar(x - 1.5 * w, [T(unm, c, i) for c, i in cl], w, color='#2ca02c', label='unmapped space: TRUE pose passes'); ax[2].bar(x - 0.5 * w, [W(unm, c, i) for c, i in cl], w, color='#d62728', label='unmapped space: a WRONG place passes')
ax[2].bar(x + 0.5 * w, [W(mapped, c, i) for c, i in cl], w, color='#ff9896', label='mapped space: a wrong place passes (look-alikes)'); ax[2].bar(x + 1.5 * w, [T(mapped, c, i) for c, i in cl], w, color='#98df8a', label='mapped space: TRUE pose passes')
ax[2].set_xticks(x); ax[2].set_xticklabels(['cost<=%.2f\ninl>=%.2f' % c for c in cl]); ax[2].set_ylabel('% of scans'); ax[2].legend(fontsize=7); ax[2].set_title('ceiling relaxation: fraction of scans (all recordings, GT-scored)\nwhere the true pose / the best wrong whole-floor candidate passes', fontsize=9)
plt.tight_layout(); plt.savefig('plots/fig6_oracle_completion_and_ceilings.png', dpi=110); plt.close(); print('ok')
