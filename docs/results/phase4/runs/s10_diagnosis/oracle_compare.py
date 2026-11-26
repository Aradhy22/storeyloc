#!/usr/bin/env python3
"""Compare the s10 N0-dwell fit of the true pose and of the best whole-floor candidates: original map vs oracle-completed map."""
import numpy as np, csv
def rd(p):
    R = {}
    for r in csv.DictReader(open(p)):
        g = lambda k: float(r[k]) if r[k] != '' else np.nan
        R[round(g('stamp'), 3)] = dict(t=g('stamp'), rc=g('r_cost'), ri=g('r_inlier'), g1c=g('g1_cost'), g1i=g('g1_inlier'), g1d=g('g1_dist'), g2c=g('g2_cost'), g2d=g('g2_dist'), g3c=g('g3_cost'), g3d=g('g3_dist'))
    return R
orig = rd('data/gt_s10.csv'); a9 = rd('data/gt_s10_win_aug_s09.csv'); a4 = rd('data/gt_s10_win_aug_dev4.csv')
ts = [t for t in a4 if 311.5 <= t <= 333.0]
def block(nm, R):
    L = [R[t] for t in ts]; c = np.array([r['rc'] for r in L]); i = np.array([r['ri'] for r in L]); G = [r for r in L if not np.isnan(r['g1c'])]
    ok = (c <= 0.05) & (i >= 0.9)
    near = [r['g1d'] < 1.0 for r in G]
    # best far competitor cost: first of g1,g2,g3 with dist > 1 m
    ratios = []
    for r in G:
        far = [x for x, d in ((r['g1c'], r['g1d']), (r['g2c'], r['g2d']), (r['g3c'], r['g3d'])) if not np.isnan(d) and d > 1.0]
        if far: ratios.append(min(far) / max(r['rc'], 1e-3))
    print('%-34s refined GT cost median %.3f (p90 %.3f), inlier median %.2f | true pose passes strict ceilings on %3.0f%% of the %d scans | whole-floor best candidate is the true place on %3.0f%% of %d grid scans | best wrong place / true cost: median %.2f (>=1.3 on %3.0f%%)' % (
        nm, np.median(c), np.percentile(c, 90), np.median(i), 100 * ok.mean(), len(L), 100 * np.mean(near), len(G), np.median(ratios), 100 * np.mean(np.array(ratios) >= 1.3)))
print('s10 room-N0 dwell, GT t 311.5-333 s, floor 2 (n = scans)')
block('original p3_s06b map', {t: orig[t] for t in ts})
block('+ N0 from s09 (floor 2 only)', a9)
block('+ N0 from s01,s05,s08,s09 (any floor)', a4)
print('\nt   orig   aug(dev4)   best far (aug)')
for t in ts:
    if abs(t * 2 - round(t * 2)) < 1e-6 and int(round(t * 2)) % 6 == 0:
        o, a = orig[t], a4[t]
        print('%.1f  %.3f/%.2f -> %.3f/%.2f | grid best %s' % (t, o['rc'], o['ri'], a['rc'], a['ri'], 'cost %.3f %s %.1f m' % (a['g1c'], 'AT GT' if a['g1d'] < 1 else 'wrong', a['g1d']) if not np.isnan(a['g1c']) else '-'))
