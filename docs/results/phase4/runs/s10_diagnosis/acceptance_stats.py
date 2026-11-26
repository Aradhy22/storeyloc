#!/usr/bin/env python3
"""Cost / inlier of every accepted relocalization (coordinator 'search success' events) in the dev runs (t7b_dev, all modes) and the s10 held-out runs (read-only),
with the error of the accepted pose against ground truth. usage: acceptance_stats.py"""
import re, json, glob, math, os, sys, numpy as np
sys.path.insert(0, '.')
from load_gt import Tw
WS = '/home/aradhy/major_slam_ws/'
Ti = {k: np.linalg.inv(v) for k, v in Tw.items()}
GT = {}
def gt_at(rec, t, f):
    if rec not in GT: GT[rec] = np.loadtxt(WS + 'data/sim/three_floor_identical/%s/groundtruth.tum' % rec)
    g = GT[rec]
    if t < g[0, 0] or t > g[-1, 0]: return None
    p = np.array([np.interp(t, g[:, 0], g[:, k]) for k in (1, 2, 3)])
    q = Ti[f] @ np.append(p, 1.0)
    return q[0], q[1], p
rows = []
for setname, base in (('dev', WS + 'data/results/phase4/t7b_dev/'), ('s10', WS + 'data/results/phase4/heldout/kidnap/')):
    for mode in ('full', 'lidar_hyp', 'legacy'):
        for ev in sorted(glob.glob(base + mode + '/*/events.log')):
            trial = os.path.basename(os.path.dirname(ev)); 
            if '_superseded' in ev or '.partial' in ev: continue
            rec = re.search(r'_(s\d\d)', trial).group(1)
            E = []
            for ln in open(ev):
                m = re.match(r'(\S+) coordinator (\{.*\})', ln)
                if m: E.append(json.loads(m.group(2)))
            for i, e in enumerate(E):
                mm = re.search(r'search success.*?(?:path (\S+?):|: (\S+);).*?cost ([\d.]+) inlier ([\d.]+)', e.get('text', '')) if e.get('type') == 'event' else None
                if not mm: continue
                txt = e['text']
                path = mm.group(1) or mm.group(2)
                hyp = 'hypothesis tracking' in txt
                ip = [x for x in E[i:i + 12] if x.get('type') == 'initialpose' and abs(x['t'] - e['t']) < 0.2]
                err = None
                if ip:
                    pm = re.search(r'\(([-\d.]+), ([-\d.]+), ([-\d.]+), yaw ([-\d.]+)\)', ip[0]['text'])
                    g = gt_at(rec, e['t'], e['floor'])
                    if pm and g: err = math.hypot(float(pm.group(1)) - g[0], float(pm.group(2)) - g[1])
                rows.append(dict(set=setname, mode=mode, trial=trial, t=e['t'], floor=e['floor'], cost=float(mm.group(3)), inlier=float(mm.group(4)), path=path, hyp=hyp, err=err))
json.dump(rows, open('data/acceptances.json', 'w'))
def stat(R, nm):
    if not R: return
    c = np.array([r['cost'] for r in R]); i = np.array([r['inlier'] for r in R]); e = [r['err'] for r in R if r['err'] is not None]
    print('%-34s n=%3d  cost median %.4f p90 %.4f max %.4f | inlier median %.3f p10 %.3f min %.3f | accepted-pose error: median %.2f m, >1 m: %d of %d' % (
        nm, len(R), np.median(c), np.percentile(c, 90), c.max(), np.median(i), np.percentile(i, 10), i.min(), np.median(e) if e else float('nan'), sum(x > 1.0 for x in e), len(e)))
for s in ('dev', 's10'):
    for mode in ('full', 'lidar_hyp', 'legacy'):
        stat([r for r in rows if r['set'] == s and r['mode'] == mode], '%s / %s (all acceptances)' % (s, mode))
stat([r for r in rows if r['set'] == 'dev'], 'dev / all modes')
stat([r for r in rows if r['set'] == 's10'], 's10 / all modes')
print('\nacceptances with cost > 0.03 or inlier < 0.95 (closest to the ceilings):')
for r in sorted([r for r in rows if r['cost'] > 0.03 or r['inlier'] < 0.95], key=lambda r: -r['cost'])[:20]:
    print('  %s %s %-15s t=%.1f floor %d cost %.3f inlier %.2f path %s err %s' % (r['set'], r['mode'], r['trial'], r['t'], r['floor'], r['cost'], r['inlier'], r['path'], 'n/a' if r['err'] is None else '%.2f' % r['err']))
