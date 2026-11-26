#!/usr/bin/env python3
"""Log-level what-if for relaxed acceptance ceilings: replay the coordinator's logged hypothesis summaries of the six failed full-mode s10 trials (READ-ONLY on the held-out events.log).
A summary lists the live hypotheses (sources, floor-frame xy, mean cost c, inlier i, camera votes v). For a ceiling pair (C, I) an acceptance is assumed when the best (lowest mean cost) hypothesis
has c<=C and i>=I, every live hypothesis > 1 m away has >= 1.5x its mean cost, and it has >= 2 camera votes (the other evidence rules are not emulated, so this is a LOWER bound of acceptances)."""
import re, json, math, numpy as np, sys
sys.path.insert(0, '.')
from load_gt import Tw
WS = '/home/aradhy/major_slam_ws/'
H = WS + 'data/results/phase4/heldout/kidnap/full/'
gt = np.loadtxt(WS + 'data/sim/three_floor_identical/s10/groundtruth.tum'); Ti = np.linalg.inv(Tw[2])
def gtxy(t):
    p = np.array([np.interp(t, gt[:, 0], gt[:, k]) for k in (1, 2, 3)]); q = Ti @ np.append(p, 1.0); return q[0], q[1]
pat = re.compile(r'\[#(\d+) (\S+) \(([-\d.]+),([-\d.]+)\) c([\d.]+) i([\d.]+) v(\d+)\]')
trials = {'cold_s10_11': 310.0, 'cold_s10_12': 318.0, 'cold_s10_13': 326.0, 'kidnap_s10_11': 309.0, 'kidnap_s10_12': 316.0, 'kidnap_s10_13': 322.0}
ceil = [(0.05, 0.90), (0.09, 0.85), (0.10, 0.80), (0.13, 0.75)]
print('relaxed ceilings (cost<=, inlier>=): per trial, the first logged summary in which a hypothesis would have been accepted, and its distance from the true position')
res = {}
for tr, start in trials.items():
    ev = []
    for ln in open(H + tr + '/events.log'):
        m = re.match(r'(\S+) coordinator (\{.*\})', ln)
        if not m: continue
        e = json.loads(m.group(2))
        if e.get('type') == 'event' and e['text'].startswith('hypotheses (') and e['t'] >= start:
            hs = [(int(a), b, float(c), float(d), float(f), float(g), int(h)) for a, b, c, d, f, g, h in pat.findall(e['text'])]
            ev.append((e['t'], hs))
    line = []
    for C, I in ceil:
        hit = None
        for t, hs in ev:
            if not hs: continue
            hs = sorted(hs, key=lambda h: h[4]); b = hs[0]
            others = [h for h in hs[1:] if math.hypot(h[2] - b[2], h[3] - b[3]) > 1.0]
            ratio_ok = all(h[4] >= 1.5 * max(b[4], 0.003) for h in others)
            if b[4] <= C and b[5] >= I and ratio_ok and b[6] >= 2:
                gx, gy = gtxy(t); hit = (t, math.hypot(b[2] - gx, b[3] - gy), b[4], b[5], b[6], b[1]); break
        line.append('(%.2f/%.2f): %s' % (C, I, 'none' if not hit else 't=%.1f accepts #%s c%.3f i%.2f v%d, %.1f m from GT' % (hit[0], hit[5], hit[2], hit[3], hit[4], hit[1])))
        res[(tr, C, I)] = hit
    print('%-14s (%d summaries) ' % (tr, len(ev)) + ' | '.join(line))
# also: count of summaries where the best hypothesis has >=2 camera votes and ratio ok, and what the strict ceilings said
print('\nwaiting reasons in the logged summaries during the room dwell (all six trials):')
from collections import Counter
cnt = Counter(); vmax = {}
for tr, start in trials.items():
    for ln in open(H + tr + '/events.log'):
        m = re.match(r'(\S+) coordinator (\{.*\})', ln)
        if not m: continue
        e = json.loads(m.group(2))
        if e.get('type') == 'event' and e['text'].startswith('hypotheses (') and start <= e['t'] <= 333:
            w = re.search(r'\| waiting: ([^|(]+)', e['text']); cnt[w.group(1).strip() if w else ('accept' if '| accept' in e['text'] else 'other')] += 1
            hs = pat.findall(e['text'])
            if hs: vmax[tr] = max(vmax.get(tr, 0), max(int(h[6]) for h in hs))
for k, v in cnt.most_common(): print('  %4d  %s' % (v, k))
print('max camera votes on any live (wrong-place) hypothesis during the dwell:', vmax)
