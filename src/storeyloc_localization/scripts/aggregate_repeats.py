#!/usr/bin/env python3
"""Mean / min / max over repeated runs. Reads the *_scores.json written by score_fusion.py; the runs of one config must be
labelled '<config> rep<k>' (e.g. 'F2 rep1').
usage: aggregate_repeats.py <scores.json> [--check F2 --against L1 L2 --metric ate_all] [--out table.md]
--check: prints PASS/FAIL for 'mean <metric> of <check> < min over --against of their mean <metric>' (done-check stated in advance)."""
import argparse, json, re
from collections import OrderedDict
import numpy as np

COLS = [('ate_all', 'ATE all [m]'), ('ate_stretch', 'ATE stretch [m]'), ('max_err', 'max err [m]'), ('lost_fraction', 'lost fraction'),
        ('strict_lost_fraction', 'strict lost fraction'), ('longest_gap_s', 'longest gap [s]'), ('coverage', 'coverage')]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('scores'); ap.add_argument('--check'); ap.add_argument('--against', nargs='*', default=[])
    ap.add_argument('--metric', default='ate_all'); ap.add_argument('--out')
    a = ap.parse_args()
    res = json.load(open(a.scores)); groups = OrderedDict()
    for label, r in res.items():
        m = re.match(r'^(.*) rep\d+$', label)
        if m:
            groups.setdefault(m.group(1), []).append(r)
    L = ['| config | runs | ' + ' | '.join(f'{n} mean (min - max)' for _, n in COLS) + ' |', '|---|---|' + '---|' * len(COLS)]
    means = {}
    for g, rs in groups.items():
        cells = []
        for k, _ in COLS:
            v = [r[k] for r in rs if r.get(k) is not None]
            cells.append(f'{np.mean(v):.3f} ({np.min(v):.3f} - {np.max(v):.3f})' if v else '-')
            if k == a.metric:
                means[g] = float(np.mean(v))
        L.append(f'| {g} | {len(rs)} | ' + ' | '.join(cells) + ' |')
    out = '\n'.join(L)
    if a.check:
        best = min(a.against, key=lambda g: means[g]); ok = means[a.check] < means[best]
        out += (f"\n\nDone-check: mean {a.metric} of {a.check} = {means[a.check]:.3f} vs best LiDAR-only ({best}) = {means[best]:.3f} "
                f"({', '.join(f'{g} {means[g]:.3f}' for g in a.against)}) -> {'PASS' if ok else 'FAIL'}")
    print(out)
    if a.out:
        open(a.out, 'w').write(out + '\n')


if __name__ == '__main__':
    main()
