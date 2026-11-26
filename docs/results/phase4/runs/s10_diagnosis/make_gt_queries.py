#!/usr/bin/env python3
"""GT-pose queries for diag_score: one query per extracted scan (true floor, GT base pose in the floor frame). usage: make_gt_queries.py <poses.csv> <out queries> [--grid lo,hi]"""
import argparse, csv
ap = argparse.ArgumentParser(); ap.add_argument('poses'); ap.add_argument('out'); ap.add_argument('--grid', default='')
a = ap.parse_args()
g = [float(v) for v in a.grid.split(',')] if a.grid else None
n = 0
with open(a.out, 'w') as f:
    for r in csv.DictReader(open(a.poses)):
        if int(r['in_transition']) or r['segment'] in ('elevator', 'stairs'):
            continue
        fl = 1 | (2 if g and g[0] <= float(r['stamp']) <= g[1] and int(r['idx']) % 5 == 0 else 0)
        f.write('%s %s %s %s %s %s %d\n' % (r['idx'], r['floor'], r['x'], r['y'], r['z'], r['yaw'], fl)); n += 1
print(a.out, n, 'queries')
