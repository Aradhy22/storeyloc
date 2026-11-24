#!/usr/bin/env python3
"""Nearest-neighbour distance statistics from map A to map B (two PCDs, same frame).

For every point of A, distance to the nearest point of B; reported overall, inside the corridor
box (x in [xmin,xmax], |y| < ymax) and for the rest.

usage: compare_maps.py <a.pcd> <b.pcd> [--corridor_x 3 19] [--corridor_halfwidth 1.5]
Needs numpy, scipy. PCDs must be binary float32 with x y z first.
"""
import argparse
import numpy as np
from scipy.spatial import cKDTree
from register_map import read_pcd


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('a'); ap.add_argument('b')
    ap.add_argument('--corridor_x', type=float, nargs=2, default=[3.0, 19.0])
    ap.add_argument('--corridor_halfwidth', type=float, default=1.5)
    a = ap.parse_args()
    pa, _ = read_pcd(a.a); pb, _ = read_pcd(a.b)
    print('A', len(pa), pa[:, :3].min(0), pa[:, :3].max(0))
    print('B', len(pb), pb[:, :3].min(0), pb[:, :3].max(0))
    d, _ = cKDTree(pb[:, :3]).query(pa[:, :3])
    c = (pa[:, 0] >= a.corridor_x[0]) & (pa[:, 0] <= a.corridor_x[1]) & (abs(pa[:, 1]) < a.corridor_halfwidth)
    for n, m in (('all', np.ones(len(d), bool)), ('corridor', c), ('rest', ~c)):
        x = d[m]
        print(n, m.sum(), 'med %.3f p90 %.3f p99 %.3f >0.2: %.2f%%' % (np.median(x), *np.percentile(x, [90, 99]), 100 * (x > 0.2).mean()))


if __name__ == '__main__':
    main()
