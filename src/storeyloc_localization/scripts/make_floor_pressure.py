#!/usr/bin/env python3
"""Per-floor reference air pressure of a StrataSLAM map, from the MAPPING bag (no ground truth).

usage: make_floor_pressure.py <map_dir> <mapping_bag_dir> [--out <map_dir>/storeyloc_floors.yaml] [--exclude_s 8]
For every map keyframe (floor assignment from the map: floor_NNN/keyframes.csv, stamp_ns in the bag's sim clock) the mean of
the /air_pressure samples within +-0.25 s is taken; keyframes within --exclude_s of a floor-transition keyframe
(transitions.yaml kf_before/kf_after) are dropped (robot is climbing / in the cabin). The floor reference is the MEDIAN over
the floor's keyframes. The YAML also stores the spread (MAD-based sigma), the sample count, and the margins between floors.
Run with: source /opt/ros/jazzy/setup.bash
Assumption (stated in the YAML): the ambient pressure at use time equals the one at mapping time (no weather drift).
"""
import argparse, os, glob
import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import FluidPressure


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_dir'); ap.add_argument('bag')
    ap.add_argument('--out'); ap.add_argument('--exclude_s', type=float, default=8.0)
    a = ap.parse_args()
    out = a.out or os.path.join(a.map_dir, 'storeyloc_floors.yaml')
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/air_pressure']))
    ts, ps = [], []
    while r.has_next():
        _, d, _ = r.read_next()
        m = deserialize_message(d, FluidPressure)
        ts.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); ps.append(m.fluid_pressure)
    ts, ps = np.array(ts), np.array(ps)
    man = yaml.safe_load(open(os.path.join(a.map_dir, 'manifest.yaml')))
    ids = sorted(int(f['id']) for f in man['floors'])
    kfs = {}
    for k in ids:
        rows = np.genfromtxt(os.path.join(a.map_dir, 'floor_%03d' % k, 'keyframes.csv'), delimiter=',', names=True)
        kfs[k] = (rows['id'].astype(int), rows['stamp_ns'] * 1e-9)
    tr = yaml.safe_load(open(os.path.join(a.map_dir, 'transitions.yaml')))['transitions']
    ttimes = []
    for t in tr:
        for k in ids:
            i, s = kfs[k]
            for kid in (t['kf_before'], t['kf_after']):
                if kid in set(i):
                    ttimes.append(float(s[list(i).index(kid)]))
    floors = []
    for k in ids:
        _, s = kfs[k]
        vals = []
        for t in s:
            if any(abs(t - tt) < a.exclude_s for tt in ttimes):
                continue
            m = np.abs(ts - t) < 0.25
            if m.any():
                vals.append(ps[m].mean())
        v = np.array(vals)
        med = float(np.median(v)); mad = float(1.4826 * np.median(np.abs(v - med)))
        floors.append(dict(floor=k, pressure_pa=med, sigma_pa=mad, n_keyframes=int(len(v)),
                           min_pa=float(v.min()), max_pa=float(v.max())))
        print('floor %d: median %.2f Pa, robust sigma %.2f Pa, range %.2f..%.2f (n=%d)' % (k, med, mad, v.min(), v.max(), len(v)))
    meds = np.array([f['pressure_pa'] for f in floors])
    gaps = np.diff(-meds)  # pressure falls with height
    print('floor-to-floor pressure differences [Pa]:', np.round(gaps, 2), '(= %s m at 12 Pa/m)' % np.round(gaps / 12.0, 2))
    doc = dict(note='Reference pressure per floor from the mapping run (median over keyframes of that floor). Floor-at-cold-start '
                    'assumes the ambient pressure now equals the one at mapping time (no weather drift).',
               source_bag=os.path.abspath(a.bag), floors=floors,
               min_adjacent_gap_pa=float(gaps.min()))
    yaml.safe_dump(doc, open(out, 'w'), sort_keys=False)
    print('wrote', out)


if __name__ == '__main__':
    main()
