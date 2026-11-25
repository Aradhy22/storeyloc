#!/usr/bin/env python3
"""Baro-derived height (StrataSLAM's hypsometric formula, T=288.15) vs ground-truth z. usage: baro_vs_gt.py <bag> <gt.tum> t0 t1 step"""
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import FluidPressure
bag, gtf, t0, t1, st = sys.argv[1], sys.argv[2], *map(float, sys.argv[3:6])
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap' if False else ''), rosbag2_py.ConverterOptions('', ''))
P = []
while r.has_next():
    tp, d, _ = r.read_next()
    if tp == '/air_pressure':
        m = deserialize_message(d, FluidPressure); P.append((m.header.stamp.sec + m.header.stamp.nanosec*1e-9, m.fluid_pressure))
P = np.array(P); gt = np.loadtxt(gtf)
Rd, g, T = 287.05, 9.80665, 288.15
h = Rd*T/g*np.log(P[0,1]/P[:,1])
print('n', len(P), 'first stamp', P[0,0])
for t in np.arange(t0, t1, st):
    i = np.argmin(abs(P[:,0]-t)); j = np.argmin(abs(gt[:,0]-t))
    print(f"t={t:6.1f} baro_h={h[i]:6.3f} (rel to first) gt_z={gt[j,3]:6.3f}")
