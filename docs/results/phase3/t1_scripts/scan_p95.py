#!/usr/bin/env python3
"""95th percentile of point range (0.5..50 m) per LiDAR scan vs GT floor segment. usage: scan_p95.py <bag> <floors.csv> <out.csv>"""
import sys, csv, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
bag, fl, out = sys.argv[1:4]
rows = list(csv.DictReader(open(fl))); ft = np.array([float(r['t']) for r in rows])
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
w = csv.writer(open(out, 'w')); w.writerow(['t', 'p95', 'p50', 'segment'])
while r.has_next():
    tp, d, _ = r.read_next()
    if tp != '/lidar/points': continue
    m = deserialize_message(d, PointCloud2); t = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
    p = pc2.read_points_numpy(m, field_names=['x', 'y', 'z']); p = p[np.isfinite(p).all(1)]
    rg = np.linalg.norm(p, axis=1); rg = rg[(rg > 0.5) & (rg < 50)]
    seg = rows[int(np.argmin(abs(ft-t)))]['segment_type']
    w.writerow([f'{t:.2f}', f'{np.percentile(rg,95):.3f}', f'{np.median(rg):.3f}', seg])
