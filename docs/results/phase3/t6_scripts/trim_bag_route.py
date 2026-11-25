#!/usr/bin/env python3
"""usage: trim_bag_route.py <src_bag> <dst_bag> [offset_s=1.0]
Finds the end of the driver's 'settle' phase from /scenario/state (run-start signal, no ground truth) and calls the
original trim_bag.py with T0 = route_start_sim_time + offset. /scenario/state is stamped with wall record time, so it is
mapped to sim time through the header stamp of the /imu message recorded at the same time."""
import struct, sys, bisect, subprocess, os
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

src, dst = sys.argv[1], sys.argv[2]
off = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0

def rd(topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=src, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        yield r.read_next()

first = None
for _, d, t in rd(['/scenario/state']):
    if '"settle"' not in deserialize_message(d, String).data:
        first = t; break
assert first is not None, 'no non-settle state found'
rec, st = [], []
for _, d, t in rd(['/imu']):
    sec, ns = struct.unpack_from('<iI', d, 4); rec.append(t); st.append(sec + ns * 1e-9)
    if t > first + 2e9: break
i = bisect.bisect(rec, first)
route_start = st[i - 1]
T0 = route_start + off
print('route start (sim s) %.3f, trim T0 %.3f' % (route_start, T0))
orig = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../phase1_strataslam/scripts/trim_bag.py')
subprocess.check_call([sys.executable, orig, src, dst, '%.3f' % T0])
