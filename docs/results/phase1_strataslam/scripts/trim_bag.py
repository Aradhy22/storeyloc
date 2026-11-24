#!/usr/bin/env python3
"""Copy s04 bag -> s04_trimmed: header stamp >= T0 (sim s), drop /rig/odom (ground truth), /clock, /scenario/state,
and rewrite /tf_static so camera_link becomes an OPTICAL frame (StrataSLAM takes the image frame as optical:
x right, y down, z forward).  Record time of every message := its header stamp (sim time), tf_static at T0."""
import struct, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage

src, dst, T0 = sys.argv[1], sys.argv[2], float(sys.argv[3])
KEEP = ['/lidar/points', '/rgbd/image', '/rgbd/depth_image', '/rgbd/camera_info', '/imu', '/air_pressure']
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=src, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t for t in r.get_all_topics_and_types()}
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
for n in KEEP + ['/tf_static']:
    w.create_topic(rosbag2_py.TopicMetadata(id=0, name=n, type=types[n].type, serialization_format='cdr'))

# optical rotation: columns = optical x,y,z in base (x fwd,y left,z up) axes
R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
q = np.array([-0.5, 0.5, -0.5, 0.5])  # x y z w
x, y, z, wq = q
Rq = np.array([[1-2*(y*y+z*z), 2*(x*y-z*wq), 2*(x*z+y*wq)],
               [2*(x*y+z*wq), 1-2*(x*x+z*z), 2*(y*z-x*wq)],
               [2*(x*z-y*wq), 2*(y*z+x*wq), 1-2*(x*x+y*y)]])
assert np.allclose(R, Rq), (R, Rq)

t0ns = int(T0 * 1e9)
tfs = TFMessage()
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
while r.has_next():
    _, d, _ = r.read_next()
    m = deserialize_message(d, TFMessage)
    for t in m.transforms:
        if t.child_frame_id == 'camera_link':
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, q)
        t.header.stamp.sec, t.header.stamp.nanosec = 0, 0
        tfs.transforms.append(t)
w.write('/tf_static', serialize_message(tfs), t0ns)

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=src, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=KEEP))
n = skipped = 0
while r.has_next():
    topic, d, _ = r.read_next()
    sec, nsec = struct.unpack_from('<iI', d, 4)  # CDR LE: 4 byte encapsulation, then Header.stamp
    ns = sec * 10**9 + nsec
    if ns < t0ns:
        skipped += 1
        continue
    w.write(topic, d, ns)
    n += 1
print('written', n, 'skipped', skipped)
