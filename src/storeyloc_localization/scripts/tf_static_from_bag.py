#!/usr/bin/env python3
"""Publish the /tf_static transforms recorded in a bag as latched (transient_local) messages and stay alive.

`ros2 bag play --start-offset` skips the /tf_static messages recorded at the very start of the bag; nodes that need the
sensor extrinsics (storeyloc_vio) would wait forever. usage: tf_static_from_bag.py <bag_dir> [--ros-args -p use_sim_time:=true]"""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from rclpy.serialization import deserialize_message
import rosbag2_py
from tf2_msgs.msg import TFMessage


def read_static(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    out = {}
    while r.has_next():
        _, d, _ = r.read_next()
        for t in deserialize_message(d, TFMessage).transforms:
            out[(t.header.frame_id, t.child_frame_id)] = t
    return list(out.values())


def main():
    tfs = read_static(sys.argv[1])
    rclpy.init(args=sys.argv[2:])
    n = Node('tf_static_from_bag')
    pub = n.create_publisher(TFMessage, '/tf_static', QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    msg = TFMessage(); msg.transforms = tfs
    pub.publish(msg)
    n.get_logger().info('published %d static transforms from the bag: %s' % (
        len(tfs), ', '.join(f'{t.header.frame_id}->{t.child_frame_id}' for t in tfs)))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
