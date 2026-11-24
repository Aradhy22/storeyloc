#!/usr/bin/env python3
"""Stand-in map server: publish a binary xyz PCD on /map (PointCloud2, transient_local, frame 'map').
usage: publish_map_pcd.py <map.pcd> [--frame map]
"""
import argparse, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


def read_pcd(path):
    with open(path, 'rb') as f:
        hdr = {}
        while True:
            l = f.readline().decode().strip()
            if l.startswith('DATA'):
                assert l.split()[1] == 'binary'; break
            k, *v = l.split(); hdr[k] = v
        fields = hdr['FIELDS']; assert fields[:3] == ['x', 'y', 'z']
        n = int(hdr['POINTS'][0]); nf = len(fields)
        return np.frombuffer(f.read(n * nf * 4), dtype='<f4').reshape(n, nf)[:, :3].copy()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('pcd'); ap.add_argument('--frame', default='map')
    a = ap.parse_args()
    pts = read_pcd(a.pcd)
    rclpy.init(); n = Node('map_pcd_publisher')
    pub = n.create_publisher(PointCloud2, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                             reliability=ReliabilityPolicy.RELIABLE))
    m = PointCloud2(); m.header.frame_id = a.frame; m.height = 1; m.width = len(pts)
    m.fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1) for i, k in enumerate('xyz')]
    m.point_step = 12; m.row_step = 12 * len(pts); m.is_dense = True; m.data = pts.tobytes()
    pub.publish(m); n.get_logger().info(f'published {len(pts)} pts on /map')
    rclpy.spin(n)


if __name__ == '__main__':
    main()
