#!/usr/bin/env python3
"""Visualisation helper for a live localization replay (RViz only; never feeds the localizer).

Publishes, all in frame 'map':
  /viz/map        the localization map (PointCloud2, latched)
  /viz/gt_path    ground-truth path up to the current sim time (red in the RViz config)
  /viz/est_path   estimated path accumulated from /pcl_pose (green)
  /viz/error      text marker with the current position error vs ground truth
  TF map->base_link from /pcl_pose, so the live scan is drawn where the localizer thinks the robot is
Ground truth is read from groundtruth.tum on disk and used ONLY for display.

usage: viz_localization.py <map.pcd> <groundtruth.tum> [--map_to_world 4x4.txt]
"""
import argparse
import bisect
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster


def read_pcd_xyz(path):
    with open(path, 'rb') as f:
        hdr = {}
        while True:
            line = f.readline().decode().strip()
            if line.startswith('DATA'):
                assert line.split()[1] == 'binary', 'only binary PCD supported'
                break
            k, *v = line.split()
            hdr[k] = v
        fields = hdr['FIELDS']
        sizes = [int(s) for s in hdr['SIZE']]
        assert all(s == 4 for s in sizes) and fields[:3] == ['x', 'y', 'z']
        n = int(hdr['POINTS'][0])
        return np.frombuffer(f.read(n * len(fields) * 4), dtype='<f4').reshape(n, len(fields))[:, :3].copy()


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Viz(Node):
    def __init__(self, a):
        super().__init__('viz_localization', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
        gt = np.loadtxt(a.gt)
        T = np.loadtxt(a.map_to_world) if a.map_to_world else np.eye(4)
        Tinv = np.linalg.inv(T)  # world -> map, to draw GT in the map frame
        p = np.c_[gt[:, 1:4], np.ones(len(gt))] @ Tinv.T
        self.gt_t, self.gt_xyz, self.gt_q = gt[:, 0], p[:, :3], gt[:, 4:8]
        self.idx = 0

        pts = read_pcd_xyz(a.map)
        if a.display_zmax is not None:  # display only: hide the ceiling so the paths stay visible from above
            pts = pts[pts[:, 2] < a.display_zmax]
        m = PointCloud2()
        m.header.frame_id = 'map'
        m.height, m.width = 1, len(pts)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
        m.point_step, m.row_step, m.is_dense = 12, 12 * len(pts), True
        m.data = pts.astype('<f4').tobytes()
        self.create_publisher(PointCloud2, '/viz/map', latched()).publish(m)
        self.get_logger().info(f'map: {len(pts)} points')

        self.gt_pub = self.create_publisher(Path, '/viz/gt_path', latched())
        self.est_pub = self.create_publisher(Path, '/viz/est_path', latched())
        self.err_pub = self.create_publisher(Marker, '/viz/error', 10)
        self.tf = TransformBroadcaster(self)
        self.gt_path = Path(); self.gt_path.header.frame_id = 'map'
        self.est_path = Path(); self.est_path.header.frame_id = 'map'
        self.errs = []
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/pcl_pose', self.on_pose, latched())

    def on_clock(self, msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        changed = False
        while self.idx < len(self.gt_t) and self.gt_t[self.idx] <= t:
            if self.idx % 5 == 0:  # 10 Hz is plenty for drawing
                ps = PoseStamped(); ps.header.frame_id = 'map'
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, self.gt_xyz[self.idx])
                ps.pose.orientation.w = 1.0
                self.gt_path.poses.append(ps); changed = True
            self.idx += 1
        if changed:
            self.gt_path.header.stamp = msg.clock
            self.gt_pub.publish(self.gt_path)

    def on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = msg.header.stamp, 'map', 'base_link'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p.position.x, p.position.y, p.position.z
        tf.transform.rotation = p.orientation
        self.tf.sendTransform(tf)
        ps = PoseStamped(); ps.header = msg.header; ps.pose = p
        self.est_path.poses.append(ps); self.est_path.header.stamp = msg.header.stamp
        self.est_pub.publish(self.est_path)
        # error vs GT (linear interpolation at the pose stamp)
        i = bisect.bisect_left(self.gt_t, t)
        if 0 < i < len(self.gt_t):
            w = (t - self.gt_t[i - 1]) / (self.gt_t[i] - self.gt_t[i - 1])
            g = (1 - w) * self.gt_xyz[i - 1] + w * self.gt_xyz[i]
            e = float(np.linalg.norm(np.array([p.position.x, p.position.y, p.position.z]) - g))
            self.errs.append(e)
            rmse = float(np.sqrt(np.mean(np.square(self.errs))))
            mk = Marker(); mk.header.frame_id = 'map'; mk.header.stamp = msg.header.stamp
            mk.ns, mk.id, mk.type, mk.action = 'err', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = p.position.x, p.position.y, p.position.z + 2.0
            mk.pose.orientation.w = 1.0
            mk.scale.z = 0.8
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 1.0, 1.0, 1.0
            mk.text = f'error {100 * e:.1f} cm   (RMSE so far {100 * rmse:.1f} cm)'
            self.err_pub.publish(mk)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map'); ap.add_argument('gt'); ap.add_argument('--map_to_world', default='')
    ap.add_argument('--display_zmax', type=float, default=2.2,
                    help='drop map points above this z from the DISPLAY only (default 2.2 m: hides the ceiling)')
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    n = Viz(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
