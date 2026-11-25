#!/usr/bin/env python3
"""DEVELOPMENT ONLY: republish a TUM ground-truth file as /pcl_pose (PoseWithCovarianceStamped),
paced by the (sim) clock. Ground truth is NOT an allowed input of the real system; this stands in
for the localizer pose until one exists ("oracle position")."""
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class GtPosePub(Node):
    def __init__(self):
        super().__init__('gt_pose_pub')
        path = self.declare_parameter('tum_file', '').value
        self.topic = self.declare_parameter('topic', '/pcl_pose').value
        d = np.loadtxt(path)
        self.t, self.xyz, self.q = d[:, 0], d[:, 1:4], d[:, 4:8]
        self.pub = self.create_publisher(PoseWithCovarianceStamped, self.topic, 10)
        self.create_timer(0.05, self.tick)  # sim-time timer (use_sim_time:=true)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < self.t[0] or now > self.t[-1]:
            return
        m = PoseWithCovarianceStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.pose.position.x = float(np.interp(now, self.t, self.xyz[:, 0]))
        m.pose.pose.position.y = float(np.interp(now, self.t, self.xyz[:, 1]))
        m.pose.pose.position.z = float(np.interp(now, self.t, self.xyz[:, 2]))
        i = min(np.searchsorted(self.t, now), len(self.t) - 1)
        m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, \
            m.pose.pose.orientation.w = [float(v) for v in self.q[i]]
        self.pub.publish(m)


def main():
    rclpy.init(args=sys.argv)
    rclpy.spin(GtPosePub())


if __name__ == '__main__':
    main()
