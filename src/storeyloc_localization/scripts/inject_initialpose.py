#!/usr/bin/env python3
"""Kidnap trial helper: publish ONE wrong /initialpose (floor frame, map frame id) when the sim clock reaches `t`.
Also publishes a JSON line on /coordinator/event (type 'kidnap') so that the recorder logs the exact injection time.
Also publishes the same pose on /coordinator/force_pose (frame_id floor_<floor>) so that the coordinator's belief (last good pose) is
the wrong pose too (kidnap emulation; the coordinator subscribes only with allow_force_pose).
Parameters: t, x, y, z, yaw, floor (use_sim_time true).
"""
import json, math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String


class Inject(Node):
    def __init__(self):
        super().__init__('inject_initialpose')
        self.t = self.declare_parameter('t', 0.0).value
        self.x = self.declare_parameter('x', 0.0).value
        self.y = self.declare_parameter('y', 0.0).value
        self.z = self.declare_parameter('z', 0.0).value
        self.yaw = self.declare_parameter('yaw', 0.0).value
        self.floor = self.declare_parameter('floor', 0).value
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.force = self.create_publisher(PoseWithCovarianceStamped, '/coordinator/force_pose', 10)
        self.ev = self.create_publisher(String, '/coordinator/event', 10)
        self.done = False
        self.create_timer(0.02, self.tick)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.done or now < self.t:
            return
        self.done = True
        m = PoseWithCovarianceStamped()
        m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'map'
        m.pose.pose.position.x = self.x; m.pose.pose.position.y = self.y; m.pose.pose.position.z = self.z
        m.pose.pose.orientation.z = math.sin(self.yaw / 2); m.pose.pose.orientation.w = math.cos(self.yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.25; m.pose.covariance[35] = 0.07
        self.pub.publish(m)
        f = PoseWithCovarianceStamped(); f.header = m.header; f.header.frame_id = 'floor_%d' % self.floor; f.pose = m.pose
        self.force.publish(f)
        s = String(); s.data = json.dumps(dict(t=round(now, 3), type='kidnap', text='injected wrong initialpose (%.3f, %.3f, yaw %.3f)' % (self.x, self.y, self.yaw)))
        self.ev.publish(s)
        self.get_logger().info('injected kidnap at sim %.3f: %s' % (now, s.data))


def main():
    rclpy.init(); n = Inject()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
