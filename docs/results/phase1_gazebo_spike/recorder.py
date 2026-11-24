#!/usr/bin/env python3
"""Drives elevator 0 -> 3.5 -> 0 with min-jerk ramps and logs GT z, pressure, IMU az to CSV (sim-time stamps)."""
import csv, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, FluidPressure
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64

H, REST, RAMP = 3.5, 10.0, 12.0
def mj(s):  # minimum-jerk
    s = min(max(s, 0.0), 1.0); return 10*s**3 - 15*s**4 + 6*s**5

class Rec(Node):
    def __init__(s):
        super().__init__('recorder')
        s.f = open('ride.csv', 'w', newline=''); s.w = csv.writer(s.f)
        s.w.writerow(['t_sim', 'src', 'value', 'cmd'])
        s.cmd = 0.0
        s.pub = s.create_publisher(Float64, '/elevator/cmd_pos', 10)
        s.create_subscription(Odometry, '/rig/odom', lambda m: s.log(m.header.stamp, 'gt_z', m.pose.pose.position.z), qos_profile_sensor_data)
        s.create_subscription(FluidPressure, '/air_pressure', lambda m: s.log(m.header.stamp, 'p', m.fluid_pressure), qos_profile_sensor_data)
        s.create_subscription(Imu, '/imu', lambda m: s.log(m.header.stamp, 'imu_az', m.linear_acceleration.z), qos_profile_sensor_data)
        s.t0 = time.monotonic(); s.create_timer(0.004, s.tick)
    def log(s, st, src, v): s.w.writerow([st.sec + st.nanosec*1e-9, src, repr(v), s.cmd])
    def tick(s):
        t = time.monotonic() - s.t0
        if t < REST: c = 0.0
        elif t < REST+RAMP: c = H*mj((t-REST)/RAMP)
        elif t < 2*REST+RAMP: c = H
        elif t < 2*REST+2*RAMP: c = H*(1-mj((t-2*REST-RAMP)/RAMP))
        else: c = 0.0
        s.cmd = c; s.pub.publish(Float64(data=c))
        if t > 3*REST+2*RAMP: s.f.close(); rclpy.shutdown()

rclpy.init(); n = Rec()
try: rclpy.spin(n)
except Exception: pass
