#!/usr/bin/env python3
"""Compute playback start for a recording.

usage: prep_start.py <recording_dir> [--sim_time T] [--margin 2.0]
Default start sim time = end of the floors.csv 'settle' segment + margin.
Prints shell-friendly lines: START_SIM, START_OFFSET (seconds from bag start, for
`ros2 bag play --start-offset`), INIT_X/Y/Z/YAW (ground-truth pose of base_link at start; only used to seed the
localizer's initial pose, never fed during run).
Run with: source /opt/ros/jazzy/setup.bash
"""
import argparse, os, math
import numpy as np
import rosbag2_py, yaml
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('rec'); ap.add_argument('--sim_time', type=float)
    ap.add_argument('--margin', type=float, default=2.0)
    a = ap.parse_args()
    fl = np.genfromtxt(os.path.join(a.rec, 'floors.csv'), delimiter=',', names=True, dtype=None, encoding=None)
    settle = fl[fl['segment_type'] == 'settle']
    t_start = a.sim_time if a.sim_time is not None else (float(settle['t'].max()) if len(settle) else float(fl['t'][0])) + a.margin
    gt = np.loadtxt(os.path.join(a.rec, 'groundtruth.tum'))
    i = int(np.argmin(abs(gt[:, 0] - t_start)))
    x, y, z, qx, qy, qz, qw = gt[i, 1:8]
    yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
    meta = yaml.safe_load(open(os.path.join(a.rec, 'bag', 'metadata.yaml')))['rosbag2_bagfile_information']
    bag_start = meta['starting_time']['nanoseconds_since_epoch'] * 1e-9
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(a.rec, 'bag'), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/clock']))
    off = None
    while r.has_next():
        _, d, t = r.read_next()
        c = deserialize_message(d, Clock).clock
        if c.sec + c.nanosec * 1e-9 >= t_start:
            off = t * 1e-9 - bag_start; break
    if off is None:
        raise SystemExit('start time beyond end of /clock')
    print(f'START_SIM={t_start:.3f}\nSTART_OFFSET={off:.3f}\nINIT_X={x:.4f}\nINIT_Y={y:.4f}\nINIT_Z={z:.4f}\nINIT_YAW={yaw:.5f}')


if __name__ == '__main__':
    main()
