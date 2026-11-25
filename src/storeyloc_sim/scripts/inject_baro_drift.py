#!/usr/bin/env python3
"""Offline barometer drift injection (Gazebo's air_pressure sensor ignores dynamic_bias_*).

Copies a rosbag2 (mcap) and adds to /air_pressure.fluid_pressure
  * an Ornstein-Uhlenbeck bias (stationary stddev --sigma Pa, correlation time --tau s, fixed --seed), and
  * one deterministic step of --step-pa Pa, ramped in linearly over --step-ramp s starting at --step-t0
    (seconds on the header-stamp clock; pass an absolute stamp-time via --step-t0).
All other topics are copied unchanged (same bytes, same record times) except those in --drop.
Also writes the injected bias time series CSV (t, ou_bias_pa, step_pa, total_pa).
usage: inject_baro_drift.py IN_BAG_DIR OUT_BAG_DIR OUT_CSV [--sigma 6 --tau 120 --seed 7 --step-pa 6 --step-t0 T --step-ramp 10 --drop /rgbd/image ...]
"""
import argparse, math, os, shutil
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import FluidPressure


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('inp'); ap.add_argument('out'); ap.add_argument('csv')
    ap.add_argument('--sigma', type=float, default=6.0)
    ap.add_argument('--tau', type=float, default=120.0)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--step-pa', type=float, default=6.0)
    ap.add_argument('--step-t0', type=float, required=True, help='step start, header-stamp seconds')
    ap.add_argument('--step-ramp', type=float, default=10.0)
    ap.add_argument('--drop', nargs='*', default=['/rgbd/image', '/rgbd/depth_image', '/rgbd/camera_info'])
    a = ap.parse_args()
    if os.path.exists(a.out):
        shutil.rmtree(a.out)
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=a.inp, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    wr = rosbag2_py.SequentialWriter()
    wr.open(rosbag2_py.StorageOptions(uri=a.out, storage_id='mcap', storage_preset_profile='zstd_fast'),
            rosbag2_py.ConverterOptions('', ''))
    for t in rd.get_all_topics_and_types():
        if t.name not in a.drop:
            wr.create_topic(t)
    rng = np.random.default_rng(a.seed)
    b = rng.normal(0.0, a.sigma)   # stationary start
    tprev = None
    rows = []
    counts = {}
    while rd.has_next():
        topic, data, ts = rd.read_next()
        if topic in a.drop:
            continue
        counts[topic] = counts.get(topic, 0) + 1
        if topic == '/air_pressure':
            m = deserialize_message(data, FluidPressure)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if tprev is not None:
                dt = t - tprev
                phi = math.exp(-dt / a.tau)
                b = phi * b + a.sigma * math.sqrt(1 - phi * phi) * rng.normal()
            tprev = t
            step = a.step_pa * min(1.0, max(0.0, (t - a.step_t0) / a.step_ramp))
            m.fluid_pressure += b + step
            rows.append((t, b, step, b + step))
            data = serialize_message(m)
        wr.write(topic, data, ts)
    del wr
    with open(a.csv, 'w') as f:
        f.write('t,ou_bias_pa,step_pa,total_pa\n')
        for r in rows:
            f.write('%.6f,%.4f,%.4f,%.4f\n' % r)
    print('counts', counts)


if __name__ == '__main__':
    main()
