#!/usr/bin/env python3
"""Keyframe list for a ground-truth survey map: one keyframe per lidar scan whenever the GT base_link
pose moved >= --dist (m) or rotated >= --angle_deg since the previous keyframe.

usage: make_survey_keyframes.py <recording_dir> <out_keyframes.csv> [--dist 1.0] [--angle_deg 15] [--session 0]
Output header matches StrataSLAM keyframes.csv: id,stamp_ns,session,x,y,z,qx,qy,qz,qw (world frame, base_link).
Run with: source /opt/ros/jazzy/setup.bash
"""
import argparse, os, struct
import numpy as np
import rosbag2_py


def qmul_angle(q0, q1):
    d = abs(float(np.dot(q0, q1)) / (np.linalg.norm(q0) * np.linalg.norm(q1)))
    return 2.0 * np.arccos(min(1.0, d))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('rec'); ap.add_argument('out')
    ap.add_argument('--dist', type=float, default=1.0)
    ap.add_argument('--angle_deg', type=float, default=15.0)
    ap.add_argument('--session', type=int, default=0)
    a = ap.parse_args()
    gt = np.loadtxt(os.path.join(a.rec, 'groundtruth.tum'))
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(a.rec, 'bag'), storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/lidar/points']))
    rows, last = [], None
    while r.has_next():
        _, d, _ = r.read_next()
        sec, nsec = struct.unpack_from('<iI', d, 4)   # CDR: 4-byte encapsulation header, then header.stamp
        t = sec + nsec * 1e-9
        if t < gt[0, 0] or t > gt[-1, 0]:
            continue
        i = min(max(np.searchsorted(gt[:, 0], t) - 1, 0), len(gt) - 2)
        al = (t - gt[i, 0]) / (gt[i + 1, 0] - gt[i, 0])
        p = (1 - al) * gt[i, 1:4] + al * gt[i + 1, 1:4]
        q0, q1 = gt[i, 4:8], gt[i + 1, 4:8]
        if np.dot(q0, q1) < 0:
            q1 = -q1
        q = (1 - al) * q0 + al * q1
        q /= np.linalg.norm(q)
        if last is not None:
            if (np.linalg.norm(p - last[0]) < a.dist
                    and np.degrees(qmul_angle(q, last[1])) < a.angle_deg):
                continue
        last = (p, q)
        rows.append((len(rows), sec * 10**9 + nsec, a.session, *p, *q))
    with open(a.out, 'w') as f:
        f.write('id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n')
        for row in rows:
            f.write('%d,%d,%d,%s\n' % (row[0], row[1], row[2], ','.join(repr(float(v)) for v in row[3:])))
    print('wrote %d keyframes to %s' % (len(rows), a.out))


if __name__ == '__main__':
    main()
