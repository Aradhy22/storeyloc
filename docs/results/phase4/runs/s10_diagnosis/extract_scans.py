#!/usr/bin/env python3
"""Extract /lidar/points scans + ground-truth base poses (floor frame of the TRUE floor) of one recording for diag_score (P4-T7c-diag).

usage: extract_scans.py <recording dir> <out prefix> [--stride 4] [--dense lo,hi[,lo,hi...]]
Writes <out prefix>.scans.bin  (int32 n; per scan: float64 stamp, int32 npts, float32 xyz[npts*3], lidar frame, range-filtered 0.6..15 m like the scorer)
       <out prefix>.poses.csv  (idx,stamp,floor,in_transition,segment,x,y,z,yaw,yaw_rate)   GT base pose in the floor frame of the true floor
All scans in the --dense windows (sim stamps) are kept, otherwise every <stride>-th scan. Evaluation only: ground truth is used as the reference.
"""
import argparse, math, os, struct, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

WS = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../..'))


def yaw_of_q(qx, qy, qz, qw):
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('rec'); ap.add_argument('out'); ap.add_argument('--stride', type=int, default=4); ap.add_argument('--dense', default='')
    ap.add_argument('--prefix', default=os.path.join(WS, 'data/maps/p3_s06b_floor'))
    a = ap.parse_args()
    dense = [float(v) for v in a.dense.split(',')] if a.dense else []
    wins = list(zip(dense[0::2], dense[1::2]))
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (a.prefix, k)).reshape(4, 4) for k in range(3)}
    Ti = {k: np.linalg.inv(v) for k, v in Tw.items()}
    rot = {k: math.atan2(Tw[k][1, 0], Tw[k][0, 0]) for k in range(3)}
    gt = np.loadtxt(os.path.join(a.rec, 'groundtruth.tum'))
    fc = np.genfromtxt(os.path.join(a.rec, 'floors.csv'), delimiter=',', names=True, dtype=None, encoding=None)
    gyaw = np.unwrap(np.array([yaw_of_q(*r[4:8]) for r in gt]))
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(a.rec, 'bag'), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/lidar/points']))
    fb = open(a.out + '.scans.bin', 'wb'); fb.write(struct.pack('<i', 0))
    fp = open(a.out + '.poses.csv', 'w'); fp.write('idx,stamp,floor,in_transition,segment,x,y,z,yaw,yaw_rate\n')
    n_in = n_out = 0
    while r.has_next():
        _, d, _ = r.read_next()
        n_in += 1
        m = deserialize_message(d, PointCloud2)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        keep = (n_in - 1) % a.stride == 0 or any(lo <= t <= hi for lo, hi in wins)
        if not keep or t < gt[0, 0] or t > gt[-1, 0]:
            continue
        P = np.frombuffer(m.data, dtype=np.float32).reshape(-1, m.point_step // 4)[:, :3]
        rr = np.linalg.norm(P, axis=1)
        P = np.ascontiguousarray(P[np.isfinite(rr) & (rr >= 0.6) & (rr <= 15.0)], dtype=np.float32)
        j = int(np.argmin(abs(fc['t'] - t)))
        f = int(fc['true_floor'][j])
        p = np.array([np.interp(t, gt[:, 0], gt[:, k]) for k in (1, 2, 3)])
        yw = float(np.interp(t, gt[:, 0], gyaw))
        q = Ti[f] @ np.append(p, 1.0)
        yaw = yw - rot[f]
        k0 = int(np.searchsorted(gt[:, 0], t)); k1 = min(k0 + 5, len(gt) - 1); k0 = max(k1 - 10, 0)
        rate = float((gyaw[k1] - gyaw[k0]) / max(gt[k1, 0] - gt[k0, 0], 1e-6))
        fb.write(struct.pack('<di', t, len(P))); fb.write(P.tobytes())
        fp.write('%d,%.4f,%d,%d,%s,%.4f,%.4f,%.4f,%.5f,%.4f\n' % (n_out, t, f, int(fc['in_transition'][j]), fc['segment_type'][j], q[0], q[1], q[2],
                                                                  (yaw + math.pi) % (2 * math.pi) - math.pi, rate))
        n_out += 1
    fb.seek(0); fb.write(struct.pack('<i', n_out)); fb.close(); fp.close()
    print('%s: %d of %d scans written to %s.scans.bin' % (a.rec, n_out, n_in, a.out))


if __name__ == '__main__':
    main()
