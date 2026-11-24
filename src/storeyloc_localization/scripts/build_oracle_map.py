#!/usr/bin/env python3
"""Build an "oracle" map: /lidar/points accumulated with ground-truth poses.

usage: build_oracle_map.py <recording_dir> <floor_index> <out.pcd> [--voxel 0.1] [--t0 T --t1 T]

recording_dir contains bag/ (mcap), groundtruth.tum (base_link in world, sim time)
and floors.csv (t,true_floor,in_transition,segment_type).
Run with: source /opt/ros/jazzy/setup.bash
"""
import argparse, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

DT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('_a', '<f4'),
               ('i', '<f4'), ('_b', '<f4'), ('ring', '<u4'), ('_c', '<f4')])


def quat_to_R(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def interp_pose(gt, t):
    """gt: Nx8 (t x y z qx qy qz qw). Returns 4x4 or None if outside."""
    ts = gt[:, 0]
    if t < ts[0] or t > ts[-1]:
        return None
    i = min(max(np.searchsorted(ts, t) - 1, 0), len(ts) - 2)
    a = (t - ts[i]) / (ts[i+1] - ts[i])
    p = (1-a) * gt[i, 1:4] + a * gt[i+1, 1:4]
    q0, q1 = gt[i, 4:8], gt[i+1, 4:8]
    if np.dot(q0, q1) < 0:
        q1 = -q1
    q = (1-a) * q0 + a * q1  # nlerp, fine for 20 ms spacing
    T = np.eye(4); T[:3, :3] = quat_to_R(q); T[:3, 3] = p
    return T


def tf_to_T(tr):
    T = np.eye(4)
    q = tr.transform.rotation
    T[:3, :3] = quat_to_R(np.array([q.x, q.y, q.z, q.w]))
    t = tr.transform.translation
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def voxel_downsample(p, vox):
    """Centroid per voxel."""
    k = np.floor(p / vox).astype(np.int64)
    k -= k.min(0)
    dims = k.max(0) + 1
    key = (k[:, 0] * dims[1] + k[:, 1]) * dims[2] + k[:, 2]
    uniq, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    out = np.zeros((len(uniq), 3))
    for d in range(3):
        out[:, d] = np.bincount(inv, weights=p[:, d]) / cnt
    return out.astype(np.float32)


def write_pcd(path, pts):
    n = len(pts)
    hdr = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
           f"TYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    with open(path, 'wb') as f:
        f.write(hdr.encode())
        f.write(np.ascontiguousarray(pts, dtype='<f4').tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('recording_dir'); ap.add_argument('floor_index', type=int); ap.add_argument('out')
    ap.add_argument('--voxel', type=float, default=0.1)
    ap.add_argument('--t0', type=float, default=-np.inf)
    ap.add_argument('--t1', type=float, default=np.inf)
    ap.add_argument('--min_range', type=float, default=0.3)
    ap.add_argument('--max_range', type=float, default=99.0,
                    help='drop points at/over this range (sensor max-range returns)')
    ap.add_argument('--chunk_voxel', type=float, default=None,
                    help='intermediate voxel size while accumulating (default = voxel)')
    a = ap.parse_args()
    rec = a.recording_dir
    gt = np.loadtxt(os.path.join(rec, 'groundtruth.tum'))
    fl = np.genfromtxt(os.path.join(rec, 'floors.csv'), delimiter=',', names=True, dtype=None, encoding=None)
    ft, ffloor, ftrans = fl['t'], fl['true_floor'], fl['in_transition']

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(rec, 'bag'), storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/lidar/points', '/tf_static']))
    T_bl = None
    cv = a.chunk_voxel or a.voxel
    chunks, acc, nscan, nraw = [], [], 0, 0
    while r.has_next():
        tp, d, _ = r.read_next()
        if tp == '/tf_static':
            for tr in deserialize_message(d, TFMessage).transforms:
                if tr.header.frame_id == 'base_link' and tr.child_frame_id == 'lidar_link':
                    T_bl = tf_to_T(tr)
            continue
        if T_bl is None:
            sys.exit('no base_link->lidar_link in /tf_static before first scan')
        m = deserialize_message(d, PointCloud2)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t < a.t0 or t > a.t1:
            continue
        j = min(max(np.searchsorted(ft, t) - 1, 0), len(ft) - 1)
        if ffloor[j] != a.floor_index or ftrans[j]:
            continue
        T = interp_pose(gt, t)
        if T is None:
            continue
        arr = np.frombuffer(bytes(m.data), dtype=DT)
        p = np.stack([arr['x'], arr['y'], arr['z']], 1).astype(np.float64)
        nraw += len(p)
        fin = np.isfinite(p).all(1)
        p = p[fin]
        rng = np.linalg.norm(p, axis=1)
        p = p[(rng >= a.min_range) & (rng < a.max_range)]
        pw = p @ (T @ T_bl)[:3, :3].T + (T @ T_bl)[:3, 3]
        acc.append(pw); nscan += 1
        if nscan % 50 == 0:
            chunks.append(voxel_downsample(np.concatenate(acc), cv)); acc = []
    if acc:
        chunks.append(voxel_downsample(np.concatenate(acc), cv))
    if not chunks:
        sys.exit('no scans selected')
    pts = voxel_downsample(np.concatenate(chunks).astype(np.float64), a.voxel)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    write_pcd(a.out, pts)
    print(f'scans used: {nscan}, raw points: {nraw}, map points: {len(pts)}, voxel {a.voxel}')
    print('bbox min', pts.min(0).round(2), 'max', pts.max(0).round(2))


if __name__ == '__main__':
    main()
