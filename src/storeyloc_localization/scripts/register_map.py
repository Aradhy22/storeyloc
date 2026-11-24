#!/usr/bin/env python3
"""Register a SLAM map to the world frame from keyframes + ground truth, and transform a PCD.

Fits two T_world_map (p_world = T * p_map) using the MAPPING run's ground truth, the way a survey
would register a map to the building:
  umeyama : SE3 (no scale) least-squares fit of keyframe positions to GT positions interpolated at
            keyframe times (all keyframes).
  firstkf : GT_pose(t_kf0) * inverse(KF0_pose_map)  (first keyframe only, GT orientation slerped).

keyframes.csv columns: idx, stamp_ns, ?, x, y, z, qx, qy, qz, qw (as written by the map builder).

usage: register_map.py --keyframes <keyframes.csv> --gt <groundtruth.tum> --out_prefix <prefix>
                       [--pcd_in map.pcd --pcd_out map_world.pcd --use umeyama|firstkf]
Writes <prefix>_umeyama.txt and <prefix>_firstkf.txt (4x4). Needs numpy, scipy.
"""
import argparse
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp


def T4(Rm, p):
    M = np.eye(4); M[:3, :3] = Rm; M[:3, 3] = p
    return M


def read_pcd(path):
    with open(path, 'rb') as f:
        h = []
        while True:
            l = f.readline(); h.append(l)
            if l.startswith(b'DATA'):
                break
        n = int([x for x in h if x.startswith(b'POINTS')][0].split()[1])
        nf = len([x for x in h if x.startswith(b'FIELDS')][0].split()[1:])
        a = np.frombuffer(f.read(), dtype=np.float32).reshape(n, nf).astype(np.float64)
    return a, h


def write_pcd(path, a, h):
    with open(path, 'wb') as f:
        for l in h:
            f.write(l)
        f.write(a.astype(np.float32).tobytes())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--keyframes', required=True)
    ap.add_argument('--gt', required=True)
    ap.add_argument('--out_prefix', required=True)
    ap.add_argument('--pcd_in'); ap.add_argument('--pcd_out')
    ap.add_argument('--use', choices=['umeyama', 'firstkf'], default='umeyama')
    a = ap.parse_args()
    kf = np.loadtxt(a.keyframes, delimiter=',', skiprows=1)
    gt = np.loadtxt(a.gt)
    t = kf[:, 1] * 1e-9
    g = np.array([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2, 3)]).T
    sl = Slerp(gt[:, 0], R.from_quat(gt[:, 4:8]))
    P = kf[:, 3:6]
    mp, mg = P.mean(0), g.mean(0)
    H = (P - mp).T @ (g - mg)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    Rm = Vt.T @ D @ U.T
    Tu = T4(Rm, mg - Rm @ mp)
    res = g - (P @ Rm.T + Tu[:3, 3])
    print('umeyama resid rmse', np.sqrt((res ** 2).sum(1).mean()))
    Tk0 = T4(R.from_quat(kf[0, 6:10]).as_matrix(), kf[0, 3:6])
    Tg0 = T4(sl(t[0]).as_matrix(), g[0])
    Tf = Tg0 @ np.linalg.inv(Tk0)
    Ts = {'umeyama': Tu, 'firstkf': Tf}
    for n, M in Ts.items():
        np.savetxt(f'{a.out_prefix}_{n}.txt', M, fmt='%.9f')
        print(n, 'xyz', M[:3, 3], 'yaw deg', np.degrees(R.from_matrix(M[:3, :3]).as_euler('zyx')), '\n', M)
    Dm = np.linalg.inv(Tu) @ Tf
    print('diff trans', np.linalg.norm(Tu[:3, 3] - Tf[:3, 3]), 'rot deg',
          np.degrees(np.linalg.norm(R.from_matrix(Dm[:3, :3]).as_rotvec())))
    Pf = P @ Tf[:3, :3].T + Tf[:3, 3]
    print('firstkf kf pos rmse vs gt', np.sqrt(((Pf - g) ** 2).sum(1).mean()))
    print('gt t0', t[0], g[0])
    if a.pcd_in and a.pcd_out:
        M = Ts[a.use]
        pts, h = read_pcd(a.pcd_in)
        w = pts.copy(); w[:, :3] = pts[:, :3] @ M[:3, :3].T + M[:3, 3]
        write_pcd(a.pcd_out, w, h)
        print(f'wrote {a.pcd_out} ({len(w)} pts, {a.use})')


if __name__ == '__main__':
    main()
