#!/usr/bin/env python3
"""Evaluate vo_traj.tum / vo_stats.csv against ground truth with the evo library (run with .venv-eval/bin/python).

usage: eval_vo.py <groundtruth.tum> <out_dir> [--t-max-diff 0.02]

Reports (written to <out_dir>/eval.json and printed):
  * whole-run chained ATE (SE3-aligned and unaligned: the VO start is anchored at the GT pose) and RPE (1 m, 10 m)
  * status fractions overall / inside / outside the grey corridor (GT pose in x 3..19, |y|<1.4, z<1.75)
  * segment-wise numbers: the timeline is cut at every corridor entry/exit and at every VO re-initialisation (chain
    break); LOST frames are dropped; each segment is re-anchored at its first GT pose (ATE 'anchored'), also SE3-aligned
    ATE; RPE pairs never cross segment boundaries and are pooled (RMS) over all NON-corridor segments.
"""
import json
import sys

import numpy as np
from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface

MIN_SE3_PATH_M = 1.0
CORR = dict(x0=3.0, x1=19.0, y=1.4, zmax=1.75)


def in_corridor(p):
    return (CORR['x0'] <= p[:, 0]) & (p[:, 0] <= CORR['x1']) & (np.abs(p[:, 1]) < CORR['y']) & (p[:, 2] < CORR['zmax'])


def sub(traj, mask):
    return PoseTrajectory3D(traj.positions_xyz[mask], traj.orientations_quat_wxyz[mask], traj.timestamps[mask])


def ape(ref, est, align):
    m = metrics.APE(metrics.PoseRelation.translation_part)
    e = est.__class__(est.positions_xyz.copy(), est.orientations_quat_wxyz.copy(), est.timestamps.copy())
    if align == 'se3':
        e.align(ref, correct_scale=False)
    elif align == 'origin':
        e.align_origin(ref)
    m.process_data((ref, e))
    return m.error


def rpe_err(ref, est, delta, rot):
    rel = metrics.PoseRelation.rotation_angle_deg if rot else metrics.PoseRelation.translation_part
    m = metrics.RPE(rel, delta, metrics.Unit.meters, 0.1, False)
    try:
        m.process_data((ref, est))
    except Exception:
        return np.array([])
    return m.error


def rms(a):
    return float(np.sqrt(np.mean(np.square(a)))) if len(a) else float('nan')


def path_len(t):
    p = t.positions_xyz
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))) if len(p) > 1 else 0.0


CHI2_3DOF_997 = 14.16  # chi-square(3 dof) quantile at 99.73 % (the "3 sigma" gate)


def _poses(pos, quat_wxyz):
    n = len(pos)
    T = np.tile(np.eye(4), (n, 1, 1))
    w, x, y, z = quat_wxyz.T
    T[:, 0, 0] = 1 - 2 * (y * y + z * z); T[:, 0, 1] = 2 * (x * y - z * w); T[:, 0, 2] = 2 * (x * z + y * w)
    T[:, 1, 0] = 2 * (x * y + z * w); T[:, 1, 1] = 1 - 2 * (x * x + z * z); T[:, 1, 2] = 2 * (y * z - x * w)
    T[:, 2, 0] = 2 * (x * z - y * w); T[:, 2, 1] = 2 * (y * z + x * w); T[:, 2, 2] = 1 - 2 * (x * x + y * y)
    T[:, :3, 3] = pos
    return T


def gt_at(gt, times):
    """GT base poses interpolated at `times` (linear position, normalised-lerp quaternion)."""
    i = np.clip(np.searchsorted(gt.timestamps, times) - 1, 0, len(gt.timestamps) - 2)
    a = ((times - gt.timestamps[i]) / (gt.timestamps[i + 1] - gt.timestamps[i]))[:, None]
    p = (1 - a) * gt.positions_xyz[i] + a * gt.positions_xyz[i + 1]
    q0, q1 = gt.orientations_quat_wxyz[i], gt.orientations_quat_wxyz[i + 1]
    q1 = np.where((q0 * q1).sum(1, keepdims=True) < 0, -q1, q1)
    q = (1 - a) * q0 + a * q1
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    return _poses(p, q), p


def load_Tbc(out_dir):
    """Base->optical camera transform actually used by vo_bag_tool (meta.json); fall back to the original recordings'
    constants (identity-rotation tf + R_link_opt, translation 0.2 0 0.1) for result directories without meta.json."""
    try:
        with open(f'{out_dir}/meta.json') as f:
            return np.array(json.load(f)['T_base_camera_optical'], float)
    except (FileNotFoundError, KeyError):
        print('warning: no meta.json with T_base_camera_optical in', out_dir, '- using the original-recording constants')
        R_link_opt = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
        Tbc = np.eye(4); Tbc[:3, :3] = R_link_opt; Tbc[:3, 3] = [0.2, 0.0, 0.1]
        return Tbc


def consistency(gt, est, stats_rows, out, out_dir):
    """Frame-to-frame translation error vs GT, normalised by the reported translational covariance (NEES, 3 dof).

    For consecutive frames (i-1, i): relative camera motion T_rel = T_c^-1 T_b(i-1)^-1 T_b(i) T_c from the VO chain and
    from GT (GT interpolated at the image stamps; T_c = base->optical camera, the same constant the tool uses); the
    error e = translation part of T_rel_vo^-1 T_rel_gt (current camera axes, matches the right-perturbation
    covariance). NEES = e^T C^-1 e with C = cov_prev_curr translation block reported by the VO. LOST frames carry no
    claim and are skipped."""
    Tbc = load_Tbc(out_dir)
    Tbc_inv = np.linalg.inv(Tbc)
    t = est.timestamps
    Tv = _poses(est.positions_xyz, est.orientations_quat_wxyz)
    Tg, pg = gt_at(gt, t)
    st = stats_rows['status']
    corr = in_corridor(pg)
    C = np.zeros((len(t), 3, 3))
    for k, (a, b) in enumerate([(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)]):
        col = stats_rows[['c00', 'c01', 'c02', 'c11', 'c12', 'c22'][k]]
        C[:, a, b] = col; C[:, b, a] = col
    rows = []
    for i in range(1, len(t)):
        if st[i] == 'LOST' or t[i] - t[i - 1] > 0.2:
            continue
        rv = Tbc_inv @ np.linalg.inv(Tv[i - 1]) @ Tv[i] @ Tbc
        rg = Tbc_inv @ np.linalg.inv(Tg[i - 1]) @ Tg[i] @ Tbc
        e = (np.linalg.inv(rv) @ rg)[:3, 3]
        nees = float(e @ np.linalg.solve(C[i], e))
        rows.append((st[i], bool(corr[i]), nees, float(np.linalg.norm(e)), float(np.sqrt(np.trace(C[i]) / 3)),
                     float(np.linalg.norm(rg[:3, 3]))))
    res = {}
    def grp(name, sel):
        r = [x for x in rows if sel(x)]
        if not r:
            res[name] = {'n': 0}
            return
        nees = np.array([x[2] for x in r])
        res[name] = {'n': len(r), 'frac_nees_gt_3sigma_gate': float(np.mean(nees > CHI2_3DOF_997)),
                     'median_nees': float(np.median(nees)), 'median_err_cm': 100 * float(np.median([x[3] for x in r])),
                     'median_sigma_cm': 100 * float(np.median([x[4] for x in r])),
                     'median_gt_step_cm': 100 * float(np.median([x[5] for x in r]))}
    for cname, cv in (('corridor', True), ('outside', False)):
        for sname in ('OK', 'DEGRADED'):
            grp(f'{cname}/{sname}', lambda x, cv=cv, sname=sname: x[1] == cv and x[0] == sname)
        grp(f'{cname}/OK+DEGRADED', lambda x, cv=cv: x[1] == cv)
    out['consistency_frame_to_frame'] = res


def main():
    gt_path, out = sys.argv[1], sys.argv[2]
    tmd = float(sys.argv[sys.argv.index('--t-max-diff') + 1]) if '--t-max-diff' in sys.argv else 0.02
    gt = file_interface.read_tum_trajectory_file(gt_path)
    est = file_interface.read_tum_trajectory_file(f'{out}/vo_traj.tum')
    stats = np.genfromtxt(f'{out}/vo_stats.csv', delimiter=',', names=True, dtype=None, encoding=None)
    ref, est = sync.associate_trajectories(gt, est, max_diff=tmd)
    # stats rows aligned to the associated est stamps
    idx = {round(t, 6): i for i, t in enumerate(stats['stamp'])}
    rows = np.array([idx[round(t, 6)] for t in est.timestamps])
    status = stats['status'][rows]
    reinit = stats['reinit'][rows].astype(bool)
    ms = stats['ms'][rows]
    corr = in_corridor(ref.positions_xyz)
    res = {'frames': int(len(rows)), 'corridor_definition': CORR}

    # ---- status fractions and timing
    def frac(mask):
        n = int(mask.sum())
        return {'n': n, **{s: (float(np.mean(status[mask] == s)) if n else float('nan')) for s in ('OK', 'DEGRADED', 'LOST')}}
    res['status_all'] = frac(np.ones_like(corr))
    res['status_in_corridor'] = frac(corr)
    res['status_outside_corridor'] = frac(~corr)
    res['ms_per_frame'] = {'mean': float(ms.mean()), 'median': float(np.median(ms)), 'p95': float(np.percentile(ms, 95)),
                           'max': float(ms.max())}
    res['reinit_count'] = int(reinit.sum())

    # ---- whole run, chained
    whole = {'gt_path_length_m': path_len(ref)}
    whole['ate_unaligned_rmse'] = rms(ape(ref, est, 'none'))
    whole['ate_unaligned_max'] = float(np.max(ape(ref, est, 'none')))
    whole['ate_se3_rmse'] = rms(ape(ref, est, 'se3'))
    whole['ate_se3_max'] = float(np.max(ape(ref, est, 'se3')))
    for d in (1.0, 10.0):
        t = rpe_err(ref, est, d, False)
        r = rpe_err(ref, est, d, True)
        whole[f'rpe_{int(d)}m_trans_rmse_m'] = rms(t)
        whole[f'rpe_{int(d)}m_trans_pct'] = 100 * rms(t) / d
        whole[f'rpe_{int(d)}m_rot_rmse_deg_per_m'] = rms(r) / d
    res['whole_run_chained'] = whole

    # ---- segments
    brk = np.zeros(len(rows), bool)
    brk[1:] = (corr[1:] != corr[:-1]) | reinit[1:]
    seg_id = np.cumsum(brk)
    segs = []
    pooled = {False: {1.0: [], 10.0: []}, True: {1.0: [], 10.0: []}}
    pooled_rot = {1.0: [], 10.0: []}
    for s in np.unique(seg_id):
        m = (seg_id == s) & (status != 'LOST')
        if m.sum() < 5:
            continue
        r_, e_ = sub(ref, m), sub(est, m)
        L = path_len(r_)
        a0 = ape(r_, e_, 'origin')
        # Umeyama needs a non-degenerate GT extent: skip SE3 alignment for (nearly) stationary segments
        a1 = ape(r_, e_, 'se3') if L >= MIN_SE3_PATH_M else None
        d = {'t0': float(r_.timestamps[0]), 't1': float(r_.timestamps[-1]), 'corridor': bool(corr[seg_id == s][0]),
             'frames': int(m.sum()), 'gt_path_m': L, 'ate_anchored_rmse': rms(a0), 'ate_anchored_end': float(a0[-1]),
             'ate_se3_rmse': rms(a1) if a1 is not None else None, 'end_drift_pct_of_path': float(100 * a0[-1] / L) if L > 0.5 else None}
        segs.append(d)
        if not d['corridor']:
            for dl in (1.0, 10.0):
                pooled[False][dl].append(rpe_err(r_, e_, dl, False))
                pooled_rot[dl].append(rpe_err(r_, e_, dl, True))
    res['segments'] = segs
    nc = [s for s in segs if not s['corridor']]
    out_nc = {'segments': len(nc), 'gt_path_m': float(sum(s['gt_path_m'] for s in nc)),
              'frames': int(sum(s['frames'] for s in nc))}
    # frame-weighted pooled anchored ATE
    out_nc['ate_anchored_rmse_pooled'] = float(np.sqrt(sum(s['frames'] * s['ate_anchored_rmse'] ** 2 for s in nc) /
                                                       max(1, sum(s['frames'] for s in nc))))
    se3s = [s for s in nc if s['ate_se3_rmse'] is not None]
    out_nc['ate_se3_rmse_pooled'] = float(np.sqrt(sum(s['frames'] * s['ate_se3_rmse'] ** 2 for s in se3s) /
                                                  max(1, sum(s['frames'] for s in se3s)))) if se3s else None
    out_nc['ate_se3_segments_used'] = len(se3s)
    for dl in (1.0, 10.0):
        t = np.concatenate(pooled[False][dl]) if pooled[False][dl] else np.array([])
        r = np.concatenate(pooled_rot[dl]) if pooled_rot[dl] else np.array([])
        out_nc[f'rpe_{int(dl)}m_pairs'] = int(len(t))
        out_nc[f'rpe_{int(dl)}m_trans_rmse_m'] = rms(t)
        out_nc[f'rpe_{int(dl)}m_trans_pct'] = 100 * rms(t) / dl
        out_nc[f'rpe_{int(dl)}m_rot_rmse_deg_per_m'] = rms(r) / dl
    # worst-case end drift over segments longer than 5 m
    long_ = [s for s in nc if s['end_drift_pct_of_path'] is not None and s['gt_path_m'] > 5]
    out_nc['end_drift_pct_of_path_median_over_segments_gt5m'] = float(np.median([s['end_drift_pct_of_path'] for s in long_])) if long_ else None
    res['non_corridor_segmentwise'] = out_nc

    consistency(gt, est, stats[rows], res, out)
    json.dump(res, open(f'{out}/eval.json', 'w'), indent=1)
    print(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
