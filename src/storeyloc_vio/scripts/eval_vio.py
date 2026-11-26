#!/usr/bin/env python3
"""Evaluate a vio_bag_tool run (vio_traj.tum, vio_stats.csv, meta.json) against ground truth with evo
(run with .venv-eval/bin/python).

usage: eval_vio.py <groundtruth.tum> <vio_dir> [--vo-dir <vo_bag_tool dir>] [--baseline-dir <vio dir without dropouts>]
                   [--t-max-diff 0.02] [--lost-min-frames 4] [--world corridor|none]

Written to <vio_dir>/eval.json and printed:
  * whole run (VIO, and VO-only if --vo-dir): ATE (anchored unaligned = origin-aligned at the first common pose, SE3-aligned),
    RPE 1 m / 10 m, final drift (m and % of path); both trajectories are cut to the common time range and re-anchored at the
    same first GT pose so the comparison is fair.
  * bias estimates vs the stationary means of the first IMU seconds (meta.json)
  * VO dropouts (meta.vo_dropouts): position/rotation error accumulated across each outage (IMU bridging), optionally
    compared with the same frames of a baseline run without dropouts
  * LOST stretches (>= --lost-min-frames consecutive LOST frames of the VO): error accumulated across the stretch, VIO vs VO-only
  * segment-wise drift (cut at grey-corridor entry/exit when --world corridor, as eval_vo.py)
  * consistency: NEES of the VIO pose delta over 1 s windows vs GT (6 dof), and the filter's innovation NEES
"""
import json
import os
import sys

import numpy as np
from scipy import stats as sstats

# eval_vo.py lives in storeyloc_vo: next to this script in the source tree (src/storeyloc_vio/scripts), in the install
# tree (lib/storeyloc_vio -> lib/storeyloc_vo), or under $STOREYLOC_WS (default: cwd) / src/storeyloc_vo/scripts.
_HERE = os.path.dirname(os.path.abspath(__file__))
_WS = os.environ.get('STOREYLOC_WS', os.getcwd())
for _p in (os.path.join(_HERE, '..', '..', 'storeyloc_vo', 'scripts'), os.path.join(_HERE, '..', 'storeyloc_vo'),
           os.path.join(_WS, 'src', 'storeyloc_vo', 'scripts')):
    if os.path.exists(os.path.join(_p, 'eval_vo.py')):
        sys.path.insert(0, _p)
        break
from eval_vo import (CORR, MIN_SE3_PATH_M, ape, gt_at, in_corridor, path_len, rms, rpe_err, sub, _poses)  # noqa: E402
from evo.core import sync  # noqa: E402
from evo.tools import file_interface  # noqa: E402

G_SIM = 9.8005   # gravity magnitude of the simulator, measured on the bias-free recordings (s01: mean |a| = 9.8005)


def rot_angle(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def so3_log(R):
    th = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if th < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(th))
    return w * th


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def compose_cov(C_old, T_old, d, Cd):
    """Python twin of storeyloc_vio::composePoseCov. C = [psi; e] in the outer axes, Cd = [phi local; e prev frame]."""
    Ro = T_old[:3, :3]
    Rn = Ro @ d[:3, :3]
    Jo = np.eye(6)
    Jo[3:, :3] = -skew(Ro @ d[:3, 3])
    Jd = np.zeros((6, 6))
    Jd[:3, :3] = Rn
    Jd[3:, 3:] = Ro
    C = Jo @ C_old @ Jo.T + Jd @ Cd @ Jd.T
    return 0.5 * (C + C.T)


def load_run(gt, d, tmd, name):
    est = file_interface.read_tum_trajectory_file(f'{d}/{"vio" if name == "vio" else "vo"}_traj.tum')
    csv = f'{d}/{"vio" if name == "vio" else "vo"}_stats.csv'
    st = np.genfromtxt(csv, delimiter=',', names=True, dtype=None, encoding=None)
    ref, est = sync.associate_trajectories(gt, est, max_diff=tmd)
    idx = {round(t, 6): i for i, t in enumerate(st['stamp'])}
    rows = np.array([idx[round(t, 6)] for t in est.timestamps])
    return ref, est, st[rows]


def trim(ref, est, st, t0):
    m = est.timestamps >= t0
    return sub(ref, m), sub(est, m), st[m]


def whole_run(ref, est):
    out = {'gt_path_length_m': path_len(ref), 'frames': int(len(est.timestamps))}
    a0 = ape(ref, est, 'origin')
    a1 = ape(ref, est, 'se3')
    out['ate_anchored_rmse'] = rms(a0)
    out['ate_anchored_max'] = float(a0.max())
    out['ate_se3_rmse'] = rms(a1)
    out['ate_se3_max'] = float(a1.max())
    out['final_drift_m'] = float(a0[-1])
    out['final_drift_pct_of_path'] = float(100 * a0[-1] / max(out['gt_path_length_m'], 1e-9))
    for dl in (1.0, 10.0):
        t = rpe_err(ref, est, dl, False)
        r = rpe_err(ref, est, dl, True)
        out[f'rpe_{int(dl)}m_trans_rmse_m'] = rms(t)
        out[f'rpe_{int(dl)}m_trans_pct'] = 100 * rms(t) / dl
        out[f'rpe_{int(dl)}m_rot_rmse_deg_per_m'] = rms(r) / dl
    return out


def biases(meta, vio_st, ref):
    """Estimated biases (median of the last 20 % of frames) vs stationary means of the first IMU seconds."""
    out = {}
    n = len(vio_st)
    tail = slice(int(0.8 * n), n)
    bg = np.array([np.median(vio_st[k][tail]) for k in ('bgx', 'bgy', 'bgz')])
    ba = np.array([np.median(vio_st[k][tail]) for k in ('bax', 'bay', 'baz')])
    out['gyro_bias_estimated_last20pct_median'] = bg.tolist()
    out['accel_bias_estimated_last20pct_median'] = ba.tolist()
    out['gyro_bias_estimated_final'] = [float(vio_st[k][-1]) for k in ('bgx', 'bgy', 'bgz')]
    out['accel_bias_estimated_final'] = [float(vio_st[k][-1]) for k in ('bax', 'bay', 'baz')]
    out['accel_bias_sigma_final'] = [float(vio_st[k][-1]) for k in ('sbax', 'sbay', 'sbaz')]
    out['gyro_bias_sigma_final'] = [float(vio_st[k][-1]) for k in ('sbgx', 'sbgy', 'sbgz')]
    if 'imu_first_seconds' in meta:
        s = meta['imu_first_seconds']
        gm = np.array(s['gyro_mean'])
        am = np.array(s['accel_mean'])
        T0 = _poses(ref.positions_xyz[:1], ref.orientations_quat_wxyz[:1])[0]
        # GT orientation of the first frame: base axes == imu axes; true specific force at rest = R^T (0, 0, g)
        f_true = T0[:3, :3].T @ np.array([0, 0, G_SIM])
        out['stationary_first_s'] = {'seconds': s['seconds'], 'n': s['n'], 'gyro_mean': gm.tolist(),
                                     'accel_mean_minus_gravity': (am - f_true).tolist(),
                                     'gyro_mean_se': (np.array(s['gyro_std']) / np.sqrt(s['n'])).tolist(),
                                     'accel_mean_se': (np.array(s['accel_std']) / np.sqrt(s['n'])).tolist(),
                                     'gravity_magnitude_assumed': G_SIM}
        out['gyro_bias_error_vs_stationary'] = (bg - gm).tolist()
        out['gyro_bias_error_norm'] = float(np.linalg.norm(bg - gm))
        out['accel_bias_error_vs_stationary'] = (ba - (am - f_true)).tolist()
        out['accel_bias_error_norm'] = float(np.linalg.norm(ba - (am - f_true)))
        out['note'] = ('accel bias along the gravity axis is confounded with the gravity magnitude/direction state; '
                       'the filter attributes the static offset partly to g (init uses |mean accel| as |g|)')
    return out


def across(ref, est, t_a, t_b):
    """Position/rotation error accumulated between the frames at t_a and t_b: |d p_est - d p_gt| in 3D and the component
    along the GT displacement, plus the rotation difference (deg)."""
    ia = int(np.argmin(np.abs(est.timestamps - t_a)))
    ib = int(np.argmin(np.abs(est.timestamps - t_b)))
    Te = _poses(est.positions_xyz[[ia, ib]], est.orientations_quat_wxyz[[ia, ib]])
    Tg = _poses(ref.positions_xyz[[ia, ib]], ref.orientations_quat_wxyz[[ia, ib]])
    # displacement in the start-frame axes of each trajectory (invariant to the anchoring)
    de = Te[0][:3, :3].T @ (Te[1][:3, 3] - Te[0][:3, 3])
    dg = Tg[0][:3, :3].T @ (Tg[1][:3, 3] - Tg[0][:3, 3])
    err = de - dg
    dir_ = dg / max(np.linalg.norm(dg), 1e-9)
    rel_e = Te[0][:3, :3].T @ Te[1][:3, :3]
    rel_g = Tg[0][:3, :3].T @ Tg[1][:3, :3]
    return {'t_a': float(est.timestamps[ia]), 't_b': float(est.timestamps[ib]), 'gt_travel_m': float(np.linalg.norm(dg)),
            'err_3d_m': float(np.linalg.norm(err)), 'err_along_track_m': float(err @ dir_),
            'err_cross_track_m': float(np.linalg.norm(err - (err @ dir_) * dir_)),
            'rot_err_deg': rot_angle(rel_e.T @ rel_g)}


def lost_stretches(st, min_frames):
    lost = st['vo_status'] == 'LOST'
    runs = []
    i, n = 0, len(lost)
    while i < n:
        if lost[i]:
            j = i
            while j < n and lost[j]:
                j += 1
            if j - i >= min_frames and i > 0 and j < n:
                runs.append((i - 1, j))   # last good frame before, first non-lost frame after
            i = j
        else:
            i += 1
    return runs


def segments(ref, est, st, world):
    corr = in_corridor(ref.positions_xyz) if world == 'corridor' else np.zeros(len(est.timestamps), bool)
    brk = np.zeros(len(corr), bool)
    brk[1:] = corr[1:] != corr[:-1]
    seg = np.cumsum(brk)
    out = []
    for s in np.unique(seg):
        m = seg == s
        if m.sum() < 5:
            continue
        r_, e_ = sub(ref, m), sub(est, m)
        L = path_len(r_)
        a0 = ape(r_, e_, 'origin')
        a1 = ape(r_, e_, 'se3') if L >= MIN_SE3_PATH_M else None
        out.append({'t0': float(r_.timestamps[0]), 't1': float(r_.timestamps[-1]), 'corridor': bool(corr[m][0]),
                    'frames': int(m.sum()), 'gt_path_m': L, 'ate_anchored_rmse': rms(a0), 'ate_anchored_end': float(a0[-1]),
                    'ate_se3_rmse': rms(a1) if a1 is not None else None,
                    'end_drift_pct_of_path': float(100 * a0[-1] / L) if L > 0.5 else None})
    return out


def delta_consistency(ref, est, st, window_s=1.0, stride=5):
    """NEES of the VIO relative pose over `window_s` windows vs GT (6 dof). Deltas between SHIFTED frames carry the ESKF delta
    covariance; the window covariance is the chained composition (deltas treated as independent, same assumption as the
    pipeline's pose covariance)."""
    sh = np.where(st['shifted'] == 1)[0]
    t = est.timestamps
    Te = _poses(est.positions_xyz, est.orientations_quat_wxyz)
    Tg = _poses(ref.positions_xyz, ref.orientations_quat_wxyz)
    names = [f'dc{i}{j}' for i in range(6) for j in range(i, 6)]
    Cd = np.zeros((len(t), 6, 6))
    k = 0
    for i in range(6):
        for j in range(i, 6):
            Cd[:, i, j] = st[names[k]]
            Cd[:, j, i] = st[names[k]]
            k += 1
    rows = []
    for ia_i in range(0, len(sh), stride):
        ia = sh[ia_i]
        C = np.zeros((6, 6))
        T = np.eye(4)
        ok = False
        prev = ia
        for ib in sh[ia_i + 1:]:
            d = np.linalg.inv(Te[prev]) @ Te[ib]
            C = compose_cov(C, T, d, Cd[ib])
            T = T @ d
            prev = ib
            if t[ib] - t[ia] >= window_s - 1e-6:
                ok = True
                break
            if t[ib] - t[ia] > 3 * window_s:
                break
        if not ok:
            continue
        ib = prev
        rel_e = np.linalg.inv(Te[ia]) @ Te[ib]
        rel_g = np.linalg.inv(Tg[ia]) @ Tg[ib]
        psi = so3_log(rel_g[:3, :3] @ rel_e[:3, :3].T)
        e = rel_g[:3, 3] - rel_e[:3, 3]
        x = np.concatenate([psi, e])
        try:
            nees = float(x @ np.linalg.solve(C, x))
            nees_pos = float(e @ np.linalg.solve(C[3:, 3:], e))
        except np.linalg.LinAlgError:
            continue
        rows.append((nees, nees_pos, float(np.linalg.norm(e)), float(np.sqrt(np.trace(C[3:, 3:]) / 3)),
                     float(np.linalg.norm(rel_g[:3, 3])), t[ib] - t[ia]))
    if not rows:
        return {'n': 0}
    a = np.array(rows)
    return {'n': int(len(a)), 'window_s': window_s, 'mean_window_s': float(a[:, 5].mean()),
            'nees6_mean': float(a[:, 0].mean()), 'nees6_median': float(np.median(a[:, 0])),
            'nees6_expected_mean': 6.0, 'nees6_expected_median': float(sstats.chi2.median(6)),
            'frac_nees6_gt_chi2_95': float(np.mean(a[:, 0] > sstats.chi2.ppf(0.95, 6))),
            'frac_nees6_gt_chi2_99': float(np.mean(a[:, 0] > sstats.chi2.ppf(0.99, 6))),
            'nees3_pos_mean': float(a[:, 1].mean()), 'nees3_pos_median': float(np.median(a[:, 1])),
            'nees3_expected_mean': 3.0, 'frac_nees3_gt_chi2_95': float(np.mean(a[:, 1] > sstats.chi2.ppf(0.95, 3))),
            'median_pos_err_cm': 100 * float(np.median(a[:, 2])), 'median_pos_sigma_cm': 100 * float(np.median(a[:, 3])),
            'median_gt_travel_cm': 100 * float(np.median(a[:, 4]))}


def innovation_stats(st):
    upd = st['updated'] == 1
    rej = st['gate_rejected'] == 1
    m2 = st['mahal2']
    used = upd | rej
    res = {'frames': int(len(st)), 'updates_accepted': int(upd.sum()), 'gate_rejected': int(rej.sum()),
           'gate_rejected_pct': float(100 * rej.sum() / max(1, used.sum()))}
    if used.sum():
        res['innovation_nees_mean'] = float(m2[used].mean())
        res['innovation_nees_median'] = float(np.median(m2[used]))
        res['expected_mean'] = 6.0
        res['expected_median'] = float(sstats.chi2.median(6))
        res['accepted_only_mean'] = float(m2[upd].mean()) if upd.sum() else None
    res['vo_status_frac'] = {s: float(np.mean(st['vo_status'] == s)) for s in ('OK', 'DEGRADED', 'LOST')}
    return res


def main():
    args = sys.argv[1:]
    if len(args) < 2:
        print(__doc__)
        return 2
    gt_path, vio_dir = args[0], args[1]

    def opt(name, default=None):
        return args[args.index(name) + 1] if name in args else default
    vo_dir, base_dir = opt('--vo-dir'), opt('--baseline-dir')
    tmd = float(opt('--t-max-diff', 0.02))
    lost_min = int(opt('--lost-min-frames', 4))
    world = opt('--world', 'corridor')
    gt = file_interface.read_tum_trajectory_file(gt_path)
    meta = json.load(open(f'{vio_dir}/meta.json'))
    ref, est, st = load_run(gt, vio_dir, tmd, 'vio')
    t0 = float(est.timestamps[0])
    res = {'vio_dir': vio_dir, 'first_frame_t': t0, 'params': meta.get('params'), 'counts': meta.get('counts'),
           'optical_reason': meta.get('optical_reason')}
    res['vio_whole'] = whole_run(ref, est)
    vo = None
    if vo_dir:
        vref, vest, vst = load_run(gt, vo_dir, tmd, 'vo')
        vref, vest, vst = trim(vref, vest, vst, t0)
        vo = (vref, vest, vst)
        res['vo_only_whole'] = whole_run(vref, vest)
        res['vo_only_status_frac'] = {s: float(np.mean(vst['status'] == s)) for s in ('OK', 'DEGRADED', 'LOST')}
    res['biases'] = biases(meta, st, ref)
    res['filter'] = innovation_stats(st)
    res['segments_vio'] = segments(ref, est, st, world)
    if vo:
        res['segments_vo_only'] = segments(vo[0], vo[1], vo[2], world)

    # ---- dropouts
    drops = meta.get('vo_dropouts') or []
    if drops:
        base = None
        if base_dir:
            bref, best, bst = load_run(gt, base_dir, tmd, 'vio')
            base = (bref, best)
        rows = []
        for (a, b) in drops:
            # last frame before the window, first frame at/after its end
            tt = est.timestamps
            ia = np.where(tt < a)[0]
            ib = np.where(tt >= b)[0]
            if len(ia) == 0 or len(ib) == 0:
                continue
            r = across(ref, est, tt[ia[-1]], tt[ib[0]])
            r['window'] = [a, b]
            r['duration_s'] = b - a
            if base:
                rb = across(base[0], base[1], r['t_a'], r['t_b'])
                r['baseline_err_3d_m'] = rb['err_3d_m']
            if vo:
                rv = across(vo[0], vo[1], r['t_a'], r['t_b'])
                r['vo_only_err_3d_m'] = rv['err_3d_m']
            rows.append(r)
        res['dropouts'] = rows

    # ---- LOST stretches
    runs = lost_stretches(st, lost_min)
    rows = []
    for (ia, ib) in runs:
        r = across(ref, est, est.timestamps[ia], est.timestamps[ib])
        r['frames_lost'] = int(ib - ia - 1)
        r['duration_s'] = float(est.timestamps[ib] - est.timestamps[ia])
        if vo:
            vt = vo[1].timestamps
            va = int(np.argmin(np.abs(vt - est.timestamps[ia])))
            vb = int(np.argmin(np.abs(vt - est.timestamps[ib])))
            rv = across(vo[0], vo[1], vt[va], vt[vb])
            r['vo_only_err_3d_m'] = rv['err_3d_m']
            r['vo_only_rot_err_deg'] = rv['rot_err_deg']
        rows.append(r)
    res['lost_stretches'] = rows
    if rows:
        res['lost_stretches_summary'] = {
            'n': len(rows), 'total_duration_s': float(sum(r['duration_s'] for r in rows)),
            'vio_err_3d_m_sum': float(sum(r['err_3d_m'] for r in rows)),
            'vio_err_3d_m_median': float(np.median([r['err_3d_m'] for r in rows])),
            'vio_err_3d_m_max': float(max(r['err_3d_m'] for r in rows)),
            'vio_err_pct_of_travel': float(100 * sum(r['err_3d_m'] for r in rows) / max(1e-9, sum(r['gt_travel_m'] for r in rows))),
            'gt_travel_m_sum': float(sum(r['gt_travel_m'] for r in rows))}
        if vo:
            res['lost_stretches_summary'].update({
                'vo_only_err_3d_m_sum': float(sum(r['vo_only_err_3d_m'] for r in rows)),
                'vo_only_err_3d_m_median': float(np.median([r['vo_only_err_3d_m'] for r in rows])),
                'vo_only_err_3d_m_max': float(max(r['vo_only_err_3d_m'] for r in rows))})

    res['consistency_1s_windows'] = delta_consistency(ref, est, st)
    json.dump(res, open(f'{vio_dir}/eval.json', 'w'), indent=1)
    print(json.dumps(res, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
