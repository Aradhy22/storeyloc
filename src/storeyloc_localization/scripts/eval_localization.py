#!/usr/bin/env python3
"""Evaluate a localization run against ground truth.

usage: eval_localization.py <out_dir> <groundtruth.tum> [--map_to_world identity|<4x4 txt>] [--floors floors.csv]
                            [--zones building.json] [--lost_thresh 0.5]
out_dir must hold poses.tum (from /pcl_pose), optionally alignment.csv and cpu.csv (record_tum.py).
Run with the eval venv: /home/aradhy/major_slam_ws/.venv-eval/bin/python
Writes out_dir/results.json, trajectory.png, error_vs_time.png.
"""
import argparse, copy, csv, json, os
import numpy as np
from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.path import Path


def pstats(v):
    v = np.asarray(v, float)
    if len(v) == 0:
        return None
    return dict(n=int(len(v)), mean=float(v.mean()), rmse=float(np.sqrt((v**2).mean())), median=float(np.median(v)),
                p95=float(np.percentile(v, 95)), max=float(v.max()))


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def fnum(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_dir'); ap.add_argument('gt')
    ap.add_argument('--map_to_world', default='identity')
    ap.add_argument('--floors'); ap.add_argument('--zones')
    ap.add_argument('--lost_thresh', type=float, default=0.5)
    ap.add_argument('--max_dt', type=float, default=0.02)
    a = ap.parse_args()
    out = a.out_dir
    gt = file_interface.read_tum_trajectory_file(a.gt)
    est = file_interface.read_tum_trajectory_file(os.path.join(out, 'poses.tum'))
    if a.map_to_world != 'identity':
        M = np.loadtxt(a.map_to_world).reshape(4, 4)
        est.transform(M)
    res = {'n_est_poses': int(est.num_poses), 'map_to_world': a.map_to_world}
    # restrict GT to the estimate's time span, then associate (nearest stamp)
    gt_s, est_s = sync.associate_trajectories(gt, est, max_diff=a.max_dt)
    res['n_matched'] = int(gt_s.num_poses)
    ts = gt_s.timestamps
    p_gt, p_est = gt_s.positions_xyz, est_s.positions_xyz
    err = np.linalg.norm(p_gt - p_est, axis=1)  # absolute, no alignment
    # yaw error
    def yaw(T):
        return np.arctan2(T[:, 1, 0], T[:, 0, 0])
    dyaw = np.degrees(np.abs((yaw(np.array(est_s.poses_se3)) - yaw(np.array(gt_s.poses_se3)) + np.pi) % (2*np.pi) - np.pi))

    # ATE via evo
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((gt_s, est_s))
    res['ate_absolute_no_alignment'] = ape.get_all_statistics()
    est_al = copy.deepcopy(est_s)
    ape2 = metrics.APE(metrics.PoseRelation.translation_part)
    ape2.process_data((gt_s, est_al))
    R, t, s = est_al.align(gt_s, correct_scale=False)
    ape_al = metrics.APE(metrics.PoseRelation.translation_part)
    ape_al.process_data((gt_s, est_al))
    res['ate_se3_aligned'] = ape_al.get_all_statistics()
    res['yaw_error_deg'] = pstats(dyaw)
    # RPE 1 m
    try:
        rpe = metrics.RPE(metrics.PoseRelation.translation_part, 1.0, metrics.Unit.meters, 0.1, all_pairs=False)
        rpe.process_data((gt_s, est_s))
        res['rpe_1m'] = rpe.get_all_statistics()
    except Exception as e:
        res['rpe_1m'] = {'error': str(e)}
    # zones
    zone = np.array(['rest'] * len(ts), dtype=object)
    poly = None
    if a.zones:
        b = json.load(open(a.zones)); fc = b.get('featureless_corridor')
        if fc:
            poly = Path(np.array(fc['polygon_xy']))
            m = poly.contains_points(p_gt[:, :2]) & (p_gt[:, 2] > fc['z_min'] - 0.01) & (p_gt[:, 2] < fc['z_max'] + 0.01)
            zone[m] = 'featureless_corridor'
    res['ate_by_zone'] = {z: pstats(err[zone == z]) for z in ('featureless_corridor', 'rest') if (zone == z).any()}
    res['ate_overall_abs'] = pstats(err)
    # floors
    if a.floors:
        fl = read_csv(a.floors)
        ft = np.array([fnum(r['t']) for r in fl]); ff = np.array([int(r['true_floor']) for r in fl])
        idx = np.clip(np.searchsorted(ft, ts) - 1, 0, len(ft) - 1)
        res['ate_by_true_floor'] = {str(f): pstats(err[ff[idx] == f]) for f in np.unique(ff[idx])}
    # max error, lost episodes
    k = int(np.argmax(err)); res['max_error_m'] = float(err[k]); res['max_error_time'] = float(ts[k])
    lost = err > a.lost_thresh; eps = []; i = 0
    while i < len(lost):
        if lost[i]:
            j = i
            while j + 1 < len(lost) and lost[j + 1]:
                j += 1
            eps.append({'t_start': float(ts[i]), 't_end': float(ts[j]), 'max_err': float(err[i:j+1].max())}); i = j + 1
        else:
            i += 1
    res['lost_episodes'] = {'threshold_m': a.lost_thresh, 'count': len(eps), 'episodes': eps,
                            'fraction_of_poses_lost': float(lost.mean())}
    # alignment status
    al = read_csv(os.path.join(out, 'alignment.csv'))
    if al:
        lvl = np.array([fnum(r['level']) for r in al]); fit = np.array([fnum(r['fitness_score']) for r in al])
        conv = np.array([r['has_converged'] for r in al]); msg = [r['message'] for r in al]
        stamp = np.array([fnum(r['stamp']) for r in al])
        # a pose is published iff the scan was accepted
        pose_ts = est.timestamps
        accepted = np.array([np.abs(pose_ts - s_).min() < 1e-4 if len(pose_ts) else False for s_ in stamp])
        res['alignment'] = {'n_status': len(al), 'n_accepted_by_pose_match': int(accepted.sum()),
                            'rejected': int((~accepted).sum()), 'rejection_rate': float((~accepted).mean()),
                            'level_counts': {str(int(k_)): int((lvl == k_).sum()) for k_ in np.unique(lvl[np.isfinite(lvl)])},
                            'messages': {m_: msg.count(m_) for m_ in set(msg)},
                            'failure_categories': {c: sum(1 for r in al if r['failure_category'] == c)
                                                   for c in set(r['failure_category'] for r in al)},
                            'fitness': pstats(fit[np.isfinite(fit)])}
        lat = np.array([fnum(r['recv_sim']) - fnum(r['stamp']) for r in al])
        at = np.array([fnum(r['alignment_time_sec']) for r in al])
        res['latency'] = {'recv_sim_minus_stamp_sec': pstats(lat[np.isfinite(lat)]),
                          'alignment_time_sec': pstats(at[np.isfinite(at)])}
        if len(stamp) > 1:
            res['latency']['status_rate_hz'] = float((len(stamp) - 1) / (stamp[-1] - stamp[0]))
    cpu = read_csv(os.path.join(out, 'cpu.csv'))
    if cpu:
        c = np.array([fnum(r['cpu_percent_of_one_core']) for r in cpu])
        res['localizer_cpu_percent_of_one_core'] = pstats(c[np.isfinite(c)])
    json.dump(res, open(os.path.join(out, 'results.json'), 'w'), indent=1)

    # plots
    fig, ax = plt.subplots(figsize=(10, 6.5))
    ax.plot(gt.positions_xyz[:, 0], gt.positions_xyz[:, 1], '-', color='0.7', lw=1, label='GT')
    sc = ax.scatter(p_est[:, 0], p_est[:, 1], c=err, s=6, cmap='turbo', vmin=0, vmax=max(0.5, np.percentile(err, 99)))
    plt.colorbar(sc, label='abs. position error [m]')
    if poly is not None:
        ax.add_patch(plt.Polygon(poly.vertices, fill=False, ec='k', ls='--', label='featureless corridor'))
    ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.legend(); ax.set_title('Estimate (top-down) coloured by error')
    fig.savefig(os.path.join(out, 'trajectory.png'), dpi=110, bbox_inches='tight'); plt.close(fig)
    fig, ax = plt.subplots(figsize=(11, 4))
    ax.plot(ts, err, lw=0.8, label='position error')
    ax.axhline(a.lost_thresh, color='r', ls=':', label='lost thresh')
    inz = zone == 'featureless_corridor'
    if inz.any():
        d = np.diff(np.r_[0, inz.astype(int), 0]); st = np.where(d == 1)[0]; en = np.where(d == -1)[0] - 1
        for n_, (s_, e_) in enumerate(zip(st, en)):
            ax.axvspan(ts[s_], ts[e_], color='orange', alpha=0.25, label='featureless corridor' if n_ == 0 else None)
    ax.set_xlabel('sim time [s]'); ax.set_ylabel('error [m]'); ax.legend(); ax.set_yscale('symlog', linthresh=0.1)
    fig.savefig(os.path.join(out, 'error_vs_time.png'), dpi=110, bbox_inches='tight'); plt.close(fig)

    ab, al_ = res['ate_absolute_no_alignment'], res['ate_se3_aligned']
    print(f"matched {res['n_matched']}/{res['n_est_poses']} poses")
    print(f"ATE abs (no align) rmse {ab['rmse']:.3f} mean {ab['mean']:.3f} max {ab['max']:.3f} | SE3-aligned rmse {al_['rmse']:.3f}")
    for z, s_ in res['ate_by_zone'].items():
        print(f"  zone {z}: n={s_['n']} rmse {s_['rmse']:.3f} max {s_['max']:.3f}")
    print(f"max err {res['max_error_m']:.3f} at t={res['max_error_time']:.1f}; lost episodes {len(eps)}")
    if 'alignment' in res:
        print(f"rejection rate {res['alignment']['rejection_rate']:.3f} ({res['alignment']['rejected']}/{res['alignment']['n_status']})")
    if 'latency' in res and res['latency']['alignment_time_sec']:
        print(f"alignment time median {res['latency']['alignment_time_sec']['median']*1e3:.1f} ms p95 {res['latency']['alignment_time_sec']['p95']*1e3:.1f} ms")
    print('results ->', os.path.join(out, 'results.json'))


if __name__ == '__main__':
    main()
