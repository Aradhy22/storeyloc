#!/usr/bin/env python3
"""Evaluate a multi-floor localization run (EVALUATION ONLY: uses ground truth and the survey registrations).

usage: eval_multifloor.py <out_dir> <recording_dir> <world_floor_prefix> [--map_dir M] [--mapping_rec R] [--lost 0.5]
  out_dir/poses_floor.csv (floor id + pose in that floor's frame), recording_dir/{groundtruth.tum,floors.csv}
  <prefix>{k}_T_world_floor.txt : p_world = T * p_floor (per-floor survey registration)
Reports: per-true-floor ATE (RMSE/max), overall, floor-id accuracy (all / outside transitions), lost episodes
(error > --lost), recovery time per ride (first time after the ride end at which the error stays < 0.10 m for 1 s),
and a "global frame" variant: floor poses placed with the map's fused transforms and ONE T_world_map fitted on all
keyframes of the mapping run (needs --map_dir; mapping-run GT from --mapping_rec, default <rec>/../s06).
Writes results.json, error_vs_time.png.
Run with <workspace>/.venv-eval/bin/python
"""
import argparse, csv, json, os
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def stats(e):
    e = np.asarray(e, float)
    if len(e) == 0:
        return None
    return dict(n=int(len(e)), rmse=float(np.sqrt((e ** 2).mean())), mean=float(e.mean()), max=float(e.max()))


def nearest(ts, t):
    i = np.clip(np.searchsorted(ts, t), 1, len(ts) - 1)
    i = np.where(abs(ts[i - 1] - t) < abs(ts[i] - t), i - 1, i)
    return i, abs(ts[i] - t)


def umeyama(src, dst):
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, _, Vt = np.linalg.svd(H)
    S = np.eye(3); S[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ S @ U.T
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = md - R @ ms
    return T


def pose4(theta, t):
    T = np.eye(4)
    c, s = np.cos(theta), np.sin(theta)
    T[:2, :2] = [[c, -s], [s, c]]; T[:3, 3] = t
    return T


def episodes(mask, ts):
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            out.append((float(ts[i]), float(ts[j])))
            i = j + 1
        else:
            i += 1
    return out


def belief_metrics(out_dir, fc, rides, win_after=30.0):
    """Time-based floor metric from the floor estimator's own output (out_dir/belief.csv, `floor` = committed floor).
    true floor = floors.csv true_floor (the ORIGIN floor while in_transition, destination from the labelled end).
    strict: belief floor == true floor; tolerant: during in_transition origin OR destination accepted;
    outside: only samples with in_transition == 0. Samples are weighted by the time to the next sample.
    Switch = change of the belief floor id. A switch to a ride's destination within [ride start, ride end + win_after]
    is that ride's (latency = switch time - labelled end, negative = before the end); all other switches are spurious."""
    path = os.path.join(out_dir, 'belief.csv')
    if not os.path.exists(path):
        return None
    rows = list(csv.DictReader(open(path)))
    if len(rows) < 2:
        return None
    bt = np.array([float(r['stamp']) for r in rows]); bf = np.array([int(r['floor']) for r in rows])
    bs = np.array([r['state'] for r in rows])
    w = np.diff(bt, append=bt[-1]); w[-1] = np.median(np.diff(bt))
    w = np.minimum(w, 1.0)
    ft, tf, tr = fc['t'], fc['true_floor'], fc['in_transition'] == 1
    ci, cd = nearest(ft, bt)
    ok = cd < 0.5
    true = tf[ci]; intr = tr[ci]
    dest = true.copy()
    for r in rides:
        m = (bt >= r['start']) & (bt <= r['end'])
        dest[m] = r['floor_to']
    def frac(mask, good):
        mask = mask & ok
        return float((w * (mask & good)).sum() / w[mask].sum()) if w[mask].sum() > 0 else None
    out = dict(span=[float(bt[0]), float(bt[-1])], n=len(bt), duration_s=float(w[ok].sum()))
    out['strict'] = frac(np.ones_like(intr), bf == true)
    out['tolerant'] = frac(np.ones_like(intr), (bf == true) | (intr & (bf == dest)))
    out['outside_transitions'] = frac(~intr, bf == true)
    out['wrong_time_strict_s'] = float((w * ((bf != true) & ok)).sum())
    out['wrong_time_outside_s'] = float((w * ((bf != true) & ~intr & ok)).sum())
    sw = [(float(bt[i]), int(bf[i - 1]), int(bf[i])) for i in range(1, len(bt)) if bf[i] != bf[i - 1]]
    used = set()
    lat = []
    for r in rides:
        hit = None
        for j, (ts_, a_, b_) in enumerate(sw):
            if j not in used and b_ == r['floor_to'] and r['start'] <= ts_ <= r['end'] + win_after:
                hit = j; break
        if hit is None:
            lat.append(dict(kind=r['kind'], floor_from=r['floor_from'], floor_to=r['floor_to'], end=r['end'], latency_s=None))
        else:
            used.add(hit)
            lat.append(dict(kind=r['kind'], floor_from=r['floor_from'], floor_to=r['floor_to'], end=r['end'],
                            latency_s=float(sw[hit][0] - r['end'])))
    out['switch_latency'] = lat
    out['switches'] = [dict(t=a_, f_from=b_, f_to=c_) for a_, b_, c_ in sw]
    spur = [sw[j] for j in range(len(sw)) if j not in used]
    out['n_switches'] = len(sw)
    out['n_spurious_switches'] = len(spur)
    out['spurious_switches'] = [dict(t=a_, f_from=b_, f_to=c_) for a_, b_, c_ in spur]
    # estimator "transitioning" episodes that do not overlap a labelled ride (+- 15 s)
    ep = episodes(bs != 'on_floor', bt)
    spur_ep = [(a_, b_) for a_, b_ in ep if not any(a_ < r['end'] + 15 and b_ > r['start'] - 15 for r in rides)]
    out['transitioning_episodes'] = [list(e) for e in ep]
    out['spurious_transitioning_episodes'] = [list(e) for e in spur_ep]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_dir'); ap.add_argument('rec'); ap.add_argument('prefix')
    ap.add_argument('--map_dir'); ap.add_argument('--mapping_rec')
    ap.add_argument('--lost', type=float, default=0.5); ap.add_argument('--max_dt', type=float, default=0.02)
    a = ap.parse_args()
    rows = list(csv.DictReader(open(os.path.join(a.out_dir, 'poses_floor.csv'))))
    if not rows:
        raise SystemExit('no poses recorded')
    t = np.array([float(r['stamp']) for r in rows]); fl = np.array([int(r['floor']) for r in rows])
    p = np.array([[float(r[k]) for k in ('x', 'y', 'z')] for r in rows])
    gt = np.loadtxt(os.path.join(a.rec, 'groundtruth.tum'))
    fc = np.genfromtxt(os.path.join(a.rec, 'floors.csv'), delimiter=',', names=True, dtype=None, encoding=None)
    nfl = int(max(fl.max(), fc['true_floor'].max())) + 1
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (a.prefix, k)).reshape(4, 4) for k in range(nfl)
          if os.path.exists('%s%d_T_world_floor.txt' % (a.prefix, k))}
    pw = np.array([(Tw[f] @ np.append(q, 1))[:3] for f, q in zip(fl, p)])
    gi, gd = nearest(gt[:, 0], t)
    ok = gd <= a.max_dt
    t, fl, p, pw, gi = t[ok], fl[ok], p[ok], pw[ok], gi[ok]
    err = np.linalg.norm(pw - gt[gi, 1:4], axis=1)
    ci, _ = nearest(fc['t'], t)
    true_fl = fc['true_floor'][ci]; intr = fc['in_transition'][ci] == 1
    res = {'n_poses': int(len(t)), 'n_recorded': len(rows), 'time_span': [float(t[0]), float(t[-1])]}
    res['overall'] = stats(err)
    res['per_true_floor'] = {int(k): stats(err[true_fl == k]) for k in np.unique(true_fl)}
    res['floor_accuracy_all'] = float((fl == true_fl).mean())
    res['floor_accuracy_outside_transitions'] = float((fl[~intr] == true_fl[~intr]).mean()) if (~intr).any() else None
    # floor accuracy in terms of reported floor only after a ride has ended is covered by the above
    lost = episodes(err > a.lost, t)
    res['lost_episodes'] = [dict(t0=x, t1=y) for x, y in lost]
    res['n_lost_episodes'] = len(lost)
    res['lost_pose_fraction'] = float((err > a.lost).mean())
    # rides: contiguous in_transition segments of floors.csv (full-rate)
    ft, fi = fc['t'], fc['in_transition'] == 1
    rides = []
    for t0, t1 in episodes(fi, ft):
        j = np.searchsorted(ft, t1)
        end = float(ft[min(j + 1, len(ft) - 1)])
        f_from = int(fc['true_floor'][np.searchsorted(ft, t0)]); f_to = int(fc['true_floor'][min(j + 1, len(ft) - 1)])
        kind = str(fc['segment_type'][np.searchsorted(ft, t0)])
        rec = None
        sel = np.where(t >= end)[0]
        for i in sel:
            w = (t >= t[i]) & (t <= t[i] + 1.0)
            if t[i] + 1.0 > t[-1] + 1e-6:
                break
            if w.sum() >= 5 and (err[w] < 0.10).all() and (t[w].max() - t[i]) > 0.8:
                rec = float(t[i] - end); break
        rides.append(dict(kind=kind, start=float(t0), end=end, floor_from=f_from, floor_to=f_to, recovery_s=rec))
    # time without a published pose (gaps > 0.5 s between consecutive recorded poses; the span runs to the end of the GT)
    t_all = np.array([float(r['stamp']) for r in rows])
    t_end = float(gt[-1, 0])
    edges = np.concatenate([t_all, [t_end]])
    gaps = [(float(a_), float(b_)) for a_, b_ in zip(edges[:-1], edges[1:]) if b_ - a_ > 0.5]
    span = t_end - float(t_all[0])
    res['no_pose_total_s'] = float(sum(b_ - a_ for a_, b_ in gaps))
    res['pose_time_fraction'] = float(1.0 - res['no_pose_total_s'] / span)
    res['no_pose_gaps'] = gaps
    for r in rides:
        ov = [(a_, b_) for a_, b_ in gaps if a_ < r['end'] + 30 and b_ > r['start']]
        r['no_pose_s'] = float(sum(b_ - a_ for a_, b_ in ov))
        r['no_pose_gaps'] = ov
    res['rides'] = rides
    res['floor_time'] = belief_metrics(a.out_dir, fc, rides)
    # global-frame variant
    if a.map_dir:
        man = yaml.safe_load(open(os.path.join(a.map_dir, 'manifest.yaml')))
        ids = [int(f['id']) for f in man['floors']]
        ft_y = yaml.safe_load(open(os.path.join(a.map_dir, 'fused', 'floor_transforms.yaml')))['floors']
        Tm = {int(f['floor']): pose4(f['theta'], f['t']) for f in ft_y}
        mrec = a.mapping_rec or os.path.join(os.path.dirname(os.path.abspath(a.rec.rstrip('/'))), 's06')
        gm = np.loadtxt(os.path.join(mrec, 'groundtruth.tum'))
        S, D = [], []
        for k in ids:
            for line in open(os.path.join(a.map_dir, 'floor_%03d' % k, 'keyframes.csv')).read().splitlines()[1:]:
                v = line.split(',')
                i, d = nearest(gm[:, 0], np.array([int(v[1]) * 1e-9]))
                if d[0] < 0.05:
                    S.append((Tm[k] @ np.array([float(v[3]), float(v[4]), float(v[5]), 1.0]))[:3]); D.append(gm[i[0], 1:4])
        S, D = np.array(S), np.array(D)
        Twm = umeyama(S, D)
        res['global_frame_fit_residual_rmse'] = float(np.sqrt(((S @ Twm[:3, :3].T + Twm[:3, 3] - D) ** 2).sum(1).mean()))
        res['global_frame_fit_n_keyframes'] = int(len(S))
        pg = np.array([(Twm @ Tm[f] @ np.append(q, 1))[:3] for f, q in zip(fl, p)])
        eg = np.linalg.norm(pg - gt[gi, 1:4], axis=1)
        res['global_frame'] = dict(overall=stats(eg), per_true_floor={int(k): stats(eg[true_fl == k]) for k in np.unique(true_fl)},
                                   n_lost_episodes=len(episodes(eg > a.lost, t)))
    json.dump(res, open(os.path.join(a.out_dir, 'results.json'), 'w'), indent=1)
    np.savetxt(os.path.join(a.out_dir, 'errors.csv'), np.column_stack([t, err, fl, true_fl]), delimiter=',',
               header='stamp,err_m,est_floor,true_floor', comments='', fmt=['%.3f', '%.5f', '%d', '%d'])
    # plot
    fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True, gridspec_kw={'height_ratios': [3, 1]})
    ax[0].semilogy(t, np.maximum(err, 1e-4), '.', ms=2, label='error vs GT (floor-registered)')
    if a.map_dir:
        ax[0].semilogy(t, np.maximum(eg, 1e-4), '.', ms=2, alpha=0.5, label='global-frame variant')
    ax[0].axhline(0.10, color='g', ls=':'); ax[0].axhline(a.lost, color='r', ls=':')
    for r in rides:
        ax[0].axvspan(r['start'], r['end'], color='orange', alpha=0.2)
    ax[0].set_ylabel('error [m]'); ax[0].legend(); ax[0].grid(True, alpha=0.3)
    ax[1].plot(t, fl, '.', ms=3, label='estimated floor'); ax[1].plot(t, true_fl, '-', lw=1, label='true floor')
    ax[1].set_ylabel('floor'); ax[1].set_xlabel('sim time [s]'); ax[1].legend(); ax[1].set_yticks(range(nfl))
    fig.tight_layout(); fig.savefig(os.path.join(a.out_dir, 'error_vs_time.png'), dpi=110)
    # table
    f = lambda s: 'n/a' if s is None else '%.3f / %.3f m (n=%d)' % (s['rmse'], s['max'], s['n'])
    print('=== multi-floor eval: %s' % a.out_dir)
    print('poses matched %d of %d; span %.1f-%.1f s' % (len(t), len(rows), t[0], t[-1]))
    print('overall ATE rmse/max: %s' % f(res['overall']))
    for k, s in res['per_true_floor'].items():
        print('  true floor %d: %s' % (k, f(s)))
    print('floor accuracy: all %.4f, outside transitions %s' % (res['floor_accuracy_all'], res['floor_accuracy_outside_transitions']))
    print('lost episodes (err>%.2f m): %d %s' % (a.lost, len(lost), lost))
    for r in rides:
        print('ride %s %d->%d [%.1f, %.1f]: no-pose %.1f s, recovery after end %s' % (r['kind'], r['floor_from'], r['floor_to'],
              r['start'], r['end'], r['no_pose_s'], 'never' if r['recovery_s'] is None else '%.2f s' % r['recovery_s']))
    print('time with a pose: %.1f%% (no-pose %.1f s of %.1f s; gaps %s)' % (100 * res['pose_time_fraction'], res['no_pose_total_s'],
          t_end - float(t_all[0]), ['%.1f-%.1f' % g for g in gaps]))
    ftm = res['floor_time']
    if ftm:
        pc = lambda v: 'n/a' if v is None else '%.2f%%' % (100 * v)
        print('floor (time-based, belief.csv, %.1f s): strict %s, tolerant %s, outside transitions %s; wrong time strict %.2f s'
              % (ftm['duration_s'], pc(ftm['strict']), pc(ftm['tolerant']), pc(ftm['outside_transitions']), ftm['wrong_time_strict_s']))
        print('  switches %d, spurious %d %s; spurious transitioning episodes %s' % (ftm['n_switches'], ftm['n_spurious_switches'],
              ftm['spurious_switches'], ftm['spurious_transitioning_episodes']))
        for l in ftm['switch_latency']:
            print('  switch %s %d->%d (ride end %.1f): latency %s' % (l['kind'], l['floor_from'], l['floor_to'], l['end'],
                  'none' if l['latency_s'] is None else '%.2f s' % l['latency_s']))
    if a.map_dir:
        g = res['global_frame']
        print('global frame (one T_world_map, fit rmse %.3f m on %d kf): overall %s; lost episodes %d' % (
            res['global_frame_fit_residual_rmse'], res['global_frame_fit_n_keyframes'], f(g['overall']), g['n_lost_episodes']))
        for k, s in g['per_true_floor'].items():
            print('  true floor %d: %s' % (k, f(s)))


if __name__ == '__main__':
    main()
