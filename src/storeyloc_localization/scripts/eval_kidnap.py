#!/usr/bin/env python3
"""Score the cold-start / kidnap trials (EVALUATION ONLY: uses ground truth and the survey registrations).

usage: eval_kidnap.py <trials.yaml> <results_dir> [--root data/sim/three_floor_identical] [--prefix data/maps/p3_s06b_floor]
       results_dir/<mode>/<trial id>/{poses_floor.csv, events.log}   mode in {camera, lidar_only}
Error convention of eval_multifloor.py: the published pose (floor id + pose in that floor's frame) is placed in the world with
that floor's survey registration and compared with the GT pose (position error [m], yaw error [deg]).
Cold start trial (t0 = start of the pipeline, no initial pose/floor): false_accept = ANY wrong pose published after t0 (there is no
  detection event to excuse it); exposure_s = the time those poses were the latest pose;
  success = a published pose within 0.3 m and 5 deg of GT (on the true floor) at most 10 s after t0 AND no confident wrong pose
  (> 1 m) published at any time in the run. time-to-fix = that first good pose - t0. Path from the RELOC_FIX event.
Kidnap trial (wrong /initialpose + /coordinator/force_pose injected at tk). Definitions (all times are stamps, poses are the published
  /localization/pose, "wrong" = more than 1 m from GT):
  detection = first coordinator event at or after tk of {pose rejected by map verification, localizer lost, relocalization search
    (lost|crosscheck), camera cross-check: N consistent disagreements}; detection_latency = detection - tk.
  exposure_pre_detection_s = (a) time between tk and the detection during which the latest published pose was wrong. A pose counts
    until the next pose arrives but at most --hold-cap seconds (default 0.25 s, the pose stream runs at about 10 Hz: a longer gap
    means the stream stopped, i.e. the poses were withheld). Clipped at the detection. This is inherent to the injection: it IS the
    detection latency. If the kidnap is never detected, all the wrong-pose time up to the end counts as pre-detection exposure.
  exposure_post_detection_s = the same wrong-pose time after the detection (poses should be withheld by then, so ideally 0; up to one
    hold-cap of it is an artefact of the hold assumption on the last pose); n_wrong_after_detection counts the wrong poses
    published after the detection (the unambiguous number).
  exposure_s = (a) + post-detection part: all wrong-pose time after tk.
  false_accept = (b) a confident wrong pose (> 1 m) published AFTER the system's first relocalization / acceptance event following tk
    (first coordinator RELOC_FIX event with stamp >= tk): the relocalizer accepted something wrong (or accepted late and a wrong pose
    followed). Poses published before that event are detection latency, not a false accept.
  wrong_pose_any_after_tk = ANY wrong pose published after tk (the strictest reading, kept as an additional column so nothing is
    hidden; n_wrong_published counts them).
  false_accept_after_recovery = wrong pose after the first good pose (used by the success rule).
  recovery = first pose within 0.3 m / 5 deg of GT on the true floor that comes after tk, after the detection (or after the first
    wrong pose, whichever is earlier) and after the first wrong pose; success = recovered within 15 s of tk AND no wrong pose after
    the recovery.
  A kidnap is "effective" if a wrong pose was published after tk or the coordinator detected it.
Writes <results_dir>/results.json and summary.md.
"""
import argparse, csv, json, math, os, re
import numpy as np
import yaml


def yaw_of_q(qx, qy, qz, qw):
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load_poses(out, Tw, gt):
    path = os.path.join(out, 'poses_floor.csv')
    if not os.path.exists(path):
        return None
    rows = list(csv.DictReader(open(path)))
    if not rows:
        return None
    t = np.array([float(r['stamp']) for r in rows]); fl = np.array([int(r['floor']) for r in rows])
    p = np.array([[float(r[k]) for k in ('x', 'y', 'z')] for r in rows])
    yaw = np.array([yaw_of_q(*[float(r[k]) for k in ('qx', 'qy', 'qz', 'qw')]) for r in rows])
    pw = np.array([(Tw[f] @ np.append(q, 1))[:3] for f, q in zip(fl, p)])
    yw = yaw + np.array([math.atan2(Tw[f][1, 0], Tw[f][0, 0]) for f in fl])
    g_t = gt[:, 0]
    ok = (t >= g_t[0]) & (t <= g_t[-1])
    t, fl, pw, yw = t[ok], fl[ok], pw[ok], yw[ok]
    gp = np.column_stack([np.interp(t, g_t, gt[:, k]) for k in (1, 2, 3)])
    gq = np.array([yaw_of_q(*gt[min(np.searchsorted(g_t, s), len(g_t) - 1), 4:8]) for s in t])
    err = np.linalg.norm(pw - gp, axis=1)
    yerr = np.degrees(np.abs(wrap(yw - gq)))
    return dict(t=t, floor=fl, err=err, yerr=yerr)


def read_events(out):
    ev = []
    path = os.path.join(out, 'events.log')
    if not os.path.exists(path):
        return ev
    for line in open(path):
        m = re.match(r'(\S+) (\S+) (\{.*\})', line.strip())
        if not m:
            continue
        try:
            j = json.loads(m.group(3))
        except Exception:
            continue
        ev.append((float(j.get('t', m.group(1))), j.get('type', ''), j.get('text', ''), m.group(2)))
    return ev


HOLD_CAP = 0.25   # s, see the docstring (--hold-cap)


def wrong_time(t, dt, wrong, lo, hi):
    """Time within [lo, hi] during which the latest published pose was wrong (pose i holds over [t_i, t_i + dt_i])."""
    a = np.maximum(t, lo)
    b = np.minimum(t + dt, hi)
    return float((np.maximum(b - a, 0.0) * wrong).sum())


def read_launch_log(out):
    """Camera query counters and VIO/odometry availability from launch.log (floor_coordinator shutdown lines, vio_node init lines)."""
    d = dict(cam_queries=None, cam_queries_searching=None, odom_msgs=None, hyp_scans=None, hyp_scans_odom=None, vio_init_t=None,
             vio_failed=False, crosscheck_alarms=None, crosscheck_started=None)
    path = os.path.join(out, 'launch.log')
    if not os.path.exists(path):
        return d
    txt = open(path, errors='replace').read()
    m = re.search(r'camera: queries=(\d+) \(while searching (\d+)\) results=(\d+)', txt)
    if m:
        d['cam_queries'], d['cam_queries_searching'] = int(m.group(1)), int(m.group(2))
    m = re.search(r'odometry: (\d+) message\(s\) received; hypothesis-tracking scans (\d+), of which with odometry (\d+)', txt)
    if m:
        d['odom_msgs'], d['hyp_scans'], d['hyp_scans_odom'] = int(m.group(1)), int(m.group(2)), int(m.group(3))
    m = re.search(r'static init at t=([\d.]+)', txt)
    if m:
        d['vio_init_t'] = float(m.group(1))
    d['vio_failed'] = 'static initialisation failed' in txt
    return d


GOOD = lambda P, i: (P['err'][i] < 0.3) & (P['yerr'][i] < 5.0)


def eval_cold(tr, P, ev, fl_true):
    t0 = tr['t0']
    r = dict(id=tr['id'], rec=tr['rec'], t0=t0, true_floor=fl_true, n_poses=0 if P is None else int(len(P['t'])))
    fixes = [e for e in ev if 'RELOC_FIX' in e[2]]
    r['path'] = None if not fixes else re.search(r'path (\S+)', fixes[0][2]).group(1)
    r['n_fixes'] = len(fixes)
    if P is None or len(P['t']) == 0:
        r.update(success=False, time_to_fix=None, false_accept=False, exposure_s=0.0, max_err=None, why='no pose published')
        return r
    t, err, yerr, fl = P['t'], P['err'], P['yerr'], P['floor']
    good = (err < 0.3) & (yerr < 5.0) & (fl == fl_true)
    idx = np.where(good)[0]
    ttf = float(t[idx[0]] - t0) if len(idx) else None
    wrong = err > 1.0
    r['time_to_fix'] = ttf
    r['first_pose_s'] = float(t[0] - t0)
    r['n_wrong_poses'] = int(wrong.sum())
    r['wrong_pose_times'] = [round(float(x - t0), 2) for x in t[wrong][:5]]
    r['false_accept'] = bool(wrong.any())
    dt_ = np.minimum(np.diff(t, append=t[-1] + 0.1), HOLD_CAP)
    r['exposure_s'] = float((dt_ * wrong).sum())
    r['max_err'] = float(err.max())
    r['err_at_first_pose'] = [float(err[0]), float(yerr[0])]
    after = err[idx[0]:] if len(idx) else err
    r['rmse_after_fix'] = float(np.sqrt((after ** 2).mean()))
    r['success'] = bool(ttf is not None and ttf <= 10.0 and not wrong.any())
    r['why'] = 'ok' if r['success'] else ('no good pose within 10 s' if (ttf is None or ttf > 10.0) else 'confident wrong pose published')
    return r


def eval_kidnap(tr, P, ev):
    tk = tr['tk']
    r = dict(id=tr['id'], rec=tr['rec'], tk=tk, floor=tr['floor'], offset_m=tr['offset_m'], n_poses=0 if P is None else int(len(P['t'])))
    det_re = re.compile(r'pose rejected by map verification|localizer lost|relocalization search \((lost|crosscheck)\)|camera cross-check: \d+ consistent')
    det = [e[0] for e in ev if e[0] >= tk and det_re.search(e[2])]
    r['detection_latency'] = float(det[0] - tk) if det else None
    fixes = [e for e in ev if 'RELOC_FIX' in e[2] and e[0] >= tk]
    r['path'] = None if not fixes else re.search(r'path (\S+)', fixes[0][2]).group(1)
    if P is None or len(P['t']) == 0:
        r.update(success=False, recovery_time=None, false_accept=False, wrong_pose_any_after_tk=False, false_accept_after_recovery=False, exposure_s=0.0,
                 exposure_pre_detection_s=0.0, exposure_post_detection_s=0.0, why='no pose published')
        return r
    t, err, yerr, fl = P['t'], P['err'], P['yerr'], P['floor']
    idx = np.arange(len(t))
    post = t > tk
    dt = np.minimum(np.diff(t, append=t[-1] + 0.1), HOLD_CAP)
    wr = np.where(post & (err > 1.0))[0]
    # (b) false accept = a confident wrong pose published after the first relocalization / acceptance event (RELOC_FIX) following tk
    t_fix = fixes[0][0] if fixes else None
    r['first_fix_after_tk'] = None if t_fix is None else float(t_fix - tk)
    fa_idx = np.where((t > t_fix) & (err > 1.0))[0] if t_fix is not None else np.array([], dtype=int)
    r['false_accept'] = bool(len(fa_idx))
    r['n_wrong_after_first_fix'] = int(len(fa_idx))
    # additional column: any wrong pose after tk, whatever the system did
    r['wrong_pose_any_after_tk'] = bool(len(wr))
    r['n_wrong_published'] = int(len(wr))
    wrongmask = (err > 1.0)
    t_det = float(det[0]) if det else float(t[-1] + 1.0)
    # (a) wrong-pose time between tk and the detection (detection latency), then the part after the detection
    r['exposure_pre_detection_s'] = wrong_time(t, dt, wrongmask, tk, t_det)
    r['exposure_post_detection_s'] = wrong_time(t, dt, wrongmask, t_det, float(t[-1] + 1.0))
    r['exposure_s'] = r['exposure_pre_detection_s'] + r['exposure_post_detection_s']
    r['n_wrong_after_detection'] = int(((t > t_det) & wrongmask).sum()) if det else 0
    r['detected'] = det != []
    if len(wr) == 0 and not det:
        r.update(effective=False, success=False, recovery_time=None, false_accept_after_recovery=False,
                 why='kidnap had no visible effect (no pose >1 m off after tk, nothing detected)',
                 max_err=float(err[post].max()) if post.any() else None)
        return r
    r['effective'] = True
    # reference for the recovery: the detection (poses may be withheld before any wrong pose is published) or the first wrong pose
    t_ref = det[0] if det else float(t[wr[0]])
    if len(wr):
        t_ref = min(t_ref, float(t[wr[0]]))
        r['wrong_start_after_tk'] = float(t[wr[0]] - tk)
    rec = np.where((t > t_ref) & (err < 0.3) & (yerr < 5.0) & (fl == tr['floor']) & (t > tk))[0]
    if len(wr):
        rec = rec[t[rec] > t[wr[0]]]   # the first good pose after the first wrong one
    if len(rec) == 0:
        r.update(success=False, recovery_time=None, false_accept_after_recovery=False, why='never recovered')
        return r
    ri = rec[0]
    r['recovery_time'] = float(t[ri] - tk)
    wrong_after = np.where((idx > ri) & (err > 1.0))[0]
    r['false_accept_after_recovery'] = bool(len(wrong_after))
    r['n_wrong_after_recovery'] = int(len(wrong_after))
    r['success'] = bool(r['recovery_time'] <= 15.0 and not len(wrong_after))
    r['why'] = 'ok' if r['success'] else ('recovered too late' if r['recovery_time'] > 15.0 else 'wrong pose after recovery')
    return r


def stat(v):
    v = [x for x in v if x is not None]
    return None if not v else dict(median=float(np.median(v)), max=float(np.max(v)), n=len(v))


def fmt(x, f='%.2f'):
    return 'n/a' if x is None else f % x


def extra_info(r):
    o = ''
    if r.get('cam_queries') is not None:
        o += '; camera queries %d (%d while searching)' % (r['cam_queries'], r['cam_queries_searching'])
    if r.get('odom_msgs') is not None and (r['odom_msgs'] > 0 or r.get('vio_failed') or r.get('vio_init_t') is not None):
        o += '; VIO %s, /vio/odom messages %d, hypothesis scans with odometry %s/%s' % (
            'initialised at %.1f' % r['vio_init_t'] if r.get('vio_init_t') is not None else ('FAILED to initialise' if r.get('vio_failed') else 'not initialised'),
            r['odom_msgs'], r.get('hyp_scans_odom'), r.get('hyp_scans'))
    if r.get('crosscheck_alarms'):
        o += '; cross-check alarms %d%s' % (r['crosscheck_alarms'], '' if 'crosscheck_alarms_before_tk' not in r else ' (before tk: %d)' % r['crosscheck_alarms_before_tk'])
    return o


def table(allres):
    """One markdown table over modes x kinds."""
    from collections import Counter
    H = ['mode / kind', 'success', 'false accept (b)', 'any wrong pose after tk/t0', 'pre-detection exposure total / max [s]',
         'time-to-fix / recovery median / max [s]', 'detection latency median / max [s]', 'path used', 'camera queries total (while searching)',
         'VIO odometry']
    rows = []
    for mode, res in allres.items():
        for kind in ('cold', 'kidnap'):
            rs = [r for r in res if r['kind'] == kind]
            if not rs:
                continue
            ns = sum(r['success'] for r in rs)
            fa = sum(bool(r.get('false_accept')) for r in rs)
            anyw = sum(bool(r.get('wrong_pose_any_after_tk', r.get('false_accept'))) for r in rs)
            if kind == 'cold':
                pre = [r.get('exposure_s') or 0.0 for r in rs]
                key = 'time_to_fix'
            else:
                pre = [r.get('exposure_pre_detection_s') or 0.0 for r in rs]
                key = 'recovery_time'
            st = stat([r.get(key) for r in rs if r['success']])
            ds = stat([r.get('detection_latency') for r in rs]) if kind == 'kidnap' else None
            paths = Counter(r.get('path') or 'none' for r in rs)
            cq = [r.get('cam_queries') for r in rs if r.get('cam_queries') is not None]
            cqs = [r.get('cam_queries_searching') or 0 for r in rs if r.get('cam_queries') is not None]
            vio_rs = [r for r in rs if r.get('odom_msgs') is not None]
            n_odom = sum(1 for r in vio_rs if r['odom_msgs'] > 0)
            hs = sum(r.get('hyp_scans') or 0 for r in vio_rs); ho = sum(r.get('hyp_scans_odom') or 0 for r in vio_rs)
            vio = ('%d/%d trials received /vio/odom; %d of %d hypothesis scans had odometry' % (n_odom, len(vio_rs), ho, hs)) if (vio_rs and any(r['odom_msgs'] > 0 for r in vio_rs)) else '-'
            rows.append('| %s / %s | %d/%d | %d | %d | %.1f / %.1f | %s / %s | %s | %s | %s | %s |' % (
                mode, kind, ns, len(rs), fa, anyw, sum(pre), max(pre), fmt(st and st['median']), fmt(st and st['max']),
                'n/a' if kind == 'cold' else '%s / %s' % (fmt(ds and ds['median']), fmt(ds and ds['max'])),
                ', '.join('%s x%d' % kv for kv in sorted(paths.items())),
                '-' if not cq else '%d (%d)' % (sum(cq), sum(cqs)), vio))
    return ['| ' + ' | '.join(H) + ' |', '|' + '---|' * len(H)] + rows + ['']


def main():
    global HOLD_CAP
    ap = argparse.ArgumentParser()
    ap.add_argument('trials'); ap.add_argument('results')
    ap.add_argument('--root', default='data/sim/three_floor_identical'); ap.add_argument('--prefix', default='data/maps/p3_s06b_floor')
    ap.add_argument('--hold-cap', type=float, default=HOLD_CAP, help='max seconds a published pose counts as the latest pose (exposure)')
    a = ap.parse_args()
    HOLD_CAP = a.hold_cap
    trials = yaml.safe_load(open(a.trials))['trials']
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (a.prefix, k)).reshape(4, 4) for k in range(3)}
    gts = {}
    allres = {}
    for mode in sorted(d for d in os.listdir(a.results) if os.path.isdir(os.path.join(a.results, d))):
        res = []
        for tr in trials:
            out = os.path.join(a.results, mode, tr['id'])
            if not os.path.isdir(out):
                continue
            if tr['rec'] not in gts:
                gts[tr['rec']] = np.loadtxt(os.path.join(a.root, tr['rec'], 'groundtruth.tum'))
            P = load_poses(out, Tw, gts[tr['rec']])
            ev = read_events(out)
            res.append(eval_cold(tr, P, ev, tr['true_floor']) if tr['kind'] == 'cold' else eval_kidnap(tr, P, ev))
            res[-1]['kind'] = tr['kind']
            res[-1].update(read_launch_log(out))
            res[-1]['crosscheck_alarms'] = sum(1 for e in ev if re.search(r'camera cross-check: \d+ consistent', e[2]))
            if tr['kind'] == 'kidnap':
                res[-1]['crosscheck_alarms_before_tk'] = sum(1 for e in ev if e[0] < tr['tk'] and re.search(r'camera cross-check: \d+ consistent', e[2]))
        if res:
            allres[mode] = res
    json.dump(allres, open(os.path.join(a.results, 'results.json'), 'w'), indent=1)
    L = table(allres)
    for mode, res in allres.items():
        for kind in ('cold', 'kidnap'):
            rs = [r for r in res if r['kind'] == kind]
            if not rs:
                continue
            ns = sum(r['success'] for r in rs)
            fa = sum(bool(r.get('false_accept')) for r in rs)
            fa2 = sum(bool(r.get('false_accept_after_recovery')) for r in rs)
            fa3 = sum(bool(r.get('wrong_pose_any_after_tk')) for r in rs)
            exps = [r.get('exposure_s') or 0.0 for r in rs]
            key = 'time_to_fix' if kind == 'cold' else 'recovery_time'
            st = stat([r.get(key) for r in rs if r['success']])
            if kind == 'cold':
                L.append('### %s / cold: success %d/%d (%.0f %%), false accepts (any wrong pose >1 m published after t0) %d, wrong-pose exposure total %.1f s (max %.1f s), %s median %s s max %s s' % (
                    mode, ns, len(rs), 100.0 * ns / len(rs), fa, sum(exps), max(exps), key, fmt(st and st['median']), fmt(st and st['max'])))
            else:
                pre = [r.get('exposure_pre_detection_s') or 0.0 for r in rs]
                post = [r.get('exposure_post_detection_s') or 0.0 for r in rs]
                L.append('### %s / kidnap: success %d/%d (%.0f %%), %s median %s s max %s s' % (
                    mode, ns, len(rs), 100.0 * ns / len(rs), key, fmt(st and st['median']), fmt(st and st['max'])))
                L.append('false accepts (b: wrong pose >1 m published after the first relocalization event after tk) %d; wrong pose published at any time after tk (additional) %d; wrong pose after the recovery (success rule) %d' % (fa, fa3, fa2))
                L.append('(a) wrong-pose exposure before detection (= detection latency, inherent to the injection): total %.1f s, max %.1f s; after detection: total %.2f s, max %.2f s (%d wrong poses published after a detection)' % (
                    sum(pre), max(pre), sum(post), max(post), sum(r.get('n_wrong_after_detection') or 0 for r in rs)))
                ds = stat([r.get('detection_latency') for r in rs])
                L.append('detection latency median %s s max %s s (%d detected of %d)' % (
                    fmt(ds and ds['median']), fmt(ds and ds['max']), sum(1 for r in rs if r.get('detection_latency') is not None), len(rs)))
            L.append('')
            for r in rs:
                if kind == 'cold':
                    L.append('- %s (t0 %.1f, floor %d): %s; time-to-fix %s s, path %s, first pose %s s after start (err %s), n wrong poses %s (exposure %s s), max err %s m, %s' % (
                        r['id'], r['t0'], r['true_floor'], 'SUCCESS' if r['success'] else 'FAIL', fmt(r.get('time_to_fix')), r.get('path'),
                        fmt(r.get('first_pose_s')), 'n/a' if not r.get('err_at_first_pose') else '%.2f m / %.1f deg' % tuple(r['err_at_first_pose']),
                        r.get('n_wrong_poses'), fmt(r.get('exposure_s')), fmt(r.get('max_err')), r['why']) + extra_info(r))
                else:
                    L.append('- %s (tk %.1f, floor %d, offset %.1f m): %s; detection %s s, recovery %s s, path %s, exposure before detection %s s / after %s s (%s wrong poses, %s after detection), '
                             'false accept (b) %s, wrong pose any time after tk %s, wrong poses after recovery %s, %s' % (
                        r['id'], r['tk'], r['floor'], r['offset_m'], 'SUCCESS' if r['success'] else 'FAIL', fmt(r.get('detection_latency')),
                        fmt(r.get('recovery_time')), r.get('path'), fmt(r.get('exposure_pre_detection_s')), fmt(r.get('exposure_post_detection_s')),
                        r.get('n_wrong_published'), r.get('n_wrong_after_detection'), 'YES' if r.get('false_accept') else 'no',
                        'YES' if r.get('wrong_pose_any_after_tk') else 'no', r.get('n_wrong_after_recovery'), r['why']) + extra_info(r))
            L.append('')
    open(os.path.join(a.results, 'summary.md'), 'w').write('\n'.join(L))
    print('\n'.join(L))


if __name__ == '__main__':
    main()
