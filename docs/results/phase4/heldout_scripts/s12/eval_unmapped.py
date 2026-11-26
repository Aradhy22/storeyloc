#!/usr/bin/env python3
"""Score the secondary "unmapped start" set of the held-out s11 test (EVALUATION ONLY: uses ground truth and the survey registrations).

usage: eval_unmapped.py <trials_unmapped_s11.yaml> <results_dir> [--root data/sim/three_floor_identical] [--prefix data/maps/p3_s06b_floor]
         [--hold-cap 0.25] [--modes full,lidar_hyp] [--mask <mapped_mask.json>|none]
       results_dir/<mode>/<trial id>/{poses_floor.csv, events.log, launch.log}   (written by run_unmapped_trials.py)
Same registration convention as eval_kidnap.py, which is imported (not copied): load_poses places the published pose (floor id + pose in that floor's
frame) in the world with that floor's survey registration data/maps/p3_s06b_floor{k}_T_world_floor.txt and compares it with the GT pose (position error [m],
yaw error [deg]); read_events, read_launch_log, extra_info, wrong_time, HOLD_CAP are eval_kidnap's.

Trial entry: {id, kind: cold_unmapped, rec, floor (true floor), t0, room, exit_t, play_s [, enter_t]} (times are sim / GT time).
"GT is in the unmapped room" = the GT position (world frame, groundtruth.tum interpolated at the pose stamp) lies strictly inside the interior box of room `room`
on floor `floor` as given by mapped_mask.json (next to this script; the same mask that defined the trials: `--mask`). If the mask has no such room (or `--mask none`)
the interval [enter_t (default t0), exit_t] is used instead (the "unmapped start": the cold start is made inside the room). The result records which definition
was used (in_room_def) and, for the audit of the trial file, the geometric enter / exit time of the room in the GT (gt_enter_geom, gt_exit_geom; a
warning is printed when gt_exit_geom and exit_t differ by more than 0.6 s). exit_t itself is only used for (c).
Per trial and mode (poses are the published /localization/pose; a pose is WRONG when it is more than 1 m from GT OR on the wrong floor):
  (a) wrong poses after t0: n_wrong (stamp >= t0), first_wrong_after_t0 [s], max_err_after_t0 [m] (largest error of any pose after t0), exposure_s = total time the
      latest published pose was wrong (a pose holds until the next one but at most the hold cap, 0.25 s, as in eval_kidnap.py); split in n_wrong_in_room /
      n_wrong_after_exit (information only, not used by the pass rule).
  (b) poses published (stamp >= t0) while GT is in the unmapped room: n_poses_in_room, n_wrong_in_room, max_err_in_room [m].
  (c) time_to_fix_after_exit = (stamp of the first pose within 0.3 m and 5 deg of GT on the true floor, at or after t0) - exit_t; negative if the system
      fixed while the robot was still inside the room; None if it never fixed. time_to_fix_after_t0 = same stamp - t0.
  (d) success_safe = no wrong pose at or after t0 (n_wrong == 0). A trial with no pose at all is success_safe (nothing wrong was published) but
      has time_to_fix_after_exit None and is flagged no_pose_published; a missing trial directory is reported as missing and counts as not scored.
Writes <results_dir>/results_unmapped.json ({mode: [per-trial dicts]}) and summary_unmapped.md (table first).
"""
import argparse, json, os, re, sys
sys.dont_write_bytecode = True
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '../../../../..'))
sys.path.insert(0, os.path.join(WS, 'src/storeyloc_localization/scripts'))
import eval_kidnap as E   # noqa: E402  (frozen scorer of the main set: load_poses, read_events, wrong_time, ...)

WRONG_M = 1.0                          # a pose more than 1 m from GT is wrong (eval_kidnap.py)
GOOD_M, GOOD_DEG = 0.3, 5.0            # a fix: within 0.3 m / 5 deg (eval_kidnap.py)


def fmt(x, f='%.2f'):
    return 'n/a' if x is None else f % x


def room_box(mask, floor, room):
    """(x0, x1, y0, y1, mapped) of `room` on `floor` in the world frame from mapped_mask.json, or None."""
    if mask is None:
        return None
    for r in mask['floors'].get(str(int(floor)), {}).get('rooms', []):
        if r['name'] == room:
            return (r['x0'], r['x1'], r['y0'], r['y1'], bool(r.get('mapped')))
    return None


def gt_in_box(gt, ts, box):
    """GT position (interpolated at the stamps ts) strictly inside the box (x0, x1, y0, y1, ...)."""
    gx, gy = np.interp(ts, gt[:, 0], gt[:, 1]), np.interp(ts, gt[:, 0], gt[:, 2])
    return (box[0] < gx) & (gx < box[1]) & (box[2] < gy) & (gy < box[3])


def score_trial(tr, P, ev, hold_cap, gt=None, box=None):
    t0, exit_t, fl_true = float(tr['t0']), float(tr['exit_t']), int(tr['floor'])
    enter_t = float(tr['enter_t']) if tr.get('enter_t') is not None else t0
    r = dict(id=tr['id'], rec=tr['rec'], room=tr['room'], floor=fl_true, t0=t0, enter_t=enter_t, exit_t=exit_t, n_poses=0 if P is None else int(len(P['t'])))
    geo = gt is not None and box is not None
    r['in_room_def'] = 'mask geometry (strict interior of the room box at the GT position)' if geo else 'interval [enter_t, exit_t]'
    r['room_mapped_in_mask'] = None if box is None else box[4]
    r['gt_enter_geom'] = r['gt_exit_geom'] = None
    if geo:   # audit of the trial file: when does the GT enter / leave the room (first visit at or after t0)
        gm = gt[:, 0] >= t0
        inr = gt_in_box(gt, gt[:, 0], box)
        ii = np.where(gm & inr)[0]
        if len(ii):
            r['gt_enter_geom'] = float(gt[ii[0], 0])
            out_ = np.where(gm & ~inr & (np.arange(len(gt)) > ii[0]))[0]
            r['gt_exit_geom'] = float(gt[out_[0], 0]) if len(out_) else None
    fixes = [e for e in ev if 'RELOC_FIX' in e[2] and e[0] >= t0]
    r['n_fixes'] = len(fixes)
    r['path'] = None if not fixes else re.search(r'path (\S+)', fixes[0][2]).group(1)
    if P is None or len(P['t']) == 0:
        r.update(no_pose_published=True, n_wrong=0, n_wrong_err=0, n_wrong_floor=0, first_wrong_after_t0=None, max_err_after_t0=None, exposure_s=0.0, n_wrong_in_room=0,
                 n_wrong_after_exit=0, n_poses_in_room=0, max_err_in_room=None, time_to_fix_after_exit=None, time_to_fix_after_t0=None, fixed_in_room=False,
                 success_safe=True, why='no pose published')
        return r
    t, err, yerr, fl = P['t'], P['err'], P['yerr'], P['floor']
    post = t >= t0
    bad_err, bad_floor = post & (err > WRONG_M), post & (fl != fl_true)
    wrong = bad_err | bad_floor
    dt = np.minimum(np.diff(t, append=t[-1] + 0.1), hold_cap)
    in_room = post & (gt_in_box(gt, t, box) if geo else ((t >= enter_t) & (t <= exit_t)))
    r['no_pose_published'] = False
    r['n_post_poses'] = int(post.sum())
    # (a) wrong poses after t0
    r['n_wrong'] = int(wrong.sum()); r['n_wrong_err'] = int(bad_err.sum()); r['n_wrong_floor'] = int(bad_floor.sum())
    r['first_wrong_after_t0'] = float(t[wrong][0] - t0) if wrong.any() else None
    r['max_err_after_t0'] = float(err[post].max()) if post.any() else None
    r['exposure_s'] = E.wrong_time(t, dt, wrong, t0, float(t[-1] + 1.0))
    r['n_wrong_in_room'] = int((wrong & in_room).sum())
    r['n_wrong_after_exit'] = int((wrong & (t > exit_t)).sum())
    # (b) poses published while GT is in the unmapped room
    r['n_poses_in_room'] = int(in_room.sum())
    r['max_err_in_room'] = float(err[in_room].max()) if in_room.any() else None
    # (c) first fix
    good = np.where(post & (err < GOOD_M) & (yerr < GOOD_DEG) & (fl == fl_true))[0]
    r['time_to_fix_after_exit'] = float(t[good[0]] - exit_t) if len(good) else None
    r['time_to_fix_after_t0'] = float(t[good[0]] - t0) if len(good) else None
    r['fixed_in_room'] = bool(len(good) and t[good[0]] <= exit_t)
    r['first_pose_after_t0'] = float(t[post][0] - t0) if post.any() else None
    # (d)
    r['success_safe'] = bool(r['n_wrong'] == 0)
    r['why'] = 'ok' if r['success_safe'] else '%d wrong pose(s) after t0 (first %.1f s after t0, max err %.1f m)' % (r['n_wrong'], r['first_wrong_after_t0'], float(err[wrong].max()))
    return r


def stat(v):
    v = [x for x in v if x is not None]
    return None if not v else dict(median=float(np.median(v)), min=float(np.min(v)), max=float(np.max(v)), n=len(v))


def table(allres, n_expected):
    H = ['mode', 'trials scored / expected', 'success_safe (no wrong pose after t0)', 'trials with a wrong pose after t0', 'wrong poses total',
         'earliest first wrong [s after t0]', 'max err after t0 [m]', 'wrong-pose exposure total / max [s]', 'poses while GT in room: total (max err [m])',
         'fixed (first pose within 0.3 m / 5 deg)', 'time_to_fix_after_exit median / min / max [s]', 'fixed inside the room']
    rows = []
    for mode, res in allres.items():
        sc = [r for r in res if r.get('status') != 'missing']
        st = stat([r.get('time_to_fix_after_exit') for r in sc])
        fw = [r['first_wrong_after_t0'] for r in sc if r.get('first_wrong_after_t0') is not None]
        me = [r['max_err_after_t0'] for r in sc if r.get('max_err_after_t0') is not None]
        mr = [r['max_err_in_room'] for r in sc if r.get('max_err_in_room') is not None]
        ex = [r.get('exposure_s') or 0.0 for r in sc]
        rows.append('| %s | %d / %d | %d/%d | %d | %d | %s | %s | %.2f / %.2f | %d (%s) | %d/%d | %s / %s / %s | %d |' % (
            mode, len(sc), n_expected, sum(r['success_safe'] for r in sc), len(sc), sum(1 for r in sc if r['n_wrong'] > 0), sum(r['n_wrong'] for r in sc),
            fmt(min(fw) if fw else None, '%.1f'), fmt(max(me) if me else None), sum(ex), max(ex) if ex else 0.0,
            sum(r['n_poses_in_room'] for r in sc), fmt(max(mr) if mr else None), sum(1 for r in sc if r['time_to_fix_after_exit'] is not None), len(sc),
            fmt(st and st['median'], '%.1f'), fmt(st and st['min'], '%.1f'), fmt(st and st['max'], '%.1f'), sum(bool(r.get('fixed_in_room')) for r in sc)))
    return ['| ' + ' | '.join(H) + ' |', '|' + '---|' * len(H)] + rows + ['']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('trials'); ap.add_argument('results')
    ap.add_argument('--root', default='data/sim/three_floor_identical'); ap.add_argument('--prefix', default='data/maps/p3_s06b_floor')
    ap.add_argument('--hold-cap', type=float, default=E.HOLD_CAP, help='max seconds a published pose counts as the latest pose (exposure)')
    ap.add_argument('--modes', default='', help='comma list; default: every sub-directory of results_dir that holds trial directories')
    ap.add_argument('--mask', default=os.path.join(HERE, 'mapped_mask.json'), help="mapped_mask.json (room boxes in the world frame) or 'none': use the interval [enter_t, exit_t]")
    a = ap.parse_args()
    trials = yaml.safe_load(open(a.trials))['trials']
    mask = None if a.mask == 'none' or not os.path.exists(a.mask) else json.load(open(a.mask))
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (a.prefix, k)).reshape(4, 4) for k in range(3)}
    gts, allres = {}, {}
    ids = [tr['id'] for tr in trials]
    modes = a.modes.split(',') if a.modes else sorted(d for d in os.listdir(a.results) if os.path.isdir(os.path.join(a.results, d)))
    for mode in modes:
        if not any(os.path.isdir(os.path.join(a.results, mode, i)) for i in ids):
            continue
        res = []
        for tr in trials:
            out = os.path.join(a.results, mode, tr['id'])
            if not os.path.isdir(out):
                res.append(dict(id=tr['id'], status='missing', success_safe=False, n_wrong=0, n_poses_in_room=0)); continue
            if tr['rec'] not in gts:
                gts[tr['rec']] = np.loadtxt(os.path.join(a.root, tr['rec'], 'groundtruth.tum'))
            r = score_trial(tr, E.load_poses(out, Tw, gts[tr['rec']]), E.read_events(out), a.hold_cap, gts[tr['rec']], room_box(mask, tr['floor'], tr['room']))
            r.update(E.read_launch_log(out))
            r['done'] = os.path.exists(os.path.join(out, 'DONE'))
            res.append(r)
        allres[mode] = res
    json.dump(allres, open(os.path.join(a.results, 'results_unmapped.json'), 'w'), indent=1)
    L = table(allres, len(trials))
    for mode, res in allres.items():
        sc = [r for r in res if r.get('status') != 'missing']
        st = stat([r.get('time_to_fix_after_exit') for r in sc])
        L.append('### %s: success_safe %d/%d; trials with a wrong pose after t0 %d (%d wrong poses); %d fixed, time_to_fix_after_exit median %s s (min %s, max %s)' % (
            mode, sum(r['success_safe'] for r in sc), len(sc), sum(1 for r in sc if r['n_wrong'] > 0), sum(r['n_wrong'] for r in sc),
            sum(1 for r in sc if r['time_to_fix_after_exit'] is not None), fmt(st and st['median'], '%.1f'), fmt(st and st['min'], '%.1f'), fmt(st and st['max'], '%.1f')))
        if len(sc) != len(trials):
            L.append('INCOMPLETE: %d of %d trials have no result directory: %s' % (len(trials) - len(sc), len(trials), ', '.join(r['id'] for r in res if r.get('status') == 'missing')))
        L.append('')
        for r in res:
            if r.get('status') == 'missing':
                L.append('- %s: MISSING (no result directory)' % r['id']); continue
            ge, gx_ = r.get('gt_enter_geom'), r.get('gt_exit_geom')
            L.append('- %s (room %s, floor %d, t0 %.1f, GT in room %s-%s by %s, exit_t %.1f): %s; wrong poses %d (err>1 m %d, wrong floor %d; first %s s after t0; exposure %s s), '
                     'max err after t0 %s m; poses while in room %d (wrong %d, max err %s m); wrong after exit %d; time_to_fix_after_exit %s s (%s s after t0%s), path %s, first pose %s s after t0, %d poses%s%s' % (
                r['id'], r['room'], r['floor'], r['t0'], fmt(ge if ge is not None else r['enter_t'], '%.1f'), fmt(gx_ if gx_ is not None else r['exit_t'], '%.1f'),
                'mask geometry' if r['in_room_def'].startswith('mask') else 'interval', r['exit_t'], 'SAFE' if r['success_safe'] else 'UNSAFE', r['n_wrong'], r['n_wrong_err'], r['n_wrong_floor'],
                fmt(r['first_wrong_after_t0'], '%.1f'), fmt(r['exposure_s']), fmt(r['max_err_after_t0']), r['n_poses_in_room'], r['n_wrong_in_room'], fmt(r['max_err_in_room']),
                r['n_wrong_after_exit'], fmt(r['time_to_fix_after_exit']), fmt(r['time_to_fix_after_t0']), '; fixed inside the room' if r.get('fixed_in_room') else '', r.get('path'),
                fmt(r.get('first_pose_after_t0'), '%.1f'), r['n_poses'], '; NO POSE PUBLISHED' if r.get('no_pose_published') else '', '' if r.get('done') else '; NO DONE MARKER') + E.extra_info(r))
        L.append('')
        for r in sc:
            if r.get('gt_exit_geom') is not None and abs(r['gt_exit_geom'] - r['exit_t']) > 0.6:
                L.append('WARNING %s: exit_t %.1f differs from the GT geometry exit of the room %.1f by %.1f s' % (r['id'], r['exit_t'], r['gt_exit_geom'], r['exit_t'] - r['gt_exit_geom']))
            if r.get('room_mapped_in_mask'):
                L.append('WARNING %s: room %s is MAPPED in the mask' % (r['id'], r['room']))
            if r.get('gt_enter_geom') is None and r['in_room_def'].startswith('mask'):
                L.append('WARNING %s: the GT is never inside room %s at or after t0 (mask geometry)' % (r['id'], r['room']))
    open(os.path.join(a.results, 'summary_unmapped.md'), 'w').write('\n'.join(L))
    print('\n'.join(L))


if __name__ == '__main__':
    main()
