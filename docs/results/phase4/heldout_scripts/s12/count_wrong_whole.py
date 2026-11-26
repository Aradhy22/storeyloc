#!/usr/bin/env python3
"""Wrong poses over a WHOLE replay (part (c) of the done-check block of the s12 held-out driver; reported, no criterion).
Adapted from data/results/phase4/t11d_smoke/count_wrong_whole.py (T11d smoke script): the same conventions, now importable, with the recording and map
prefix as arguments instead of hard-coded s11 paths, and with the INJECTED pose counted separately.

Conventions of eval_kidnap.py (imported, not modified): load_poses places the published pose (floor id + pose in that floor's frame) in the world with
the floor's survey registration and compares it with the GT pose; a pose with a world-frame error > 1.0 m is WRONG (eval_kidnap's wrong-pose threshold);
the exposure of a wrong pose is the time until the next pose, capped at HOLD_CAP (0.25 s). Poses outside the GT time range are dropped, as in eval_kidnap.
The INJECTED pose (kidnap trials): the published pose(s) with stamp in [tk - 0.01, tk + 0.25 s] on the kidnap floor whose floor-frame xy is within 0.05 m
of the injected wrong pose (/initialpose + /coordinator/force_pose at tk: the coordinator republishes it as its belief; it is wrong by construction,
3..15 m off). They are counted in `n_injected` and NOT in `n_other` / the episodes: n_wrong = n_injected + n_other. `n_other_before_tk` counts stamps < tk,
`n_other_after_tk` stamps >= tk (the localizer publishes its own, also wrong, pose with the same stamp tk right after the injected one).

usage: count_wrong_whole.py [--rec s12] [--root data/sim/three_floor_identical] [--prefix data/maps/p3_s06b_floor] [--trials trials.yaml --id <trial id>]
                            <run_dir> [tk]
  --trials/--id: take tk, the kidnap floor and the injected pose from the trial entry (otherwise only tk, if given, splits before / after and no pose is
  counted as injected).
Prints the number of published poses, of wrong poses (injected counted separately), the exposure and every contiguous wrong episode (gap < 1 s).
Import: count_wrong_whole.analyse(run_dir, gt, Tw, tk=None, inj=None) -> dict; count_wrong_whole.report(res) -> list of lines.
"""
import argparse, csv, os, sys
sys.dont_write_bytecode = True
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '../../../../..'))
sys.path.insert(0, os.path.join(WS, 'src/storeyloc_localization/scripts'))
import eval_kidnap as E   # noqa: E402  (frozen scorer: load_poses, HOLD_CAP)

WRONG_M = 1.0            # a pose more than 1 m from GT is wrong (eval_kidnap.py)
INJ_AFTER_S = 0.25       # the injected pose is published within this long after tk
INJ_RADIUS_M = 0.05      # ... at the injected floor-frame xy within this radius
GAP_S = 1.0              # wrong poses less than this apart belong to one episode


def load_context(root, prefix, rec):
    """(gt array, {floor: 4x4 survey registration}) for recording `rec`."""
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (prefix, k)).reshape(4, 4) for k in range(3)}
    gt = np.loadtxt(os.path.join(root, rec, 'groundtruth.tum'))
    return gt, Tw


def _raw_floor_xy(run, gt):
    """floor id and floor-frame xy of the published poses, with eval_kidnap.load_poses' GT-range filter (so the arrays align with its output)."""
    rows = list(csv.DictReader(open(os.path.join(run, 'poses_floor.csv'))))
    t = np.array([float(r['stamp']) for r in rows])
    ok = (t >= gt[0, 0]) & (t <= gt[-1, 0])
    xy = np.array([[float(r['x']), float(r['y'])] for r in rows])[ok]
    fl = np.array([int(r['floor']) for r in rows])[ok]
    return t[ok], fl, xy


def analyse(run, gt, Tw, tk=None, inj=None):
    """inj = dict(floor, x, y) of the injected pose in the floor frame (kidnap trials) or None. Returns a dict, or None if the run has no poses."""
    if not os.path.exists(os.path.join(run, 'poses_floor.csv')):
        return None
    P = E.load_poses(run, Tw, gt)
    if P is None or len(P['t']) == 0:
        return None
    t, err = P['t'], P['err']
    dt = np.minimum(np.diff(t, append=t[-1] + 0.1), E.HOLD_CAP)
    wrong = err > WRONG_M
    injected = np.zeros(len(t), dtype=bool)
    if inj is not None and tk is not None:
        t_raw, fl_raw, xy = _raw_floor_xy(run, gt)
        assert len(t_raw) == len(t) and np.allclose(t_raw, t), 'pose arrays do not align with eval_kidnap.load_poses'
        near = np.hypot(xy[:, 0] - inj['x'], xy[:, 1] - inj['y']) < INJ_RADIUS_M
        injected = wrong & near & (fl_raw == int(inj['floor'])) & (t >= tk - 0.01) & (t <= tk + INJ_AFTER_S)
    other = wrong & ~injected
    res = dict(n_poses=int(len(t)), t_first=float(t[0]), t_last=float(t[-1]), n_wrong=int(wrong.sum()), n_injected=int(injected.sum()), n_other=int(other.sum()),
               exposure_s=float((dt * wrong).sum()), exposure_other_s=float((dt * other).sum()), tk=tk,
               n_other_before_tk=None if tk is None else int((other & (t < tk - 1e-6)).sum()), n_other_after_tk=None if tk is None else int((other & (t >= tk - 1e-6)).sum()),
               max_err_other=float(err[other].max()) if other.any() else None, episodes=[])
    i, n = 0, len(t)
    while i < n:
        if other[i]:
            j = i
            while j + 1 < n and other[j + 1] and t[j + 1] - t[j] < GAP_S:
                j += 1
            res['episodes'].append(dict(t0=float(t[i]), t1=float(t[j]), n=int(j - i + 1), max_err=float(err[i:j + 1].max()), exposure_s=float(dt[i:j + 1].sum())))
            i = j + 1
        else:
            i += 1
    return res


def report(res, max_episodes=8):
    """Lines in the format of the T11d script (poses / before-after tk / episodes), plus the injected-pose split."""
    if res is None:
        return ['no poses']
    L = ['poses %d (%.1f-%.1f s), wrong %d = injected %d + other %d, exposure %.2f s (other %.2f s)' % (
        res['n_poses'], res['t_first'], res['t_last'], res['n_wrong'], res['n_injected'], res['n_other'], res['exposure_s'], res['exposure_other_s'])]
    if res['tk'] is not None:
        L.append('  other wrong poses before tk=%.1f (stamp < tk): %d; at/after tk (stamp >= tk): %d' % (res['tk'], res['n_other_before_tk'], res['n_other_after_tk']))
    for e in res['episodes'][:max_episodes]:
        L.append('  wrong episode %.2f-%.2f s: %d poses, max err %.1f m, exposure %.2f s' % (e['t0'], e['t1'], e['n'], e['max_err'], e['exposure_s']))
    if len(res['episodes']) > max_episodes:
        L.append('  ... %d more episode(s)' % (len(res['episodes']) - max_episodes))
    return L


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run'); ap.add_argument('tk', nargs='?', type=float, default=None)
    ap.add_argument('--rec', default='s12'); ap.add_argument('--root', default=os.path.join(WS, 'data/sim/three_floor_identical'))
    ap.add_argument('--prefix', default=os.path.join(WS, 'data/maps/p3_s06b_floor'))
    ap.add_argument('--trials', default=None); ap.add_argument('--id', default=None)
    a = ap.parse_args()
    tk, inj = a.tk, None
    if a.trials and a.id:
        import yaml
        tr = next(t for t in yaml.safe_load(open(a.trials))['trials'] if t['id'] == a.id)
        if tr['kind'] == 'kidnap':
            tk = tr['tk']; inj = dict(floor=tr['floor'], x=tr['wrong_pose']['x'], y=tr['wrong_pose']['y'])
        a.rec = tr['rec']
    gt, Tw = load_context(a.root, a.prefix, a.rec)
    print('\n'.join(report(analyse(a.run, gt, Tw, tk, inj))))


if __name__ == '__main__':
    main()
