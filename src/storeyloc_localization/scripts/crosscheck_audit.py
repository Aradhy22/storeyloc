#!/usr/bin/env python3
"""Audit of the camera cross-check on whole runs with an initial pose (EVALUATION ONLY: uses ground truth).

usage: crosscheck_audit.py <run_dir> <recording_dir> [--prefix data/maps/p3_s06b_floor] [--json out.json]
A run dir holds poses_floor.csv + events.log (recorder output of localize_multifloor.launch.py).
Alarm = a coordinator event "camera cross-check: N consistent disagreements ..." (the cross-check opened hypothesis tracking; scans are gated and no
pose is published until it resolves). For each alarm:
  tracked_err = position error [m] of the last published pose at or before the alarm (GT, via the per-floor survey registration)
  false alarm = tracked_err < 0.5 m (the tracked pose was correct per GT; 0.5 m is the lost-episode threshold of eval_multifloor.py)
  outcome = how the episode ended: accepted (RELOC_FIX reason crosscheck), resumed (timeout: tracked hypothesis kept) or lost-search
  (the tracked pose stopped fitting: continued as a lost search)
  gap = seconds without a published pose from the last pose before the alarm to the first pose after the re-initialisation
  err_after = position error of the first pose after the episode
Also counts every individual camera check (disagreement counted / ignored) and all pose gaps longer than 0.5 s of the whole run.
"""
import argparse, json, os, re, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_kidnap as E   # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run'); ap.add_argument('rec')
    ap.add_argument('--prefix', default='data/maps/p3_s06b_floor'); ap.add_argument('--json', default='')
    a = ap.parse_args()
    Tw = {k: np.loadtxt('%s%d_T_world_floor.txt' % (a.prefix, k)).reshape(4, 4) for k in range(3)}
    gt = np.loadtxt(os.path.join(a.rec, 'groundtruth.tum'))
    P = E.load_poses(a.run, Tw, gt)
    ev = E.read_events(a.run)
    t, err = P['t'], P['err']
    alarms = [e for e in ev if re.search(r'camera cross-check: \d+ consistent', e[2])]
    counted = sum(1 for e in ev if 'DISAGREEMENT counted' in e[2])
    ignored = sum(1 for e in ev if re.search(r'camera cross-check: camera pose .* ignored', e[2]))
    inits = [e for e in ev if e[1] == 'initialpose']
    out = dict(run=a.run, n_alarms=len(alarms), n_checks_counted=counted, n_checks_ignored=ignored, alarms=[])
    for e in alarms:
        ta = e[0]
        before = np.where(t <= ta)[0]
        i0 = before[-1] if len(before) else None
        te = [x for x in inits if x[0] > ta]
        t_end = te[0][0] if te else None
        after = np.where(t > (t_end if t_end is not None else ta))[0]
        i1 = after[0] if len(after) else None
        seg = [x[2] for x in ev if ta < x[0] <= (t_end if t_end is not None else ta + 20) and ('RELOC_FIX' in x[2] or 'cross-check unresolved' in x[2] or 'lost search' in x[2])]
        if any('RELOC_FIX reason crosscheck' in s for s in seg):
            outcome = 'accepted'
        elif any('resuming with the tracked hypothesis' in s for s in seg):
            outcome = 'resumed (timeout, tracked hypothesis kept)'
        elif any('continuing as a lost search' in s for s in seg):
            outcome = 'lost-search'
        else:
            outcome = 'unresolved'
        te_err = None if i0 is None else float(err[i0])
        d = dict(t=ta, tracked_err=te_err, false_alarm=bool(te_err is not None and te_err < 0.5), outcome=outcome,
                 gap=None if (i0 is None or i1 is None) else float(t[i1] - t[i0]), err_after=None if i1 is None else float(err[i1]),
                 reinit_t=t_end)
        out['alarms'].append(d)
    dt = np.diff(t)
    gaps = [(float(t[i]), float(t[i + 1])) for i in np.where(dt > 0.5)[0]]
    out['gaps'] = gaps
    out['n_false_alarms'] = sum(1 for d in out['alarms'] if d['false_alarm'])
    L = ['%s: %d alarm(s) (%d false: tracked pose correct per GT), %d individual camera checks counted as disagreement, %d ignored; %d pose gap(s) > 0.5 s: %s' % (
        a.run, out['n_alarms'], out['n_false_alarms'], counted, ignored, len(gaps), ', '.join('%.1f-%.1f' % g for g in gaps) or 'none')]
    for d in out['alarms']:
        L.append('  alarm at %.1f: tracked err %s m -> %s alarm; outcome %s; gap %s s; err after %s m' % (
            d['t'], E.fmt(d['tracked_err'], '%.3f'), 'FALSE' if d['false_alarm'] else 'true', d['outcome'], E.fmt(d['gap']), E.fmt(d['err_after'], '%.3f')))
    print('\n'.join(L))
    if a.json:
        json.dump(out, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
