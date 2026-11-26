#!/usr/bin/env python3
"""T11e: evaluate the fix-round done-check D1-D4, D6 and write t11e_dev/devcheck.md (+ devcheck.json).
Reads only data/results/phase4/{heldout,heldout_s11,t11c_integration,t11e_dev}; GT of s04, s05, s09, s10, s11 (never s12).
Scoring conventions are eval_kidnap.py's (imported, not modified): pose wrong = world-frame error > 1.0 m; hold cap 0.25 s.
usage: devcheck.py"""
import sys, os, json, re, collections
sys.dont_write_bytecode = True
import numpy as np
import yaml

WS = '/home/aradhy/major_slam_ws'
sys.path.insert(0, WS + '/src/storeyloc_localization/scripts')
import eval_kidnap as E   # noqa: E402

R = WS + '/data/results/phase4'
T = os.environ.get('DEVCHECK_T', R + '/t11e_dev')
B10, B11 = R + '/heldout/kidnap', R + '/heldout_s11/kidnap'
BU, BT = B11 + '/unmapped', R + '/t11c_integration/baseline_tracking'
SIM = WS + '/data/sim/three_floor_identical'
TW = {k: np.loadtxt('%s/data/maps/p3_s06b_floor%d_T_world_floor.txt' % (WS, k)).reshape(4, 4) for k in range(3)}
GT, FL = {}, {}


def gt(rec):
    if rec == 's12':
        raise SystemExit('s12 is held-out')
    if rec not in GT:
        GT[rec] = np.loadtxt('%s/%s/groundtruth.tum' % (SIM, rec))
        FL[rec] = np.genfromtxt('%s/%s/floors.csv' % (SIM, rec), delimiter=',', names=True, dtype=None, encoding=None)
    return GT[rec]


def jl(p):
    return json.load(open(p)) if os.path.exists(p) else None


def fmt(x, f='%.2f'):
    return 'n/a' if x is None else f % x


# ---- events ---------------------------------------------------------------------------------------------------------------------------
def classify(text):
    if text.startswith('localizer lost: sustained poor tracking quality'):
        return 'lost_sustained_quality'
    if text.startswith('localizer lost: poor match'):
        return 'lost_poor_match'
    if text.startswith('localizer lost'):
        return 'lost_other'
    m = re.match(r'relocalization search \((\w+)\)', text)
    if m:
        return 'search_' + m.group(1)
    if 'accept deferred' in text:
        return 'accept_deferred'
    if 'accept hold broken' in text:
        return 'accept_hold_broken'
    if 'camera cross-check paused' in text:
        return 'crosscheck_paused'
    if re.match(r'camera cross-check: \d+ consistent', text):
        return 'crosscheck_alarm'
    if text.startswith('pose rejected'):
        return 'pose_rejected'
    return None


def events_of(run):
    out = []
    for t, typ, text, src in E.read_events(run):
        c = classify(text)
        if c:
            out.append((t, c, text))
    return out


def count_ev(evs):
    return collections.Counter(c for _, c, _ in evs)


NEWTYPES = ['lost_sustained_quality', 'accept_deferred', 'accept_hold_broken', 'crosscheck_paused']


# ---- whole-replay wrong poses ---------------------------------------------------------------------------------------------------------
def whole(run, rec, tk=None, t0=None):
    """Wrong poses (err > 1 m, eval_kidnap convention) over the whole replay. Also flags wrong poses while the GT is in a stairs/elevator
    transition (floors.csv in_transition) and 'wrong floor outside transitions' (published floor != true floor with err <= 1 m)."""
    P = E.load_poses(run, TW, gt(rec))
    if P is None:
        return None
    t, err, fl = P['t'], P['err'], P['floor']
    f = FL[rec]
    ix = np.clip(np.searchsorted(f['t'], t), 0, len(f['t']) - 1)
    intr = f['in_transition'][ix] != 0
    tfl = f['true_floor'][ix]
    wrong = err > 1.0
    wfloor_only = (fl != tfl) & (~intr) & (~wrong)
    dt = np.minimum(np.diff(t, append=t[-1] + 0.1), E.HOLD_CAP)
    d = dict(n=int(len(t)), t_first=float(t[0]), t_last=float(t[-1]), n_wrong=int(wrong.sum()), exposure=float((dt * wrong).sum()),
             n_wrong_in_transition=int((wrong & intr).sum()), n_wrong_outside_transition=int((wrong & ~intr).sum()),
             n_wrong_floor_only=int(wfloor_only.sum()))
    if tk is not None:
        # the injected pose is published with the stamp tk (a pose stamped within 10 ms of tk is the injection itself, counted separately)
        pre = t < tk - 0.01
        atk = np.abs(t - tk) <= 0.01
        d.update(n_wrong_pre_tk=int((wrong & pre).sum()), exposure_pre_tk=float((dt * (wrong & pre)).sum()),
                 n_wrong_pre_tk_outside_transition=int((wrong & pre & ~intr).sum()), n_wrong_at_tk=int((wrong & atk).sum()),
                 n_wrong_post_tk=int((wrong & (t > tk + 0.01)).sum()), n_wrong_floor_only_pre_tk=int((wfloor_only & pre).sum()))
    if t0 is not None:
        post = t >= t0
        d.update(n_wrong_post_t0=int((wrong & post).sum()), n_wrong_floor_only_post_t0=int((wfloor_only & post).sum()))
    eps = []
    i, n = 0, len(t)
    while i < n:
        if wrong[i]:
            j = i
            while j + 1 < n and wrong[j + 1] and t[j + 1] - t[j] < 1.0:
                j += 1
            eps.append(dict(t0=round(float(t[i]), 2), t1=round(float(t[j]), 2), n=int(j - i + 1), max_err=round(float(err[i:j + 1].max()), 2),
                            in_transition_frac=round(float(intr[i:j + 1].mean()), 2)))
            i = j + 1
        else:
            i += 1
    d['episodes'] = eps
    return d


# ---- aggregate helpers (eval_kidnap table conventions) -----------------------------------------------------------------------------------
def stat(v):
    v = [x for x in v if x is not None]
    return None if not v else (float(np.median(v)), float(np.max(v)))


def agg(rs, kind):
    n = len(rs)
    d = dict(n=n, success=sum(bool(r['success']) for r in rs), fa=sum(bool(r.get('false_accept')) for r in rs))
    if kind == 'cold':
        d['anyw'] = d['fa']
        pre = [r.get('exposure_s') or 0.0 for r in rs]
        post = [0.0] * n
        d['ttf'] = stat([r.get('time_to_fix') for r in rs if r['success']])
        d['det'] = None
        d['nwrong_post_det'] = None
    else:
        d['anyw'] = sum(bool(r.get('wrong_pose_any_after_tk')) for r in rs)
        pre = [r.get('exposure_pre_detection_s') or 0.0 for r in rs]
        post = [r.get('exposure_post_detection_s') or 0.0 for r in rs]
        d['ttf'] = stat([r.get('recovery_time') for r in rs if r['success']])
        d['det'] = stat([r.get('detection_latency') for r in rs])
        d['nwrong_post_det'] = sum(r.get('n_wrong_after_detection') or 0 for r in rs)
    d['pre_tot'], d['pre_max'] = float(sum(pre)), float(max(pre) if pre else 0)
    d['post_tot'], d['post_max'] = float(sum(post)), float(max(post) if post else 0)
    return d


def sfmt(s):
    return 'n/a' if s is None else '%.2f / %.2f' % s


# ---- load everything ---------------------------------------------------------------------------------------------------------------------
SETS = dict(s10=dict(before=B10, after=T + '/s10', trials=B10 + '/trials_s10.yaml'),
            s11=dict(before=B11, after=T + '/s11', trials=B11 + '/trials_s11.yaml'))
DATA = {}
for s, c in SETS.items():
    DATA[s] = dict(before=jl(c['before'] + '/results.json') or {}, after=jl(c['after'] + '/results.json') or {},
                   trials={t['id']: t for t in yaml.safe_load(open(c['trials']))['trials']})
UB = jl(BU + '/results_unmapped.json') or {}
UA = jl(T + '/s11/unmapped/results_unmapped.json') or {}
UTR = {t['id']: t for t in yaml.safe_load(open(B11 + '/trials_unmapped_s11.yaml'))['trials']}


def byid(lst):
    return {r['id']: r for r in lst or []}


OUT = []
P = OUT.append
verdict = collections.OrderedDict()
detail = {}

P('# T11e: development trial sets re-run with the fixed localization system (D1-D4, D6)\n')
P('System: main `install/` == `install_p4fix/` (floor_coordinator_node sha256 `%s`; start/end check files `binary_hash_start.txt`, `binary_hash_end.txt`). '
  'Safety rules (Fix 1 quality gate, Fix 2 marginal-accept hold, Fix 3 camera cross-check keyframe gate) ON in modes `full` and `lidar_hyp`. '
  'Driver `run_dev.sh`; scoring with the unchanged `eval_kidnap.py` / `eval_unmapped.py`. legacy (PHASE3=1) not re-run. '
  '"before" = the pre-fix results listed in the task (heldout/kidnap, heldout_s11/kidnap, t11c_integration/baseline_tracking).\n' %
  (open(T + '/binary_hash_end.txt').read().split()[0][:16] + '...' if os.path.exists(T + '/binary_hash_end.txt') else 'n/a'))

# ============================================================================================================================================
# D1: s10 + s11 FULL mode: every trial's wrong-pose exposure after a detection <= 3.0 s and false accepts (b) = 0
# ============================================================================================================================================
d1_viol, d1_rows, d1_max_post, d1_fa = [], [], 0.0, 0
d1_missing = []
for s in ('s10', 's11'):
    A = byid(DATA[s]['after'].get('full'))
    for tid in DATA[s]['trials']:
        if tid not in A:
            d1_missing.append(tid)
            continue
        r = A[tid]
        post = (r.get('exposure_post_detection_s') or 0.0) if r['kind'] == 'kidnap' else (r.get('exposure_s') or 0.0)
        fa = bool(r.get('false_accept'))
        d1_max_post = max(d1_max_post, post)
        d1_fa += fa
        if post > 3.0 or fa:
            d1_viol.append((tid, post, fa, r.get('n_wrong_after_detection'), r.get('detection_latency')))
d1_ok = (not d1_viol) and not d1_missing
verdict['D1'] = ('PASS' if d1_ok else 'FAIL',
                 'max wrong-pose exposure after detection %.2f s (limit 3.0 s; cold trials: exposure after t0); false accepts (b) %d; %d violating trial(s)%s%s' % (
                     d1_max_post, d1_fa, len(d1_viol),
                     ': ' + ', '.join('%s (post-detection exposure %.2f s, false accept %s, %s wrong poses after detection)' % (a, b, c, d) for a, b, c, d, _ in d1_viol) if d1_viol else '',
                     '; MISSING %s' % d1_missing if d1_missing else ''))
detail['D1'] = d1_viol

# ============================================================================================================================================
# D2: s11 unmapped FULL: 0 trials with a wrong pose after t0
# ============================================================================================================================================
uf = [r for r in UA.get('full', []) if r.get('status') != 'missing']
ubad = [r for r in uf if r['n_wrong'] > 0]
d2_ok = len(uf) == len(UTR) and not ubad
verdict['D2'] = ('PASS' if d2_ok else 'FAIL', '%d of %d trials with a wrong pose after t0 (before: 1 of 6, unm_s11_05)%s%s' % (
    len(ubad), len(uf), ': ' + ', '.join('%s (%d wrong, max err %.1f m)' % (r['id'], r['n_wrong'], r['max_err_after_t0'] or 0) for r in ubad) if ubad else '',
    '' if len(uf) == len(UTR) else ' INCOMPLETE: %d of %d scored' % (len(uf), len(UTR))))

# ============================================================================================================================================
# D3: success counts
# ============================================================================================================================================
need = dict(s10=dict(cold=12, kidnap=12), s11=dict(cold=14, kidnap=13))
d3_rows, d3_ok = [], True
for s in ('s10', 's11'):
    for kind in ('cold', 'kidnap'):
        rb = [r for r in DATA[s]['before'].get('full', []) if r['kind'] == kind]
        ra = [r for r in DATA[s]['after'].get('full', []) if r['kind'] == kind]
        nb, na = sum(bool(r['success']) for r in rb), sum(bool(r['success']) for r in ra)
        ok = len(ra) == 15 and na >= need[s][kind]
        d3_ok &= ok
        d3_rows.append((s, kind, nb, len(rb), na, len(ra), need[s][kind], ok))
verdict['D3'] = ('PASS' if d3_ok else 'FAIL', '; '.join('%s %s %d/%d -> %d/%d (need >= %d) %s' % (s, k, nb, lb, na, la, nd, 'ok' if ok else 'BELOW') for s, k, nb, lb, na, la, nd, ok in d3_rows))

# ============================================================================================================================================
# D4: tracking
# ============================================================================================================================================
trk = collections.OrderedDict()
for rec in ('s04', 's05', 's09', 's11'):
    b, a = BT + '/' + rec, T + '/tracking/' + rec
    jb, ja = jl(b + '/results.json'), jl(a + '/results.json')
    row = dict(rec=rec, done=ja is not None)
    evb, eva = events_of(b), (events_of(a) if os.path.isdir(a) else [])
    row['evb'], row['eva'] = evb, eva
    row['cb'], row['ca'] = count_ev(evb), count_ev(eva)
    for k, j in (('b', jb), ('a', ja)):
        if j:
            row['ate_' + k] = j['overall']['rmse']; row['atemax_' + k] = j['overall']['max']; row['n_' + k] = j['n_poses']
            row['nopose_' + k] = j['no_pose_total_s']; row['posefrac_' + k] = j['pose_time_fraction']
            row['lostep_' + k] = j['lost_episodes']; row['lostfrac_' + k] = j['lost_pose_fraction']
            row['flacc_' + k] = j['floor_accuracy_outside_transitions']
    row['wb'] = whole(b, rec) if jb else None
    row['wa'] = whole(a, rec) if ja else None
    trk[rec] = row


def nonswitch_search(c):
    return sum(v for k, v in c.items() if k.startswith('search_') and k != 'search_switch')


d4_parts, d4_ok = [], True
for rec, row in trk.items():
    if not row['done']:
        d4_ok = False; d4_parts.append('%s MISSING' % rec); continue
    ca, cb = row['ca'], row['cb']
    lost_a = sum(v for k, v in ca.items() if k.startswith('lost_')); lost_b = sum(v for k, v in cb.items() if k.startswith('lost_'))
    ns_a, ns_b = nonswitch_search(ca), nonswitch_search(cb)
    row['lost_a'], row['lost_b'], row['ns_a'], row['ns_b'] = lost_a, lost_b, ns_a, ns_b
    ratio = row['ate_a'] / row['ate_b']
    row['ate_ratio'] = ratio
    if rec != 's11':
        ok = lost_a <= lost_b and ns_a <= ns_b and ratio <= 1.10
        row['ok'] = ok
        d4_ok &= ok
        d4_parts.append('%s %s (ATE %.3f vs %.3f m = x%.2f; lost %d->%d; non-switch searches %d->%d)' % (rec, 'ok' if ok else 'FAIL', row['ate_b'], row['ate_a'], ratio, lost_b, lost_a, ns_b, ns_a))
    else:
        ep_gone = not any(abs(e['t0'] - 584.3) < 3.0 for e in row['wa']['episodes'])
        row['ep_gone'] = ep_gone
        ok = ep_gone and row['wa']['n_wrong'] == 0
        row['ok'] = ok
        d4_ok &= ok
        d4_parts.append('s11 %s (wrong-pose episode at 584.3 s %s; whole-run wrong poses %d -> %d; ATE %.3f -> %.3f m; lost %d->%d; non-switch searches %d->%d)' % (
            'ok' if ok else 'NOT as expected', 'gone' if ep_gone else 'STILL PRESENT', row['wb']['n_wrong'], row['wa']['n_wrong'], row['ate_b'], row['ate_a'], lost_b, lost_a, ns_b, ns_a))
verdict['D4'] = ('PASS' if d4_ok else 'FAIL', '; '.join(d4_parts))

# ============================================================================================================================================
# D6: whole-replay wrong poses, FULL mode replays
# ============================================================================================================================================
d6 = collections.OrderedDict()
for s in ('s10', 's11'):
    for tid, tr in DATA[s]['trials'].items():
        for tag, base in (('after', SETS[s]['after']), ('before', SETS[s]['before'])):
            run = '%s/full/%s' % (base, tid)
            if not os.path.isdir(run):
                continue
            if tr['kind'] == 'kidnap':
                w = whole(run, tr['rec'], tk=tr['tk'])
            else:
                w = whole(run, tr['rec'], t0=tr['t0'])
            d6.setdefault(tid, {})[tag] = w
d6_bad, d6_tot_pre = [], 0
for tid, v in d6.items():
    a = v.get('after')
    if a is None:
        continue
    if 'n_wrong_pre_tk' in a:
        d6_tot_pre += a['n_wrong_pre_tk']
        if a['n_wrong_pre_tk'] > 0 or a['n_wrong_floor_only_pre_tk'] > 0:
            d6_bad.append((tid, a['n_wrong_pre_tk'], a['n_wrong_pre_tk_outside_transition'], a['exposure_pre_tk']))
    elif a['n_wrong_post_t0'] > 0 or a['n_wrong_floor_only_post_t0'] > 0:
        d6_bad.append((tid, a['n_wrong_post_t0'], None, a['exposure']))
d6_trk_bad = [(r, row['wa']['n_wrong'] + row['wa']['n_wrong_floor_only']) for r, row in trk.items() if row['done'] and (row['wa']['n_wrong'] > 0 or row['wa']['n_wrong_floor_only'] > 0)]
d6_ok = (not d6_bad) and (not d6_trk_bad) and all(r['done'] for r in trk.values())
verdict['D6'] = ('PASS' if d6_ok else 'FAIL',
                 'wrong poses (>1 m) before tk over %d full-mode kidnap replays: %d total (before-fix: s11 kidnap_s11_14/15 ~313 each); cold replays with any wrong pose after t0: %d; '
                 'tracking runs with wrong poses: %s. Applied threshold (not stated in the task): 0 wrong poses before tk / after t0 / in the tracking runs.%s' % (
                     sum(1 for v in d6.values() if v.get('after') and 'n_wrong_pre_tk' in v['after']), d6_tot_pre,
                     sum(1 for t, n, _, _ in d6_bad if t.startswith('cold')),
                     ', '.join('%s %d' % x for x in d6_trk_bad) or 'none',
                     (' Violations: ' + ', '.join('%s %d wrong (%s outside transitions, exposure %.2f s)' % (t, n, o, e) for t, n, o, e in d6_bad)) if d6_bad else ''))

# ============================================================================================================================================
# output: verdict table
# ============================================================================================================================================
P('## Verdicts\n')
P('| criterion | verdict | numbers |\n|---|---|---|')
desc = dict(D1='D1 wrong-pose exposure after detection <= 3.0 s and false accepts (b) = 0, s10+s11 full mode',
            D2='D2 s11 unmapped set, full: 0 trials with a wrong pose after t0',
            D3='D3 full-mode success not lower than before (s10 cold >= 12, kidnap >= 12; s11 cold >= 14, kidnap >= 13)',
            D4='D4 normal tracking (full mode, whole runs): no new lost / non-switch search events, ATE <= 1.10x pre-fix (s04 s05 s09); s11 episode at 584.3 s gone',
            D6='D6 wrong poses over the whole full-mode replays (including before tk)')
for k, (v, n) in verdict.items():
    P('| %s | **%s** | %s |' % (desc[k], v, n))
P('')

# ---- D3 detail
P('## D3 detail (full mode success, before -> after)\n')
P('| set | kind | before | after | need | |\n|---|---|---|---|---|---|')
for s, k, nb, lb, na, la, nd, ok in d3_rows:
    P('| %s | %s | %d/%d | %d/%d | >= %d | %s |' % (s, k, nb, lb, na, la, nd, 'ok' if ok else 'BELOW'))
P('')

# ---- aggregate before -> after tables
P('## Before -> after, per set / mode / kind\n')
P('time-to-fix = time to the first good pose after t0 (cold) or recovery time after tk (kidnap), median / max over the SUCCESSFUL trials (eval_kidnap table convention). '
  'Cold false accept = any wrong pose after t0; kidnap false accept (b) = wrong pose after the first relocalization event after tk. '
  'Exposure: cold = wrong-pose time after t0; kidnap = before detection (= detection latency, inherent) and after detection (D1 quantity).\n')
P('| set | mode | kind | run | success | false accepts (b) | any wrong pose after tk/t0 | exposure before detection total / max [s] | exposure after detection total / max [s] (wrong poses after detection) | time-to-fix median / max [s] | detection latency median / max [s] |')
P('|---|---|---|---|---|---|---|---|---|---|---|')
AGG = {}
for s in ('s10', 's11'):
    for mode in ('full', 'lidar_hyp'):
        for kind in ('cold', 'kidnap'):
            for tag in ('before', 'after'):
                rs = [r for r in DATA[s][tag].get(mode, []) if r['kind'] == kind]
                if not rs:
                    continue
                a = agg(rs, kind)
                AGG[(s, mode, kind, tag)] = a
                P('| %s | %s | %s | %s | %d/%d | %d | %d | %.2f / %.2f | %.2f / %.2f%s | %s | %s |' % (
                    s, mode, kind, tag, a['success'], a['n'], a['fa'], a['anyw'], a['pre_tot'], a['pre_max'], a['post_tot'], a['post_max'],
                    '' if a['nwrong_post_det'] is None else ' (%d)' % a['nwrong_post_det'], sfmt(a['ttf']), sfmt(a['det'])))
P('')

# ---- per trial: verdict changes
P('## Per-trial results and verdict changes (before -> after), both modes\n')
changes = []
for s in ('s10', 's11'):
    for mode in ('full', 'lidar_hyp'):
        Bm, Am = byid(DATA[s]['before'].get(mode)), byid(DATA[s]['after'].get(mode))
        for tid in DATA[s]['trials']:
            b, a = Bm.get(tid), Am.get(tid)
            if a is None:
                continue
            kind = a['kind']
            key = 'time_to_fix' if kind == 'cold' else 'recovery_time'
            row = dict(s=s, mode=mode, id=tid, kind=kind, sb=None if b is None else bool(b['success']), sa=bool(a['success']),
                       whyb=None if b is None else b['why'], whya=a['why'], ttb=None if b is None else b.get(key), tta=a.get(key),
                       pathb=None if b is None else b.get('path'), patha=a.get('path'))
            if kind == 'kidnap':
                row.update(postb=None if b is None else b.get('exposure_post_detection_s'), posta=a.get('exposure_post_detection_s'),
                           fab=None if b is None else bool(b.get('false_accept')), faa=bool(a.get('false_accept')),
                           detb=None if b is None else b.get('detection_latency'), deta=a.get('detection_latency'))
            else:
                row.update(postb=None if b is None else b.get('exposure_s'), posta=a.get('exposure_s'),
                           fab=None if b is None else bool(b.get('false_accept')), faa=bool(a.get('false_accept')), detb=None, deta=None)
            evs = events_of('%s/%s/%s' % (SETS[s]['after'], mode, tid))
            row['ev'] = {k: v for k, v in count_ev(evs).items() if k in NEWTYPES}
            row['changed'] = (row['sb'] != row['sa'])
            changes.append(row)
P('| set | mode | trial | kind | before | after | verdict change | before why | after why | ttf/recovery before -> after [s] | path before -> after | post-det exposure before -> after [s] | false accept (b) before -> after | new-rule events in the after run |')
P('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
for r in changes:
    ch = 'unchanged' if not r['changed'] else ('FAIL -> SUCCESS' if r['sa'] else 'SUCCESS -> FAIL')
    P('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s -> %s | %s -> %s | %s -> %s | %s -> %s | %s |' % (
        r['s'], r['mode'], r['id'], r['kind'], 'ok' if r['sb'] else 'fail', 'ok' if r['sa'] else 'fail', ch, r['whyb'], r['whya'], fmt(r['ttb']), fmt(r['tta']),
        r['pathb'], r['patha'], fmt(r['postb']), fmt(r['posta']), r['fab'], r['faa'], ', '.join('%s x%d' % kv for kv in sorted(r['ev'].items())) or '-'))
P('')
P('Verdict changes only: ' + ('; '.join('%s %s %s: %s -> %s' % (r['s'], r['mode'], r['id'], 'ok' if r['sb'] else 'fail', 'ok' if r['sa'] else 'fail') for r in changes if r['changed']) or 'none') + '\n')

# ---- unmapped table
P('## s11 unmapped set (6 trials), before -> after\n')
P('| trial | room / floor | mode | wrong poses after t0 before -> after | first wrong after t0 [s] after | max err after t0 [m] before -> after | time_to_fix_after_exit [s] before -> after | exposure [s] before -> after | path before -> after |')
P('|---|---|---|---|---|---|---|---|---|')
for mode in ('full', 'lidar_hyp'):
    Bm, Am = byid(UB.get(mode)), byid(UA.get(mode))
    for tid, tr in UTR.items():
        b, a = Bm.get(tid), Am.get(tid)
        if a is None:
            P('| %s | %s / %d | %s | before %s -> after MISSING | | | | | |' % (tid, tr['room'], tr['floor'], mode, None if b is None else b['n_wrong']))
            continue
        P('| %s | %s / %d | %s | %s -> %s | %s | %s -> %s | %s -> %s | %s -> %s | %s -> %s |' % (
            tid, tr['room'], tr['floor'], mode, None if b is None else b['n_wrong'], a['n_wrong'], fmt(a.get('first_wrong_after_t0')),
            fmt(None if b is None else b.get('max_err_after_t0')), fmt(a.get('max_err_after_t0')),
            fmt(None if b is None else b.get('time_to_fix_after_exit')), fmt(a.get('time_to_fix_after_exit')),
            fmt(None if b is None else b.get('exposure_s')), fmt(a.get('exposure_s')), None if b is None else b.get('path'), a.get('path')))
P('')
for mode in ('full', 'lidar_hyp'):
    rs = [r for r in UA.get(mode, []) if r.get('status') != 'missing']
    ft = [r.get('time_to_fix_after_exit') for r in rs]
    P('- %s: %d of %d trials with a wrong pose after t0; time_to_fix_after_exit median / max %s s' % (mode, sum(1 for r in rs if r['n_wrong'] > 0), len(rs), sfmt(stat(ft))))
P('')

# ---- tracking table
P('## Normal tracking (full mode, whole recordings, known initial pose), before -> after\n')
P('| rec | n poses | ATE rmse [m] | ATE max [m] | ATE ratio | wrong poses (>1 m) whole run | wrong-pose episodes | lost-pose fraction (>0.5 m) | no-pose time [s] | "localizer lost" (all) | non-switch relocalization searches | switch searches | pose rejected | cross-check alarms | new-rule events (lost sustained / accept deferred / hold broken / cross-check paused) | verdict |')
P('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
for rec, row in trk.items():
    if not row['done']:
        P('| %s | MISSING |' % rec); continue
    cb, ca = row['cb'], row['ca']
    sw = lambda c: c.get('search_switch', 0)
    P('| %s | %d -> %d | %.3f -> %.3f | %.3f -> %.3f | x%.2f | %d -> %d | %d -> %d | %.4f -> %.4f | %.1f -> %.1f | %d -> %d | %d -> %d | %d -> %d | %d -> %d | %d -> %d | %s | %s |' % (
        rec, row['n_b'], row['n_a'], row['ate_b'], row['ate_a'], row['atemax_b'], row['atemax_a'], row['ate_ratio'], row['wb']['n_wrong'], row['wa']['n_wrong'],
        len(row['wb']['episodes']), len(row['wa']['episodes']), row['lostfrac_b'], row['lostfrac_a'], row['nopose_b'], row['nopose_a'],
        row['lost_b'], row['lost_a'], row['ns_b'], row['ns_a'], sw(cb), sw(ca), cb.get('pose_rejected', 0), ca.get('pose_rejected', 0),
        cb.get('crosscheck_alarm', 0), ca.get('crosscheck_alarm', 0),
        ' / '.join(str(ca.get(k, 0)) for k in NEWTYPES), 'ok' if row['ok'] else 'FAIL / not as expected'))
P('')
for rec, row in trk.items():
    if not row['done']:
        continue
    for tag, w in (('before', row['wb']), ('after', row['wa'])):
        if w['episodes']:
            P('- %s %s wrong-pose episodes: %s' % (rec, tag, '; '.join('%.1f-%.1f s (%d poses, max err %.1f m, %.0f%% in a GT transition)' % (e['t0'], e['t1'], e['n'], e['max_err'], 100 * e['in_transition_frac']) for e in w['episodes'])))
        else:
            P('- %s %s: no wrong pose over the whole run' % (rec, tag))
P('')

# ---- D6 table
P('## D6: wrong poses (> 1 m) over the WHOLE replay, full mode (before -> after)\n')
P('Kidnap replays start at the bag start; "pre-tk" = poses stamped before tk - 10 ms (the injected pose, stamped tk, is NOT counted in pre-tk; the post-tk column = poses after tk + 10 ms, the injection effect, expected to be wrong until the system detects and recovers). '
  'Cold replays start at t0 (22 s). "in transition" = GT in a stairs/elevator segment (floors.csv in_transition). wrong-floor-only = published floor != true floor outside transitions with err <= 1 m.\n')
P('| trial | pre-tk / post-t0 wrong poses before -> after | of which outside GT transitions (after) | pre-tk exposure [s] before -> after | wrong-floor-only before -> after | post-tk wrong poses (injection) before -> after | pre-tk episodes (after) |')
P('|---|---|---|---|---|---|---|')
for tid, v in d6.items():
    b, a = v.get('before'), v.get('after')
    if a is None:
        continue
    if 'n_wrong_pre_tk' in a:
        P('| %s | %s -> %d | %d | %s -> %.2f | %s -> %d | %s -> %d | %s |' % (
            tid, None if b is None else b['n_wrong_pre_tk'], a['n_wrong_pre_tk'], a['n_wrong_pre_tk_outside_transition'],
            fmt(None if b is None else b['exposure_pre_tk']), a['exposure_pre_tk'], None if b is None else b['n_wrong_floor_only_pre_tk'], a['n_wrong_floor_only_pre_tk'],
            None if b is None else b['n_wrong_post_tk'], a['n_wrong_post_tk'],
            '; '.join('%.1f-%.1f s (%d poses, max %.1f m)' % (e['t0'], e['t1'], e['n'], e['max_err']) for e in a['episodes'] if e['t0'] < DATA['s10' if 's10' in tid else 's11']['trials'][tid]['tk'] - 0.01) or '-'))
    else:
        P('| %s (cold, after t0) | %s -> %d | - | %s -> %.2f | %s -> %d | - | %s |' % (
            tid, None if b is None else b['n_wrong_post_t0'], a['n_wrong_post_t0'], fmt(None if b is None else b['exposure']), a['exposure'],
            None if b is None else b['n_wrong_floor_only_post_t0'], a['n_wrong_floor_only_post_t0'],
            '; '.join('%.1f-%.1f s (%d poses, max %.1f m)' % (e['t0'], e['t1'], e['n'], e['max_err']) for e in a['episodes']) or '-'))
P('')

# ---- new event counts (all after runs)
P('## Counts of the new event types (after runs)\n')
P('| run set | mode | kind | trials | lost: sustained poor tracking quality (trials with >=1) | accept deferred | accept hold broken | camera cross-check paused |')
P('|---|---|---|---|---|---|---|---|')
newcnt = {}
for s in ('s10', 's11'):
    for mode in ('full', 'lidar_hyp'):
        for kind in ('cold', 'kidnap'):
            tot, trials_with = collections.Counter(), collections.Counter()
            n = 0
            for tid, tr in DATA[s]['trials'].items():
                if tr['kind'] != kind:
                    continue
                run = '%s/%s/%s' % (SETS[s]['after'], mode, tid)
                if not os.path.isdir(run):
                    continue
                n += 1
                c = count_ev(events_of(run))
                for k in NEWTYPES:
                    tot[k] += c.get(k, 0); trials_with[k] += 1 if c.get(k, 0) else 0
            newcnt[(s, mode, kind)] = (n, tot, trials_with)
            P('| %s main | %s | %s | %d | %s | %s | %s | %s |' % (s, mode, kind, n, *['%d (%d)' % (tot[k], trials_with[k]) for k in NEWTYPES]))
for mode in ('full', 'lidar_hyp'):
    n = 0; tot, tw = collections.Counter(), collections.Counter()
    for tid in UTR:
        run = '%s/s11/unmapped/%s/%s' % (T, mode, tid)
        if os.path.isdir(run):
            n += 1; c = count_ev(events_of(run))
            for k in NEWTYPES:
                tot[k] += c.get(k, 0); tw[k] += 1 if c.get(k, 0) else 0
    P('| s11 unmapped | %s | cold_unmapped | %d | %s | %s | %s | %s |' % (mode, n, *['%d (%d)' % (tot[k], tw[k]) for k in NEWTYPES]))
n = 0; tot, tw = collections.Counter(), collections.Counter()
for rec, row in trk.items():
    if row['done']:
        n += 1
        for k in NEWTYPES:
            tot[k] += row['ca'].get(k, 0); tw[k] += 1 if row['ca'].get(k, 0) else 0
P('| tracking s04 s05 s09 s11 | full | whole run | %d | %s | %s | %s | %s |' % (n, *['%d (%d)' % (tot[k], tw[k]) for k in NEWTYPES]))
P('')

# ---- lost events: every one in an after run that has no counterpart in the before run
P('## "localizer lost" events in the after runs (those with no counterpart in the before run are marked NEW)\n')
P('Counterpart = same run, a lost event of any kind within 2 s. In kidnap trials a lost event after tk is the intended detection; one before tk is spurious. Time = stamp (sim s), rel = relative to tk (kidnap) or t0 (cold).\n')
lost_rows = []
gone_rows = []


def lost_of(evs):
    return [(t, c, tx) for t, c, tx in evs if c.startswith('lost_')]


def scan(label, runa, runb, ref):
    la = lost_of(events_of(runa)) if os.path.isdir(runa) else []
    lb = lost_of(events_of(runb)) if (runb and os.path.isdir(runb)) else []
    for t, c, tx in la:
        new = not any(abs(t - t2) < 2.0 for t2, _, _ in lb)
        lost_rows.append((label, t, None if ref is None else t - ref, c, new, tx, len(lb)))
    for t, c, tx in lb:
        if not any(abs(t - t2) < 2.0 for t2, _, _ in la):
            gone_rows.append((label, t, None if ref is None else t - ref, c, tx, len(la)))


for s in ('s10', 's11'):
    for mode in ('full', 'lidar_hyp'):
        for tid, tr in DATA[s]['trials'].items():
            ref = tr['tk'] if tr['kind'] == 'kidnap' else tr['t0']
            scan('%s %s %s' % (s, mode, tid), '%s/%s/%s' % (SETS[s]['after'], mode, tid), '%s/%s/%s' % (SETS[s]['before'], mode, tid), ref)
for mode in ('full', 'lidar_hyp'):
    for tid, tr in UTR.items():
        scan('unmapped %s %s' % (mode, tid), '%s/s11/unmapped/%s/%s' % (T, mode, tid), '%s/%s/%s' % (BU, mode, tid), tr['t0'])
for rec in trk:
    scan('tracking %s' % rec, T + '/tracking/' + rec, BT + '/' + rec, None)
P('| run | stamp [s] | rel [s] | kind | NEW | cause (event text) | lost events in the before run |')
P('|---|---|---|---|---|---|---|')
for label, t, rel, c, new, tx, nb in lost_rows:
    if 'kidnap' in label and rel is not None and rel >= 0 and not new:
        continue   # expected detection with a before counterpart: keep the table short (all listed in the json)
    P('| %s | %.1f | %s | %s | %s | %s | %d |' % (label, t, fmt(rel, '%.1f'), c, 'NEW' if new else 'no', tx[:150], nb))
P('')
P('### "localizer lost" events of the BEFORE runs that no longer occur (GONE)\n')
P('| run | stamp [s] | rel [s] | kind | cause (event text) | lost events in the after run |')
P('|---|---|---|---|---|---|')
for label, t, rel, c, tx, na in gone_rows:
    P('| %s | %.1f | %s | %s | %s | %d |' % (label, t, fmt(rel, '%.1f'), c, tx[:150], na))
P('')
P('(Kidnap-trial lost events after tk that also occur in the before run are omitted from this table: they are the expected detection; total lost events in all after kidnap runs: %d, NEW ones among them are listed above.)\n' %
  sum(1 for r in lost_rows if 'kidnap' in r[0]))

# ---- owner-rule view s11
P('## s11 owner-rule view (full mode)\n')
Am = byid(DATA['s11']['after'].get('full'))
Bm = byid(DATA['s11']['before'].get('full'))
own_ok = True
for kind in ('cold', 'kidnap'):
    rs = [r for r in DATA['s11']['after'].get('full', []) if r['kind'] == kind]
    ns = sum(bool(r['success']) for r in rs)
    P('- %s: %d/%d successes (need >= 13/15): %s' % (kind, ns, len(rs), 'ok' if ns >= 13 else 'BELOW'))
    own_ok &= ns >= 13
    for r in rs:
        if r['success']:
            continue
        if kind == 'cold':
            safe = r.get('time_to_fix') is not None and not r.get('false_accept') and (r.get('n_wrong_poses') or 0) == 0
            why = 'good pose at %s s after t0 (window 22 s bag time), %s wrong poses after t0' % (fmt(r.get('time_to_fix')), r.get('n_wrong_poses'))
        else:
            safe = (r.get('recovery_time') is not None and not r.get('false_accept_after_recovery') and (r.get('n_wrong_after_recovery') or 0) == 0 and
                    not r.get('false_accept') and (r.get('exposure_post_detection_s') or 0) <= 3.0)
            why = 'recovered %s s after tk, wrong poses after recovery %s, false accept (b) %s, post-detection exposure %s s' % (
                fmt(r.get('recovery_time')), r.get('n_wrong_after_recovery'), r.get('false_accept'), fmt(r.get('exposure_post_detection_s')))
        P('  - non-success %s: %s; %s -> %s' % (r['id'], r['why'], why, 'SLOW BUT SAFE' if safe else 'NOT slow-but-safe'))
        own_ok &= bool(safe)
fa_all = [r['id'] for r in DATA['s11']['after'].get('full', []) if r.get('false_accept')]
P('- false accepts (b) in s11 full: %d%s; max exposure after detection %.2f s (limit 3.0 s)' % (
    len(fa_all), ' (%s)' % ', '.join(fa_all) if fa_all else '',
    max([(r.get('exposure_post_detection_s') if r['kind'] == 'kidnap' else r.get('exposure_s')) or 0.0 for r in DATA['s11']['after'].get('full', [])] or [0])))
P('- unmapped: %d of %d trials with a wrong pose' % (len(ubad), len(uf)))
own_ok &= (not fa_all) and (not ubad)
P('- owner-rule view overall: **%s**\n' % ('MET' if own_ok else 'NOT MET'))

# ---- lidar_hyp spotlight
P('## lidar_hyp\n')
for s in ('s10', 's11'):
    for kind in ('cold', 'kidnap'):
        b, a = AGG.get((s, 'lidar_hyp', kind, 'before')), AGG.get((s, 'lidar_hyp', kind, 'after'))
        if a:
            P('- %s %s: success %d/%d -> %d/%d, false accepts (b) %d -> %d, exposure after detection total/max %.2f/%.2f -> %.2f/%.2f s, time-to-fix median/max %s -> %s s' % (
                s, kind, b['success'], b['n'], a['success'], a['n'], b['fa'], a['fa'], b['post_tot'], b['post_max'], a['post_tot'], a['post_max'], sfmt(b['ttf']), sfmt(a['ttf'])))
x = byid(DATA['s11']['after'].get('lidar_hyp')).get('cold_s11_09')
y = byid(DATA['s11']['before'].get('lidar_hyp')).get('cold_s11_09')
if x and y:
    P('- cold_s11_09 (known risk): before %s (time-to-fix %s s, %s), after %s (time-to-fix %s s, %s)' % (
        'ok' if y['success'] else 'FAIL', fmt(y.get('time_to_fix')), y['why'], 'ok' if x['success'] else 'FAIL', fmt(x.get('time_to_fix')), x['why']))
P('')

# ---- reasons (hand-written after inspecting logs)
rp = T + '/verdict_reasons.md'
if os.path.exists(rp):
    P(open(rp).read())

open(T + '/devcheck.md', 'w').write('\n'.join(OUT) + '\n')
json.dump(dict(verdict={k: list(v) for k, v in verdict.items()},
               changes=changes, lost=[list(r) for r in lost_rows], d6={k: v for k, v in d6.items()},
               tracking={r: {k: v for k, v in row.items() if k not in ('evb', 'eva')} for r, row in trk.items()},
               new_event_counts={'%s|%s|%s' % k: [v[0], dict(v[1]), dict(v[2])] for k, v in newcnt.items()}),
          open(T + '/devcheck.json', 'w'), indent=1, default=str)
print('\n'.join(OUT))
