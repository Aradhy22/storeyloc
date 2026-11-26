#!/usr/bin/env bash
# FROZEN HELD-OUT EVALUATION, cold start + kidnap + unmapped start on s12 (Phase 4, T11f). One-shot: do not run before the freeze is signed off, and do not
# edit anything listed in freeze/manifest_s12.sha256 afterwards. Adapted from data/results/phase4/heldout_s11/run_kidnap_heldout_s11.sh (the s11 driver, itself
# adapted from data/results/phase4/heldout/run_kidnap_heldout.sh, the s10 driver). Changed w.r.t. the s11 driver: paths / names / recording (s11 -> s12),
# the system guard (freeze/compare_system_s12.sh: the installed build must be byte-identical to the frozen fixed build install_p4fix/), and the done-check
# block at the end (extended: the first-planned rule of s11 unchanged, the owner's acceptance rule, and the whole-run wrong-pose count). The runs, the
# modes, the domains, the clean-environment wrapper, the guards and the scoring commands are the s11 ones.
#
# Refuses to run unless HELDOUT_RUN=1 and FREEZE_MANIFEST=data/results/phase4/heldout_s12/freeze/manifest_s12.sha256 (the canonical manifest) are
# given AND the manifest verifies (sha256sum -c: s12 inputs, map, visual DB, binaries, launch files, params, scripts, trials, this driver) AND
# freeze/compare_system_s12.sh passes (every file under install/, symlinks resolved, is byte-identical to the frozen fixed build install_p4fix/)
# AND no other process uses ROS_DOMAIN_ID 91 or 92 (checked before each of the two runs).
# Runs, at most two replays at a time on ROS_DOMAIN_ID 91 and 92 (other domains belong to other runs):
#   (i)  the MAIN set kidnap/trials_s12.yaml with the UNCHANGED src/storeyloc_localization/scripts/run_kidnap_trials.py, modes full,lidar_hyp,legacy,
#        results in kidnap/{full,lidar_hyp,legacy}/<trial id>/;
#   (ii) the SECONDARY unmapped-start set kidnap/trials_unmapped_s12.yaml with kidnap/run_unmapped_trials.py, modes full,lidar_hyp,
#        results in kidnap/unmapped/{full,lidar_hyp}/<trial id>/;
# then scores with eval_kidnap.py (main set, unchanged) and kidnap/eval_unmapped.py, and writes kidnap/done_check.txt, in three parts:
#   (a) FIRST-PLANNED RULE (as s11): PRIMARY (full mode, same definitions as s10/s11): cold start success >= 14/15 AND kidnap success >= 14/15;
#       SECONDARY (unmapped set, full mode): 0 trials with a wrong pose after t0 (> 1 m or wrong floor); time_to_fix_after_exit reported, no threshold.
#   (b) OWNER'S ACCEPTANCE RULE (decided 2026-11-26 before the freeze): in full mode, for cold starts and kidnaps each: >= 13/15 successes; every non-success
#       is "slow but safe" (a correct pose, eval's good-pose definition, before the scored window ends, and 0 wrong poses after that recovery); for ALL
#       trials false accepts (b) = 0 and wrong-pose exposure after a detection <= 3.0 s; SECONDARY unchanged (0 wrong poses after t0, unmapped set, full).
#   (c) WHOLE-RUN WRONG POSES (reported, no criterion): per full-mode run, wrong poses over the whole replay including before tk, the injected pose
#       counted separately (kidnap/count_wrong_whole.py).
# Resume: a (mode, trial) that already has a DONE marker is skipped; a half-finished directory (no DONE) is MOVED aside to <dir>.partial.<time>,
# never overwritten or deleted.
# Output: kidnap/{full,lidar_hyp,legacy}/, kidnap/results.json, kidnap/summary.md, kidnap/eval.out, kidnap/unmapped/{full,lidar_hyp}/,
#         kidnap/unmapped/results_unmapped.json, kidnap/unmapped/summary_unmapped.md, kidnap/unmapped/eval.out, kidnap/done_check.txt, kidnap/driver.log.
#
# usage (workspace root or anywhere):
#   HELDOUT_RUN=1 FREEZE_MANIFEST=data/results/phase4/heldout_s12/freeze/manifest_s12.sha256 bash data/results/phase4/heldout_s12/run_kidnap_heldout_s12.sh
# NOTE: run_kidnap_trials.py / run_multifloor.sh themselves carry no held-out guard (src/ is frozen): never call them directly on trials_s12.yaml.
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$WS"
H=data/results/phase4/heldout_s12
MAN=$H/freeze/manifest_s12.sha256
REC=data/sim/three_floor_identical/s12
TRIALS=$H/kidnap/trials_s12.yaml
UTRIALS=$H/kidnap/trials_unmapped_s12.yaml
OUT=$H/kidnap
UOUT=$H/kidnap/unmapped
MODES=full,lidar_hyp,legacy
UMODES=full,lidar_hyp
DOMAINS=91,92

# ---- held-out guard (same style as run_kidnap_heldout.sh) -----------------------------------------------------------------------
if [ "${HELDOUT_RUN:-}" != 1 ] || [ -z "${FREEZE_MANIFEST:-}" ] || [ ! -f "$FREEZE_MANIFEST" ]; then
  echo "REFUSED: s12 is a held-out recording. Needs HELDOUT_RUN=1 and FREEZE_MANIFEST=$MAN (an existing file)." >&2; exit 4
fi
if [ "$(realpath "$FREEZE_MANIFEST")" != "$(realpath -m "$MAN")" ]; then
  echo "REFUSED: FREEZE_MANIFEST must be the canonical manifest $MAN (got $FREEZE_MANIFEST)." >&2; exit 4
fi
if ! sha256sum --quiet -c "$MAN"; then
  echo "REFUSED: freeze manifest $MAN does not verify (sha256sum -c failed): something frozen changed." >&2; exit 4
fi
(cd "$REC" && sha256sum --quiet -c SHA256SUMS) || { echo "REFUSED: $REC/SHA256SUMS does not verify." >&2; exit 4; }     # the recorder's own sums for s12
if ! bash "$H/freeze/compare_system_s12.sh" --quiet; then
  echo "REFUSED: the installed system differs from the frozen fixed build install_p4fix (freeze/compare_system_s12.sh failed)." >&2; exit 4
fi
echo "held-out run: freeze manifest verified: $(wc -l < "$MAN") entries, manifest sha256 $(sha256sum "$MAN" | cut -d' ' -f1); system identical to install_p4fix"

# ---- the replay domains must be free (a second replay on the same domain contaminates both) -------------------------------------
check_domains() {
  local -A ANC=(); local p=$$ d pid
  while [ "$p" -gt 1 ]; do ANC[$p]=1; p=$(awk '{print $4}' "/proc/$p/stat" 2>/dev/null || echo 0); done
  for d in /proc/[0-9]*; do
    pid=${d#/proc/}
    [ -n "${ANC[$pid]:-}" ] && continue
    if [ -r "$d/environ" ] && tr '\0' '\n' < "$d/environ" 2>/dev/null | grep -qx -e 'ROS_DOMAIN_ID=91' -e 'ROS_DOMAIN_ID=92'; then
      echo "REFUSED: process $pid ($(tr '\0' ' ' < "$d/cmdline" | cut -c1-100)) is using ROS_DOMAIN_ID 91 or 92." >&2; exit 5
    fi
  done
}
check_domains

mkdir -p "$OUT" "$UOUT"
# ---- resume: move half-finished (mode, trial) directories aside, never overwrite -----------------------------------------------------
move_aside() {   # trials.yaml results_dir modes
python3 - "$1" "$2" "$3" <<'PY'
import os, sys, time, yaml
trials = yaml.safe_load(open(sys.argv[1]))['trials']; out = sys.argv[2]; stamp = time.strftime('%Y%m%d%H%M%S')
for mode in sys.argv[3].split(','):
    for tr in trials:
        d = os.path.join(out, mode, tr['id'])
        if os.path.isdir(d) and not os.path.exists(os.path.join(d, 'DONE')):
            os.rename(d, '%s.partial.%s' % (d, stamp)); print('moved aside half-finished', d)
PY
}
move_aside "$TRIALS" "$OUT" "$MODES"
move_aside "$UTRIALS" "$UOUT" "$UMODES"

# ---- run: clean ROS environment (main install only: it contains storeyloc_vio / vo / reloc and the patched localizer; never another worker's overlay) ---------------------------
CLEAN=(env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID -u VIO_PREFIX -u VIO -u PHASE3)
echo "=== main set: runner $(date +%T): modes $MODES, domains $DOMAINS" | tee -a "$OUT/driver.log"
"${CLEAN[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 src/storeyloc_localization/scripts/run_kidnap_trials.py "$0" "$1" --modes "$2" --domains "$3"' \
  "$TRIALS" "$OUT" "$MODES" "$DOMAINS" 2>&1 | tee -a "$OUT/driver.log" || echo "main runner exited non-zero (rerun this driver to resume)" | tee -a "$OUT/driver.log"

check_domains
echo "=== unmapped set: runner $(date +%T): modes $UMODES, domains $DOMAINS" | tee -a "$OUT/driver.log"
"${CLEAN[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 '"$H"'/kidnap/run_unmapped_trials.py "$0" "$1" --modes "$2" --domains "$3"' \
  "$UTRIALS" "$UOUT" "$UMODES" "$DOMAINS" 2>&1 | tee -a "$OUT/driver.log" || echo "unmapped runner exited non-zero (rerun this driver to resume)" | tee -a "$OUT/driver.log"

# ---- scoring (eval_kidnap.py as frozen for the main set, eval_unmapped.py for the unmapped set) + the done-check fixed in advance ------------------
python3 src/storeyloc_localization/scripts/eval_kidnap.py "$TRIALS" "$OUT" --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor > "$OUT/eval.out" 2>&1 || true
python3 "$H/kidnap/eval_unmapped.py" "$UTRIALS" "$UOUT" --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor > "$UOUT/eval.out" 2>&1 || true
# done-check block, three parts: (a) the first-planned rule (code and output of the s11 block unchanged), (b) the owner's acceptance rule, (c) the whole-run wrong poses.
# (a)+(b)+(c) all go to kidnap/done_check.txt. Arguments: results dir, unmapped results dir, unmapped trials, main trials, the kidnap/ dir (for count_wrong_whole.py).
python3 - "$OUT" "$UOUT" "$UTRIALS" "$TRIALS" "$H/kidnap" <<'PY' | tee "$OUT/done_check.txt"
import json, os, sys, yaml
out, uout, utr, trials_yaml, kdir = sys.argv[1:6]
def load(p):
    return json.load(open(p)) if os.path.exists(p) else None
# ======================================================================================================================================================
# (a) FIRST-PLANNED RULE (as s11): the code below is the s11 driver's block, unchanged
print('FIRST-PLANNED RULE (as s11):')
# PRIMARY: same definitions and thresholds as the s10 driver
M = load(out + '/results.json')
R = [] if M is None else M.get('full', [])
cold = [r for r in R if r['kind'] == 'cold']; kid = [r for r in R if r['kind'] == 'kidnap']
sc, sk = sum(bool(r['success']) for r in cold), sum(bool(r['success']) for r in kid)
ok = len(cold) == 15 and len(kid) == 15 and sc >= 14 and sk >= 14
print('done-check PRIMARY (full mode, fixed in advance): cold start success %d/%d (need >= 14/15), kidnap success %d/%d (need >= 14/15) -> %s' % (
    sc, len(cold), sk, len(kid), 'PASS' if ok else 'FAIL'))
for r in cold + kid:
    if not r['success']:
        print('  failed: %s (%s)' % (r['id'], r.get('why')))
# SECONDARY: unmapped-start set, full mode: no wrong pose after t0; time_to_fix_after_exit is reported only
n_exp = len(yaml.safe_load(open(utr))['trials'])
U = load(uout + '/results_unmapped.json')
F = [] if U is None else [r for r in U.get('full', []) if r.get('status') != 'missing']
bad = [r for r in F if r['n_wrong'] > 0]
ok2 = n_exp > 0 and len(F) == n_exp and not bad
print('done-check SECONDARY (unmapped-start set, full mode, fixed in advance): trials with a wrong pose after t0 (> 1 m or wrong floor): %d of %d scored (%d expected; need 0 of %d) -> %s%s' % (
    len(bad), len(F), n_exp, n_exp, 'PASS' if ok2 else 'FAIL', '' if len(F) == n_exp else ' (INCOMPLETE: not every trial was scored)'))
for r in bad:
    print('  wrong pose: %s (%s)' % (r['id'], r.get('why')))
def f(x):
    return 'none' if x is None else '%.2f' % x
print('  time_to_fix_after_exit [s] (reported, no threshold): ' + (', '.join('%s %s' % (r['id'], f(r.get('time_to_fix_after_exit'))) for r in F) or 'n/a'))
if U is not None and U.get('lidar_hyp'):
    L = [r for r in U['lidar_hyp'] if r.get('status') != 'missing']
    print('  lidar_hyp baseline (no criterion): %d of %d trials with a wrong pose after t0; time_to_fix_after_exit [s]: %s' % (
        sum(1 for r in L if r['n_wrong'] > 0), len(L), ', '.join('%s %s' % (r['id'], f(r.get('time_to_fix_after_exit'))) for r in L)))
# ======================================================================================================================================================
# (b) OWNER'S ACCEPTANCE RULE, decided 2026-11-26 before the freeze (docs/phase4_plan.md, T11): full mode, numbers from results.json / results_unmapped.json
# (eval_kidnap.py fields); the one quantity results.json lacks (cold start: wrong poses AFTER the first good pose) is computed below with eval_kidnap's own loader.
print()
print("OWNER'S ACCEPTANCE RULE (decided 2026-11-26 before the freeze), full mode:")
print("  for cold starts and for kidnaps each: (1) >= 13/15 successes; (2) every non-success is 'slow but safe' (a correct pose = eval_kidnap's good pose, <= 0.3 m / 5 deg on the true floor,")
print("  before the trial's scored window ends, and 0 wrong poses (> 1 m) after that recovery); (3) for ALL trials of the kind: (3a) false accepts (b) = 0 and (3b) wrong-pose exposure after a detection <= 3.0 s;")
print("  SECONDARY unchanged: 0 trials with a wrong pose after t0 in the unmapped-start set (full mode)")
OWNER_ERR = None
try:
    sys.dont_write_bytecode = True
    import numpy as np
    sys.path.insert(0, 'src/storeyloc_localization/scripts')
    import eval_kidnap as E          # frozen scorer: load_poses (the same loader the eval used)
    ROOT, PREFIX = 'data/sim/three_floor_identical', 'data/maps/p3_s06b_floor'
    TRS = {t['id']: t for t in yaml.safe_load(open(trials_yaml))['trials']}
    TW = {k: np.loadtxt('%s%d_T_world_floor.txt' % (PREFIX, k)).reshape(4, 4) for k in range(3)}
    GTS = {}
    WIN_END = {'cold': 22.0, 'kidnap': 28.0}    # scored window ends after t0 / tk: cold play window t0 .. t0+22 s; kidnap window tk-12 .. tk+28 s
    def gt_of(rec):
        if rec not in GTS:
            GTS[rec] = np.loadtxt(os.path.join(ROOT, rec, 'groundtruth.tum'))
        return GTS[rec]
    def cold_wrong_after_recovery(r):
        """(first good pose time - t0, number of wrong poses (> 1 m) published after it) from the run output, or (None, None) without a good pose."""
        tr = TRS[r['id']]
        P = E.load_poses(os.path.join(out, 'full', r['id']), TW, gt_of(tr['rec']))
        if P is None:
            return None, None
        good = np.where((P['err'] < 0.3) & (P['yerr'] < 5.0) & (P['floor'] == tr['true_floor']))[0]
        if not len(good):
            return None, None
        return float(P['t'][good[0]] - tr['t0']), int(((np.arange(len(P['t'])) > good[0]) & (P['err'] > 1.0)).sum())
    def slow_but_safe(r, kind):
        """(verdict, text) for a non-success: a good pose within the scored window and 0 wrong poses after it."""
        if kind == 'kidnap':
            t_rec, n_after = r.get('recovery_time'), r.get('n_wrong_after_recovery')
        else:
            t_rec, n_after = cold_wrong_after_recovery(r)
        if t_rec is None:
            return False, 'no correct pose at all (%s)' % r.get('why')
        if t_rec > WIN_END[kind]:
            return False, 'correct pose only %.2f s after %s, after the scored window (%.0f s)' % (t_rec, 't0' if kind == 'cold' else 'tk', WIN_END[kind])
        n_after = n_after or 0
        return n_after == 0, 'correct pose %.2f s after %s (%s), %d wrong pose(s) after that recovery' % (t_rec, 't0' if kind == 'cold' else 'tk', r.get('why'), n_after)
    owner_ok = True
    for kind, rs in (('cold', cold), ('kidnap', kid)):
        n_ok = sum(bool(r['success']) for r in rs)
        c1 = len(rs) == 15 and n_ok >= 13
        nons = [r for r in rs if not r['success']]
        sbs = [(r,) + slow_but_safe(r, kind) for r in nons]
        c2 = all(v for _, v, _ in sbs)
        fa = [r for r in rs if r.get('false_accept')]
        c3a = len(rs) == 15 and not fa
        expo = [(r.get('exposure_post_detection_s') if kind == 'kidnap' else r.get('exposure_s')) or 0.0 for r in rs]
        mx = max(expo) if expo else 0.0
        over = [(r['id'], e) for r, e in zip(rs, expo) if e > 3.0]
        c3b = len(rs) == 15 and not over
        owner_ok = owner_ok and c1 and c2 and c3a and c3b
        print('  %s: (1) successes %d/%d (need >= 13/15) -> %s%s' % (kind, n_ok, len(rs), 'PASS' if c1 else 'FAIL', '' if len(rs) == 15 else ' (INCOMPLETE: need 15 results)'))
        print('  %s: (2) non-successes that are slow but safe: %d of %d -> %s' % (kind, sum(1 for _, v, _ in sbs if v), len(nons), 'PASS' if c2 else 'FAIL'))
        for r, v, txt in sbs:
            print('      %s: %s: %s' % (r['id'], 'slow but safe' if v else 'NOT slow-but-safe', txt))
        print('  %s: (3a) false accepts (b) over all %d trials: %d (need 0) -> %s%s' % (
            kind, len(rs), len(fa), 'PASS' if c3a else 'FAIL', '' if len(rs) == 15 else ' (INCOMPLETE: need 15 results)'))
        for r in fa:
            print('      false accept: %s' % r['id'])
        print('  %s: (3b) wrong-pose exposure after a detection (%s), max over all %d trials: %.2f s (need <= 3.0 s) -> %s' % (
            kind, 'exposure_post_detection_s' if kind == 'kidnap' else 'exposure_s: cold starts have no detection event, so all wrong-pose time counts', len(rs), mx, 'PASS' if c3b else 'FAIL'))
        for i_, e in over:
            print('      over 3.0 s: %s %.2f s' % (i_, e))
    c4 = ok2     # SECONDARY, unchanged: computed in part (a) from results_unmapped.json
    owner_ok = owner_ok and c4
    print('  SECONDARY (unmapped-start set, full mode): trials with a wrong pose after t0: %d of %d scored (%d expected; need 0) -> %s' % (len(bad), len(F), n_exp, 'PASS' if c4 else 'FAIL'))
    print("OWNER'S ACCEPTANCE RULE overall -> %s" % ('PASS' if owner_ok else 'FAIL'))
except Exception as ex:      # never hide part (a) behind a bug here: report loudly
    import traceback
    OWNER_ERR = traceback.format_exc()
    print("OWNER'S ACCEPTANCE RULE overall -> ERROR (the check itself failed; part (a) above is unaffected): %r" % ex)
    print(OWNER_ERR)
# ======================================================================================================================================================
# (c) WHOLE-RUN WRONG POSES (reported, no criterion): every FULL-mode run, over the whole replay including before tk; the injected pose counted separately
print()
print('WHOLE-RUN WRONG POSES (reported, no criterion): every full-mode run, poses more than 1 m from GT over the WHOLE replay (including before tk); the injected pose of a kidnap is counted separately:')
try:
    sys.path.insert(0, kdir)
    import count_wrong_whole as C
    def whole(id_, run, rec, tk=None, inj=None):
        if not os.path.isdir(run):
            print('  %s: MISSING (no result directory)' % id_); return None
        gt_, tw_ = C.load_context('data/sim/three_floor_identical', 'data/maps/p3_s06b_floor', rec)
        res = C.analyse(run, gt_, tw_, tk, inj)
        lines = C.report(res)
        print('  %s%s: %s' % (id_, '' if tk is None else ' (tk %.1f)' % tk, lines[0]))
        for ln in lines[1:]:
            print('  ' + ln)
        return res
    trs_main = yaml.safe_load(open(trials_yaml))['trials']
    flagged = []
    for tr in trs_main:
        inj = dict(floor=tr['floor'], x=tr['wrong_pose']['x'], y=tr['wrong_pose']['y']) if tr['kind'] == 'kidnap' else None
        res = whole(tr['id'], os.path.join(out, 'full', tr['id']), tr['rec'], tr.get('tk'), inj)
        if res and res['n_other'] > 0:
            flagged.append(tr['id'])
    print('  main set, full mode: %d of %d runs with wrong poses other than the injected one%s' % (len(flagged), len(trs_main), ': ' + ', '.join(flagged) if flagged else ''))
    trs_unm = yaml.safe_load(open(utr))['trials']
    flagged = []
    for tr in trs_unm:
        res = whole(tr['id'], os.path.join(uout, 'full', tr['id']), tr['rec'])
        if res and res['n_other'] > 0:
            flagged.append(tr['id'])
    print('  unmapped-start set, full mode: %d of %d runs with wrong poses (a cold start: the replay begins at t0, nothing was injected)%s' % (len(flagged), len(trs_unm), ': ' + ', '.join(flagged) if flagged else ''))
except Exception as ex:
    import traceback
    print('WHOLE-RUN WRONG POSES: ERROR (the report itself failed; parts (a) and (b) above are unaffected): %r' % ex)
    print(traceback.format_exc())
PY
echo "held-out kidnap/cold-start/unmapped-start evaluation finished; see $OUT/summary.md, $UOUT/summary_unmapped.md and $OUT/done_check.txt"
