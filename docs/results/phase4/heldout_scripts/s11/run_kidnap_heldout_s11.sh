#!/usr/bin/env bash
# FROZEN HELD-OUT EVALUATION, cold start + kidnap + unmapped start on s11 (Phase 4). One-shot: do not run before the freeze is signed off, and do not
# edit anything listed in freeze/manifest_s11.sha256 afterwards. Adapted from data/results/phase4/heldout/run_kidnap_heldout.sh (the s10 driver).
#
# Refuses to run unless HELDOUT_RUN=1 and FREEZE_MANIFEST=data/results/phase4/heldout_s11/freeze/manifest_s11.sha256 (the canonical manifest) are
# given AND the manifest verifies (sha256sum -c: s11 inputs, map, visual DB, binaries, launch files, params, scripts, trials, this driver) AND
# freeze/compare_system_s10.sh passes (every shared entry of the s10 and s11 manifests has the same hash: the system under test is the s10 one)
# AND no other process uses ROS_DOMAIN_ID 91 or 92 (checked before each of the two runs).
# Runs, at most two replays at a time on ROS_DOMAIN_ID 91 and 92 (other domains belong to other runs):
#   (i)  the MAIN set kidnap/trials_s11.yaml with the UNCHANGED src/storeyloc_localization/scripts/run_kidnap_trials.py, modes full,lidar_hyp,legacy,
#        results in kidnap/{full,lidar_hyp,legacy}/<trial id>/;
#   (ii) the SECONDARY unmapped-start set kidnap/trials_unmapped_s11.yaml with kidnap/run_unmapped_trials.py, modes full,lidar_hyp,
#        results in kidnap/unmapped/{full,lidar_hyp}/<trial id>/;
# then scores with eval_kidnap.py (main set, unchanged) and kidnap/eval_unmapped.py, and writes kidnap/done_check.txt:
#   PRIMARY   (full mode, same definitions as s10): cold start success >= 14/15 AND kidnap success >= 14/15;
#   SECONDARY (unmapped set, full mode): 0 trials with a wrong pose after t0 (> 1 m or wrong floor); time_to_fix_after_exit reported, no threshold.
# Resume: a (mode, trial) that already has a DONE marker is skipped; a half-finished directory (no DONE) is MOVED aside to <dir>.partial.<time>,
# never overwritten or deleted.
# Output: kidnap/{full,lidar_hyp,legacy}/, kidnap/results.json, kidnap/summary.md, kidnap/eval.out, kidnap/unmapped/{full,lidar_hyp}/,
#         kidnap/unmapped/results_unmapped.json, kidnap/unmapped/summary_unmapped.md, kidnap/unmapped/eval.out, kidnap/done_check.txt, kidnap/driver.log.
#
# usage (workspace root or anywhere):
#   HELDOUT_RUN=1 FREEZE_MANIFEST=data/results/phase4/heldout_s11/freeze/manifest_s11.sha256 bash data/results/phase4/heldout_s11/run_kidnap_heldout_s11.sh
# NOTE: run_kidnap_trials.py / run_multifloor.sh themselves carry no held-out guard (src/ is frozen): never call them directly on trials_s11.yaml.
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$WS"
H=data/results/phase4/heldout_s11
MAN=$H/freeze/manifest_s11.sha256
REC=data/sim/three_floor_identical/s11
TRIALS=$H/kidnap/trials_s11.yaml
UTRIALS=$H/kidnap/trials_unmapped_s11.yaml
OUT=$H/kidnap
UOUT=$H/kidnap/unmapped
MODES=full,lidar_hyp,legacy
UMODES=full,lidar_hyp
DOMAINS=91,92

# ---- held-out guard (same style as run_kidnap_heldout.sh) -----------------------------------------------------------------------
if [ "${HELDOUT_RUN:-}" != 1 ] || [ -z "${FREEZE_MANIFEST:-}" ] || [ ! -f "$FREEZE_MANIFEST" ]; then
  echo "REFUSED: s11 is a held-out recording. Needs HELDOUT_RUN=1 and FREEZE_MANIFEST=$MAN (an existing file)." >&2; exit 4
fi
if [ "$(realpath "$FREEZE_MANIFEST")" != "$(realpath -m "$MAN")" ]; then
  echo "REFUSED: FREEZE_MANIFEST must be the canonical manifest $MAN (got $FREEZE_MANIFEST)." >&2; exit 4
fi
if ! sha256sum --quiet -c "$MAN"; then
  echo "REFUSED: freeze manifest $MAN does not verify (sha256sum -c failed): something frozen changed." >&2; exit 4
fi
(cd "$REC" && sha256sum --quiet -c SHA256SUMS) || { echo "REFUSED: $REC/SHA256SUMS does not verify." >&2; exit 4; }     # the recorder's own sums for s11
if ! bash "$H/freeze/compare_system_s10.sh" --quiet; then
  echo "REFUSED: the system under test differs from the frozen s10 one (freeze/compare_system_s10.sh failed)." >&2; exit 4
fi
echo "held-out run: freeze manifest verified: $(wc -l < "$MAN") entries, manifest sha256 $(sha256sum "$MAN" | cut -d' ' -f1); system identical to the s10 freeze"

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

# ---- run: clean ROS environment (main install + install_vio5 overlay only; never another worker's overlay) ---------------------------
CLEAN=(env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID)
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
python3 - "$OUT" "$UOUT" "$UTRIALS" <<'PY' | tee "$OUT/done_check.txt"
import json, os, sys, yaml
out, uout, utr = sys.argv[1:4]
def load(p):
    return json.load(open(p)) if os.path.exists(p) else None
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
PY
echo "held-out kidnap/cold-start/unmapped-start evaluation finished; see $OUT/summary.md, $UOUT/summary_unmapped.md and $OUT/done_check.txt"
