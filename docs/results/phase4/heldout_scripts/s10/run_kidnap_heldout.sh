#!/usr/bin/env bash
# FROZEN HELD-OUT EVALUATION, cold start + kidnap on s10 (Phase 4). One-shot: do not run before the freeze is signed off, and do not edit
# anything listed in freeze/manifest_kidnap.sha256 afterwards. Plan and done-check: freeze/manifest_kidnap.md.
#
# Refuses to run unless HELDOUT_RUN=1 and FREEZE_MANIFEST=data/results/phase4/heldout/freeze/manifest_kidnap.sha256 (the canonical manifest)
# are given AND the manifest verifies (sha256sum -c: s10 inputs, map, visual DB, binaries, launch files, params, scripts, trials, this driver).
# Then runs every trial of trials_s10.yaml in the modes full (system under test), lidar_hyp and legacy (kidnap only), at most two replays at a time
# on ROS_DOMAIN_ID 91 and 92 (other domains belong to other runs), and scores with eval_kidnap.py. Resume: a (mode, trial) that already has a DONE
# marker is skipped; a half-finished directory (no DONE) is MOVED aside to <dir>.partial.<time>, never overwritten or deleted.
# Output: data/results/phase4/heldout/kidnap/{full,lidar_hyp,legacy}/<trial id>/, results.json, summary.md, done_check.txt, driver.log.
#
# usage (workspace root or anywhere):
#   HELDOUT_RUN=1 FREEZE_MANIFEST=data/results/phase4/heldout/freeze/manifest_kidnap.sha256 bash data/results/phase4/heldout/run_kidnap_heldout.sh
# NOTE: run_kidnap_trials.py / run_multifloor.sh themselves carry no held-out guard (src/ is frozen): never call them directly on trials_s10.yaml.
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$WS"
MAN=data/results/phase4/heldout/freeze/manifest_kidnap.sha256
TRIALS=data/results/phase4/heldout/kidnap/trials_s10.yaml
OUT=data/results/phase4/heldout/kidnap
MODES=full,lidar_hyp,legacy
DOMAINS=91,92

# ---- held-out guard (same style as run_fusion_variant.sh) -------------------------------------------------------------------------
if [ "${HELDOUT_RUN:-}" != 1 ] || [ -z "${FREEZE_MANIFEST:-}" ] || [ ! -f "$FREEZE_MANIFEST" ]; then
  echo "REFUSED: s10 is a held-out recording. Needs HELDOUT_RUN=1 and FREEZE_MANIFEST=$MAN (an existing file)." >&2; exit 4
fi
if [ "$(realpath "$FREEZE_MANIFEST")" != "$(realpath "$MAN")" ]; then
  echo "REFUSED: FREEZE_MANIFEST must be the canonical manifest $MAN (got $FREEZE_MANIFEST)." >&2; exit 4
fi
if ! sha256sum --quiet -c "$MAN"; then
  echo "REFUSED: freeze manifest $MAN does not verify (sha256sum -c failed): something frozen changed." >&2; exit 4
fi
(cd data/sim/three_floor_identical/s10 && sha256sum --quiet -c SHA256SUMS)     # the recorder's own sums for s10
echo "held-out run: freeze manifest verified: $(wc -l < "$MAN") entries, manifest sha256 $(sha256sum "$MAN" | cut -d' ' -f1)"

# ---- the replay domains must be free (a second replay on the same domain contaminates both) -------------------------------------
declare -A ANC=(); p=$$
while [ "$p" -gt 1 ]; do ANC[$p]=1; p=$(awk '{print $4}' "/proc/$p/stat" 2>/dev/null || echo 0); done
for d in /proc/[0-9]*; do
  pid=${d#/proc/}
  [ -n "${ANC[$pid]:-}" ] && continue
  if [ -r "$d/environ" ] && tr '\0' '\n' < "$d/environ" 2>/dev/null | grep -qx -e 'ROS_DOMAIN_ID=91' -e 'ROS_DOMAIN_ID=92'; then
    echo "REFUSED: process $pid ($(tr '\0' ' ' < "$d/cmdline" | cut -c1-100)) is using ROS_DOMAIN_ID 91 or 92." >&2; exit 5
  fi
done

mkdir -p "$OUT"
# ---- resume: move half-finished (mode, trial) directories aside, never overwrite -----------------------------------------------------
python3 - "$TRIALS" "$OUT" "$MODES" <<'PY'
import os, sys, time, yaml
trials = yaml.safe_load(open(sys.argv[1]))['trials']; out = sys.argv[2]; stamp = time.strftime('%Y%m%d%H%M%S')
for mode in sys.argv[3].split(','):
    for tr in trials:
        d = os.path.join(out, mode, tr['id'])
        if os.path.isdir(d) and not os.path.exists(os.path.join(d, 'DONE')):
            os.rename(d, '%s.partial.%s' % (d, stamp)); print('moved aside half-finished', d)
PY

# ---- run: clean ROS environment (main install + install_vio5 overlay only; never another worker's overlay) ---------------------------
echo "=== runner $(date +%T): modes $MODES, domains $DOMAINS" | tee -a "$OUT/driver.log"
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID \
  bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 src/storeyloc_localization/scripts/run_kidnap_trials.py "$0" "$1" --modes "$2" --domains "$3"' \
  "$TRIALS" "$OUT" "$MODES" "$DOMAINS" 2>&1 | tee -a "$OUT/driver.log" || echo "runner exited non-zero (rerun this driver to resume)" | tee -a "$OUT/driver.log"

# ---- scoring (eval_kidnap.py as frozen) + the done-check fixed in advance ------------------------------------------------------------
python3 src/storeyloc_localization/scripts/eval_kidnap.py "$TRIALS" "$OUT" --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor > "$OUT/eval.out" 2>&1 || true
python3 - "$OUT" <<'PY' | tee "$OUT/done_check.txt"
import json, sys
R = json.load(open(sys.argv[1] + '/results.json')).get('full', [])
cold = [r for r in R if r['kind'] == 'cold']; kid = [r for r in R if r['kind'] == 'kidnap']
sc, sk = sum(bool(r['success']) for r in cold), sum(bool(r['success']) for r in kid)
ok = len(cold) == 15 and len(kid) == 15 and sc >= 14 and sk >= 14
print('done-check (full mode, fixed in advance): cold start success %d/%d (need >= 14/15), kidnap success %d/%d (need >= 14/15) -> %s' % (
    sc, len(cold), sk, len(kid), 'PASS' if ok else 'FAIL'))
for r in cold + kid:
    if not r['success']:
        print('  failed: %s (%s)' % (r['id'], r.get('why')))
PY
echo "held-out kidnap/cold-start evaluation finished; see $OUT/summary.md and $OUT/done_check.txt"
