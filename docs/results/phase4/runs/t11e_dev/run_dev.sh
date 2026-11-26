#!/usr/bin/env bash
# T11e: re-run of the DEVELOPMENT trial sets (s10 main, s11 main, s11 unmapped, normal-tracking regression) with the fixed localization system
# (main install/ == install_p4fix/, floor_coordinator_node sha256 48f6bec1...). Modes full and lidar_hyp only (legacy = PHASE3=1 is unchanged by construction).
# Modelled on data/results/phase4/heldout_s11/run_kidnap_heldout_s11.sh and data/results/phase4/t11c_integration/run_equiv.sh (clean ROS env, main install only,
# at most two replays at a time on ROS_DOMAIN_ID 91 and 92). No freeze/HELDOUT guards. s12 is never touched.
# Stages (each runner skips a (mode, trial) that already has a DONE marker; a half-finished directory is MOVED aside to <dir>.partial.<time>, never deleted):
#   1. s10 main set   -> t11e_dev/s10/{full,lidar_hyp}/<trial>/            run_kidnap_trials.py --modes full,lidar_hyp --domains 91,92
#   2. s11 main set   -> t11e_dev/s11/{full,lidar_hyp}/<trial>/
#   3. s11 unmapped   -> t11e_dev/s11/unmapped/{full,lidar_hyp}/<trial>/   run_unmapped_trials.py
#   4. tracking       -> t11e_dev/tracking/<rec>/ (s11 s09 s04 s05)        run_tracking.py (= t11c_integration/run_baseline.py, new output dir)
# then scoring with eval_kidnap.py / eval_unmapped.py (same commands as the s11 driver). Writes t11e_dev/DONE at the end.
# usage: setsid nohup bash data/results/phase4/t11e_dev/run_dev.sh > data/results/phase4/t11e_dev/driver.out 2>&1 &
set -uo pipefail
WS=/home/aradhy/major_slam_ws; cd "$WS"
T=data/results/phase4/t11e_dev
H=data/results/phase4/heldout_s11
TRIALS10=data/results/phase4/heldout/kidnap/trials_s10.yaml
TRIALS11=$H/kidnap/trials_s11.yaml
UTRIALS=$H/kidnap/trials_unmapped_s11.yaml
O10=$T/s10; O11=$T/s11; OU=$T/s11/unmapped
MODES=full,lidar_hyp; DOMAINS=91,92
BIN=install/storeyloc_multifloor/lib/storeyloc_multifloor/floor_coordinator_node
BIN2=install_p4fix/storeyloc_multifloor/lib/storeyloc_multifloor/floor_coordinator_node

check_domains() {
  local -A ANC=(); local p=$$ d pid
  while [ "$p" -gt 1 ]; do ANC[$p]=1; p=$(awk '{print $4}' "/proc/$p/stat" 2>/dev/null || echo 0); done
  for d in /proc/[0-9]*; do
    pid=${d#/proc/}; [ -n "${ANC[$pid]:-}" ] && continue
    if [ -r "$d/environ" ] && tr '\0' '\n' < "$d/environ" 2>/dev/null | grep -qx -e 'ROS_DOMAIN_ID=91' -e 'ROS_DOMAIN_ID=92'; then
      echo "REFUSED: process $pid ($(tr '\0' ' ' < "$d/cmdline" | cut -c1-100)) is using ROS_DOMAIN_ID 91 or 92." >&2; exit 5
    fi
  done
}
CLEAN=(env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID -u VIO_PREFIX -u VIO)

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

mkdir -p "$O10" "$O11" "$OU" "$T/tracking"
sha256sum "$BIN" "$BIN2" > "$T/binary_hash_start.txt"; cat "$T/binary_hash_start.txt"
[ "$(sha256sum "$BIN" | cut -d' ' -f1)" = "$(sha256sum "$BIN2" | cut -d' ' -f1)" ] || { echo "REFUSED: install/ and install_p4fix/ floor_coordinator_node differ" >&2; exit 4; }
echo "=== T11e start $(date '+%F %T')"

# ---- stage 1: s10 main set ------------------------------------------------------------------------------------------------------------
check_domains; move_aside "$TRIALS10" "$O10" "$MODES"
echo "=== $(date +%T) stage 1: s10 main set, modes $MODES, domains $DOMAINS"
"${CLEAN[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 src/storeyloc_localization/scripts/run_kidnap_trials.py "$0" "$1" --modes "$2" --domains "$3"' \
  "$TRIALS10" "$O10" "$MODES" "$DOMAINS" 2>&1 | tee -a "$O10/driver.log" || echo "stage 1 runner exited non-zero"

# ---- stage 2: s11 main set ------------------------------------------------------------------------------------------------------------
check_domains; move_aside "$TRIALS11" "$O11" "$MODES"
echo "=== $(date +%T) stage 2: s11 main set, modes $MODES, domains $DOMAINS"
"${CLEAN[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 src/storeyloc_localization/scripts/run_kidnap_trials.py "$0" "$1" --modes "$2" --domains "$3"' \
  "$TRIALS11" "$O11" "$MODES" "$DOMAINS" 2>&1 | tee -a "$O11/driver.log" || echo "stage 2 runner exited non-zero"

# ---- stage 3: s11 unmapped set ---------------------------------------------------------------------------------------------------------
check_domains; move_aside "$UTRIALS" "$OU" "$MODES"
echo "=== $(date +%T) stage 3: s11 unmapped set, modes $MODES, domains $DOMAINS"
"${CLEAN[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 '"$H"'/kidnap/run_unmapped_trials.py "$0" "$1" --modes "$2" --domains "$3"' \
  "$UTRIALS" "$OU" "$MODES" "$DOMAINS" 2>&1 | tee -a "$OU/driver.log" || echo "stage 3 runner exited non-zero"

# ---- stage 4: normal-tracking regression (full mode, whole recordings) -----------------------------------------------------------------
check_domains
echo "=== $(date +%T) stage 4: tracking s11 s09 s04 s05 (full mode, two at a time on domains 91/92)"
"${CLEAN[@]}" python3 "$T/run_tracking.py" s11 s09 s04 s05 2>&1 | tee -a "$T/tracking/driver.log" || echo "stage 4 runner exited non-zero"

# ---- scoring (same commands as the s11 driver) ----------------------------------------------------------------------------------------
echo "=== $(date +%T) scoring"
python3 src/storeyloc_localization/scripts/eval_kidnap.py "$TRIALS10" "$O10" --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor > "$O10/eval.out" 2>&1 || true
python3 src/storeyloc_localization/scripts/eval_kidnap.py "$TRIALS11" "$O11" --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor > "$O11/eval.out" 2>&1 || true
python3 "$H/kidnap/eval_unmapped.py" "$UTRIALS" "$OU" --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor > "$OU/eval.out" 2>&1 || true
sha256sum "$BIN" "$BIN2" > "$T/binary_hash_end.txt"; cat "$T/binary_hash_end.txt"
echo "=== T11e finished $(date '+%F %T')"
date '+%F %T' > "$T/DONE"
