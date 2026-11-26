#!/usr/bin/env bash
# FROZEN HELD-OUT EVALUATION, tunnel (t02) + corridor (c02). One-shot: do not run before the freeze is signed off,
# and do not edit anything listed in freeze/manifest_tunnel.sha256 afterwards. Plan and done-check: freeze/manifest_tunnel.md.
# Verifies the manifest (inputs, frozen code, binaries, configs), then runs the planned list sequentially, one replay at a time,
# on ROS_DOMAIN_ID 93, writing under data/results/phase4/heldout/tunnel/. Runs that already have a results.json are skipped
# (resume after a crash); nothing is ever overwritten.
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../.." && pwd); cd "$WS"
MAN=data/results/phase4/heldout/freeze/manifest_tunnel.sha256
echo "verifying $MAN"; sha256sum --quiet -c "$MAN"
(cd data/sim/long_tunnel/t02 && sha256sum --quiet -c SHA256SUMS)       # the recorder's own sums for t02
echo "manifest sha256: $(sha256sum "$MAN" | cut -d' ' -f1)"
export HELDOUT_RUN=1 FREEZE_MANIFEST=$MAN OVERLAYS="install install_vio5 install_ll6" ROS_DOMAIN_ID=93
R=src/storeyloc_localization/scripts/run_fusion_variant.sh; O=data/results/phase4/heldout/tunnel
PY=.venv-eval/bin/python; S=src/storeyloc_localization/scripts
T02=data/sim/long_tunnel/t02;   T_MAP=data/maps/long_tunnel_survey/map.pcd;   T_ZONES=src/storeyloc_sim/worlds/long_tunnel/building.json
C02=data/sim/long_corridor/c02; C_MAP=data/maps/long_corridor_survey/map.pcd; C_ZONES=src/storeyloc_sim/worlds/long_corridor/building.json
mkdir -p $O/t02 $O/c02
run() {  # run <out> <zones> <rec> <map> <registration> <seed> <remap> <range>
  local out=$1 zones=$2; shift 2
  if [ -f "$out/results.json" ]; then echo "skip $out"; return; fi
  echo "=== $out $(date +%T)"; ZONES=$zones $R "$@" > "$out.out" 2>&1 || true; tail -n 4 "$out.out" | head -n 1
}
# t02 (300 m tunnel), scan_max_range 100: L1, L2, F1, F2, three rounds (repeats are interleaved so CPU-load drift is spread)
for k in 1 2 3; do
  run $O/t02/L1_rep$k $T_ZONES $T02 $T_MAP $O/t02/L1_rep$k NDT_OMP   imu 0 100
  run $O/t02/L2_rep$k $T_ZONES $T02 $T_MAP $O/t02/L2_rep$k SMALL_GICP imu 0 100
  run $O/t02/F1_rep$k $T_ZONES $T02 $T_MAP $O/t02/F1_rep$k SMALL_GICP vio 0 100
  run $O/t02/F2_rep$k $T_ZONES $T02 $T_MAP $O/t02/F2_rep$k SMALL_GICP vio 1 100
done
# c02 (100 m corridor), scan_max_range 30 and 100: L1, L2, F2, once each
for r in 30 100; do
  run $O/c02/L1_r$r $C_ZONES $C02 $C_MAP $O/c02/L1_r$r NDT_OMP   imu 0 $r
  run $O/c02/L2_r$r $C_ZONES $C02 $C_MAP $O/c02/L2_r$r SMALL_GICP imu 0 $r
  run $O/c02/F2_r$r $C_ZONES $C02 $C_MAP $O/c02/F2_r$r SMALL_GICP vio 1 $r
done
# scoring (strict, stretch: t02 abs(x)<50, c02 abs(x)<20)
$PY $S/score_fusion.py --gt $T02/groundtruth.tum --stretch 50 --out_prefix $O/t02_r100 --vio_ref $O/t02/F2_rep1 \
  --vio_extra $O/t02/F2_rep2 --vio_extra $O/t02/F2_rep3 --vio_extra $O/t02/F1_rep1 --vio_extra $O/t02/F1_rep2 --vio_extra $O/t02/F1_rep3 \
  "L1 rep1=$O/t02/L1_rep1" "L1 rep2=$O/t02/L1_rep2" "L1 rep3=$O/t02/L1_rep3" "L2 rep1=$O/t02/L2_rep1" "L2 rep2=$O/t02/L2_rep2" "L2 rep3=$O/t02/L2_rep3" \
  "F1 rep1=$O/t02/F1_rep1" "F1 rep2=$O/t02/F1_rep2" "F1 rep3=$O/t02/F1_rep3" "F2 rep1=$O/t02/F2_rep1" "F2 rep2=$O/t02/F2_rep2" "F2 rep3=$O/t02/F2_rep3"
# done-check stated in advance: mean ATE of F2 (3 runs) < the best (lowest mean ATE) LiDAR-only config (L1, L2)
python3 $S/aggregate_repeats.py $O/t02_r100_scores.json --check F2 --against L1 L2 --metric ate_all --out $O/t02_r100_repeats.md
for r in 30 100; do
  $PY $S/score_fusion.py --gt $C02/groundtruth.tum --stretch 20 --out_prefix $O/c02_r$r --vio_ref $O/c02/F2_r$r \
    "L1 NDT+IMU=$O/c02/L1_r$r" "L2 GICP+IMU=$O/c02/L2_r$r" "F2 GICP+VIO seed+remap=$O/c02/F2_r$r"
done
echo "held-out tunnel/corridor evaluation finished"
