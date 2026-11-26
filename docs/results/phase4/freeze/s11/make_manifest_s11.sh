#!/usr/bin/env bash
# Writes manifest_s11.sha256 (paths relative to the workspace root; verify with: cd <ws> && sha256sum -c <manifest>).
# Adapted from data/results/phase4/heldout/freeze/make_manifest_kidnap.sh. Hashing only reads bytes: it does not run anything on the held-out recording s11.
# The system part of the manifest (map, visual DB, binaries, sources, launch files, parameters, scripts) is the SAME list as the s10 manifest, so that
# compare_system_s10.sh can show that nothing of the system changed since the s10 freeze; the s11 inputs and the new s11 files are added.
#
# usage (workspace root or anywhere): bash data/results/phase4/heldout_s11/freeze/make_manifest_s11.sh
# Refuses to overwrite an existing canonical manifest unless REGENERATE=1 (do NOT regenerate after sign-off).
# Test hooks (scratch runs only; the real run sets none of them): MANIFEST_OUT=<other path>, S11_DIR=<other recording dir>, ALLOW_MISSING=1 (skip, with a warning,
# files that do not exist yet).
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../../.." && pwd); cd "$WS"
H=data/results/phase4/heldout_s11
CANON=$H/freeze/manifest_s11.sha256
OUT=${MANIFEST_OUT:-$CANON}
S11=${S11_DIR:-data/sim/three_floor_identical/s11}
S=src/storeyloc_localization
LIST=$(mktemp)
trap 'rm -f "$LIST"' EXIT
add() { for f in "$@"; do echo "$f" >> "$LIST"; done; }
if [ "$OUT" = "$CANON" ] && [ -e "$CANON" ] && [ "${REGENERATE:-}" != 1 ]; then
  echo "REFUSED: $CANON exists (the freeze). Set REGENERATE=1 only before sign-off." >&2; exit 3
fi
: > "$LIST"
# (a) s11 inputs (bag mcap(s) + groundtruth are also in s11/SHA256SUMS)
find "$S11/bag" -type f | LC_ALL=C sort >> "$LIST"
add "$S11"/{groundtruth.tum,floors.csv,meta.yaml,SHA256SUMS}
# (b) the map actually loaded (map_server / coordinator: manifest, profile, transitions, fused transforms, per floor metadata + keyframes + edges + floor cloud +
#     per-keyframe clouds); NOT hashed: floor_00k/lidar and floor_00k/visual (raw per-keyframe scans/images, never read by the map server)
add data/maps/p3_s06b/{manifest.yaml,profile.yaml,transitions.yaml,storeyloc_floors.yaml,global_cloud.pcd}
add data/maps/p3_s06b/fused/*
for k in 000 001 002; do
  add data/maps/p3_s06b/floor_$k/{metadata.yaml,keyframes.csv,edges.csv,floor_cloud.pcd}
  find data/maps/p3_s06b/floor_$k/clouds -type f | LC_ALL=C sort >> "$LIST"
done
add data/maps/p3_s06b_floor{0,1,2}_T_world_floor.txt        # survey registrations (initial pose + evaluation only)
add data/maps/p3_s06b_visual/{visual_db.bin,vocabulary.bin,stats.json}
# (c) binaries actually used. Main install (symlink install: the files are hashed through the links): coordinator node (+ static libs it links), floor_belief node,
#     map_server, reloc lib, lidar_localization node + component lib; overlay install_vio5: vio_node + its static libs (vio_node links the VIO/VO libraries statically)
add install/storeyloc_multifloor/lib/storeyloc_multifloor/floor_coordinator_node install/storeyloc_multifloor/lib/libfloor_coordinator_lib.a
add install/storeyloc_floor_belief/lib/storeyloc_floor_belief/{floor_belief_node,zones_from_map.py}
add install/storeyloc_map_server/lib/storeyloc_map_server/map_server install/storeyloc_map_server/lib/libstrataslam_map.a
add install/storeyloc_reloc/lib/libstoreyloc_reloc_lib.a
add install/lidar_localization_ros2/lib/lidar_localization_ros2/{lidar_localization_node,start_lifecycle_node.py} install/lidar_localization_ros2/lib/liblidar_localization_component.so
add install_vio5/storeyloc_vio/lib/storeyloc_vio/vio_node install_vio5/storeyloc_vio/lib/libstoreyloc_vio.a install_vio5/storeyloc_vo/lib/libstoreyloc_vo.a
add install_vio5/storeyloc_vio/share/storeyloc_vio/launch/vio.launch.py
# (d) sources of the packages whose binaries are used (ties the binaries to the code the reviewers read) + upstream pins
for pkg in storeyloc_multifloor storeyloc_floor_belief storeyloc_reloc storeyloc_map_server; do
  find src/$pkg/src src/$pkg/include -type f | LC_ALL=C sort >> "$LIST"
  add src/$pkg/CMakeLists.txt src/$pkg/package.xml
done
add storeyloc.repos
# (e) launch files and parameters
add $S/launch/localize_multifloor.launch.py $S/config/lidar_localization_sim.yaml
add src/storeyloc_vio/launch/vio.launch.py src/storeyloc_vio/config/vio_sim_rig.yaml
add scripts/env_localhost.sh config/dds/cyclonedds_localhost.xml config/dds/fastdds_localhost.xml
# (f) runner, scoring and helper scripts (as in the s10 manifest), then the new s11 files
add $S/scripts/{run_kidnap_trials.py,eval_kidnap.py,inject_initialpose.py,run_multifloor.sh,prep_start.py,tf_static_from_bag.py,record_multifloor.py,make_kidnap_trials.py}
add $H/kidnap/{make_trials_s11.py,trials_s11.yaml,trials_s11.md,trials_unmapped_s11.yaml,run_unmapped_trials.py,eval_unmapped.py}
add $H/run_kidnap_heldout_s11.sh $H/freeze/compare_system_s10.sh
# mapped_mask.py / mapped_mask.json (the unmapped-area definition used by the trial generator): found in the kidnap dir, the s11 dir or the freeze dir; exactly one place each
for f in mapped_mask.py mapped_mask.json; do
  found=()
  for d in $H/kidnap $H $H/freeze; do [ -f "$d/$f" ] && found+=("$d/$f"); done
  if [ "${#found[@]}" -eq 1 ]; then add "${found[0]}"
  elif [ "${#found[@]}" -eq 0 ]; then
    if [ "${ALLOW_MISSING:-}" = 1 ]; then echo "WARNING: $f not found (ALLOW_MISSING)" >&2; else echo "missing $f (looked in $H/kidnap, $H, $H/freeze)" >&2; exit 1; fi
  else echo "ambiguous $f: ${found[*]}" >&2; exit 1; fi
done
# the s10 trial generator, if the s11 generator or the mask script imports it (its hash is then also part of the s10 manifest, so compare_system_s10.sh covers it)
if grep -qsE "^[[:space:]]*(import|from)[[:space:]]+make_trials_s10" $H/kidnap/make_trials_s11.py $H/kidnap/mapped_mask.py $H/mapped_mask.py; then
  add data/results/phase4/heldout/kidnap/make_trials_s10.py; echo "note: make_trials_s10.py is imported by the s11 generator/mask script: hashed too" >&2
fi
: > "$OUT"
while IFS= read -r f; do
  if [ ! -f "$f" ]; then
    if [ "${ALLOW_MISSING:-}" = 1 ]; then echo "WARNING: missing $f (skipped, ALLOW_MISSING)" >&2; continue; fi
    echo "missing $f" >&2; exit 1
  fi
  sha256sum "$f" >> "$OUT"
done < "$LIST"
dup=$(awk '{print $2}' "$OUT" | sort | uniq -d | head -3); [ -z "$dup" ] || { echo "duplicate manifest entries: $dup" >&2; exit 1; }
(cd "$S11" && sha256sum --quiet -c SHA256SUMS) && echo "s11 SHA256SUMS verified"
sha256sum --quiet -c "$OUT" && echo "manifest verifies: $(wc -l < "$OUT") entries ($OUT)"
echo "manifest sha256 $(sha256sum "$OUT" | cut -d' ' -f1)"
if [ "$OUT" = "$CANON" ]; then
  bash "$H/freeze/compare_system_s10.sh" --quiet
else
  echo "scratch manifest ($OUT): compare with: bash $H/freeze/compare_system_s10.sh --quiet data/results/phase4/heldout/freeze/manifest_kidnap.sha256 $OUT"
fi
