#!/usr/bin/env bash
# Writes manifest_s12.sha256 (paths relative to the workspace root; verify with: cd <ws> && sha256sum -c <manifest>).
# Adapted from data/results/phase4/heldout_s11/freeze/make_manifest_s11.sh. Hashing only reads bytes: it does not run anything on the held-out recording s12.
# It is run by the PLANNER at sign-off (not before: T11e must pass first); the list below is complete, so the manifest can be generated at that time.
#
# What changed w.r.t. the s11 script:
#   - the recording is s12 and the s12 trial files / scripts / driver are listed (the s11 generator, mask and helpers were copied byte-identical into heldout_s12/kidnap);
#   - the system is one main build: EVERY file under install/ is hashed (symlinks resolved: sha256sum reads through a link, the manifest keeps the install/ path),
#     except python byte-code caches; there is no install_vio5 overlay any more. compare_system_s12.sh proves install/ == install_p4fix/ (the frozen copy of the build);
#   - the sources of the packages behind the binaries now include storeyloc_vio, storeyloc_vo, storeyloc_interfaces, storeyloc_localization and the patched localizer
#     (src/upstream/lidar_localization_ros2: src/, include/, launch/, param/, CMakeLists.txt, package.xml) plus patches/;
#   - no comparison with the s10 manifest (the s10 system is NOT the s12 system: the T11 fixes changed it); the end-of-run guard is compare_system_s12.sh.
#
# usage (workspace root or anywhere): bash data/results/phase4/heldout_s12/freeze/make_manifest_s12.sh
# Refuses to overwrite an existing canonical manifest unless REGENERATE=1 (do NOT regenerate after sign-off).
# Test hooks (scratch runs only; the real run sets none of them): MANIFEST_OUT=<other path>, S12_DIR=<other recording dir>, ALLOW_MISSING=1 (skip, with a warning,
# files that do not exist yet), SKIP_COMPARE=1 (do not call compare_system_s12.sh at the end).
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../../.." && pwd); cd "$WS"
H=data/results/phase4/heldout_s12
CANON=$H/freeze/manifest_s12.sha256
OUT=${MANIFEST_OUT:-$CANON}
S12=${S12_DIR:-data/sim/three_floor_identical/s12}
S=src/storeyloc_localization
LIST=$(mktemp)
trap 'rm -f "$LIST"' EXIT
add() { for f in "$@"; do echo "$f" >> "$LIST"; done; }
addfind() { find "$@" -type f ! -path '*/__pycache__/*' ! -name '*.pyc' | LC_ALL=C sort >> "$LIST"; }   # a directory tree, sorted, without python byte-code caches
if [ "$OUT" = "$CANON" ] && [ -e "$CANON" ] && [ "${REGENERATE:-}" != 1 ]; then
  echo "REFUSED: $CANON exists (the freeze). Set REGENERATE=1 only before sign-off." >&2; exit 3
fi
: > "$LIST"
# (a) s12 inputs (bag mcap + metadata, groundtruth and floors.csv are also in s12/SHA256SUMS)
find "$S12/bag" -type f | LC_ALL=C sort >> "$LIST"
add "$S12"/{groundtruth.tum,floors.csv,meta.yaml,SHA256SUMS}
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
# (c) the build the runs execute: EVERY file under install/ (the main install holds storeyloc_vio / vo / reloc / multifloor / floor_belief / map_server / localization /
#     interfaces, strataslam_*, ndt_omp_ros2, the patched lidar_localization_ros2 (node, component lib, start_lifecycle_node.py), the launch files and config files,
#     setup.bash and friends). It is a symlink install: most entries are links into build/ and src/, hashed through the link (the resolved target). Python byte-code
#     caches are excluded: python writes them while the launch files load (install/.../launch/__pycache__), they are not part of the build.
addfind -L install
# (d) sources of the packages behind the binaries (ties the binaries to the code the reviewers read) + the patched localizer + upstream pins. Whole directories of the
#     source subdirectories (no tests, READMEs or docs), the CMakeLists.txt and package.xml.
for pkg in storeyloc_multifloor storeyloc_floor_belief storeyloc_reloc storeyloc_map_server storeyloc_vio storeyloc_vo storeyloc_interfaces storeyloc_localization; do
  for sub in src include config launch msg; do
    [ -d "src/$pkg/$sub" ] && addfind "src/$pkg/$sub"
  done
  add src/$pkg/CMakeLists.txt src/$pkg/package.xml
done
for sub in src include launch param; do
  [ -d "src/upstream/lidar_localization_ros2/$sub" ] && addfind "src/upstream/lidar_localization_ros2/$sub"
done
add src/upstream/lidar_localization_ros2/CMakeLists.txt src/upstream/lidar_localization_ros2/package.xml
find patches -type f -name '*.patch' | LC_ALL=C sort >> "$LIST"
add storeyloc.repos
# (e) launch files and parameters (also reachable through install/, listed by name so that a reader can see them)
add $S/launch/localize_multifloor.launch.py $S/config/lidar_localization_sim.yaml
add src/storeyloc_vio/launch/vio.launch.py src/storeyloc_vio/config/vio_sim_rig.yaml
add scripts/env_localhost.sh config/dds/cyclonedds_localhost.xml config/dds/fastdds_localhost.xml
# (f) runner, scoring and helper scripts (the frozen scripts that the s10 and s11 manifests hashed), then the s12 files
add $S/scripts/{run_kidnap_trials.py,eval_kidnap.py,inject_initialpose.py,run_multifloor.sh,prep_start.py,tf_static_from_bag.py,record_multifloor.py,make_kidnap_trials.py}
add $H/kidnap/{make_trials_s11.py,trials_s12.yaml,trials_s12.md,trials_unmapped_s12.yaml,run_unmapped_trials.py,eval_unmapped.py,mapped_mask.py,mapped_mask.json,audit_trials_vs_mask.py,count_wrong_whole.py}
add $H/run_kidnap_heldout_s12.sh $H/freeze/compare_system_s12.sh $H/freeze/make_manifest_s12.sh
awk '!seen[$0]++' "$LIST" > "$LIST.u" && mv "$LIST.u" "$LIST"      # a file listed by two sections (e.g. a launch file under (d) and (e)) is hashed once
: > "$OUT"
while IFS= read -r f; do
  if [ ! -f "$f" ]; then
    if [ "${ALLOW_MISSING:-}" = 1 ]; then echo "WARNING: missing $f (skipped, ALLOW_MISSING)" >&2; continue; fi
    echo "missing $f" >&2; exit 1
  fi
  sha256sum "$f" >> "$OUT"
done < "$LIST"
dup=$(awk '{print $2}' "$OUT" | sort | uniq -d | head -3); [ -z "$dup" ] || { echo "duplicate manifest entries: $dup" >&2; exit 1; }
(cd "$S12" && sha256sum --quiet -c SHA256SUMS) && echo "s12 SHA256SUMS verified"
sha256sum --quiet -c "$OUT" && echo "manifest verifies: $(wc -l < "$OUT") entries ($OUT)"
echo "manifest sha256 $(sha256sum "$OUT" | cut -d' ' -f1)"
if [ "${SKIP_COMPARE:-}" != 1 ]; then
  bash "$H/freeze/compare_system_s12.sh" --quiet
fi
if [ "$OUT" != "$CANON" ]; then
  echo "scratch manifest ($OUT): not the canonical freeze manifest"
fi
