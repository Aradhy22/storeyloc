#!/usr/bin/env bash
# Writes manifest_kidnap.sha256 (paths relative to the workspace root; verify with: cd <ws> && sha256sum -c <manifest>).
# Hashing only reads bytes: it does not run anything on the held-out recording s10.
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../../.." && pwd); cd "$WS"
OUT=data/results/phase4/heldout/freeze/manifest_kidnap.sha256
S=src/storeyloc_localization
LIST=$(mktemp)
add() { for f in "$@"; do echo "$f" >> "$LIST"; done; }
: > "$LIST"
# (a) s10 inputs (bag mcap + groundtruth are also in s10/SHA256SUMS)
add data/sim/three_floor_identical/s10/{bag/bag_0.mcap,bag/metadata.yaml,groundtruth.tum,floors.csv,meta.yaml,SHA256SUMS}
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
# (f) runner, scoring and helper scripts, trial definitions, driver
add $S/scripts/{run_kidnap_trials.py,eval_kidnap.py,inject_initialpose.py,run_multifloor.sh,prep_start.py,tf_static_from_bag.py,record_multifloor.py,make_kidnap_trials.py}
add data/results/phase4/heldout/kidnap/{make_trials_s10.py,trials_s10.yaml}
add data/results/phase4/heldout/run_kidnap_heldout.sh
: > "$OUT"
while IFS= read -r f; do
  [ -f "$f" ] || { echo "missing $f" >&2; rm -f "$LIST"; exit 1; }
  sha256sum "$f" >> "$OUT"
done < "$LIST"
rm -f "$LIST"
(cd data/sim/three_floor_identical/s10 && sha256sum --quiet -c SHA256SUMS) && echo "s10 SHA256SUMS verified"
sha256sum --quiet -c "$OUT" && echo "manifest verifies: $(wc -l < "$OUT") entries"
