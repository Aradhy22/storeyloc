#!/usr/bin/env bash
# Writes manifest_tunnel.sha256 (paths relative to the workspace root; verify with: cd <ws> && sha256sum -c <manifest>).
# Hashing only reads bytes: it does not run anything on the held-out recordings.
set -euo pipefail
WS=$(cd "$(dirname "$0")/../../../../.." && pwd); cd "$WS"
OUT=data/results/phase4/heldout/freeze/manifest_tunnel.sha256
FILES=(
  data/sim/long_tunnel/t02/bag/bag_0.mcap data/sim/long_tunnel/t02/bag/metadata.yaml data/sim/long_tunnel/t02/groundtruth.tum
  data/sim/long_tunnel/t02/floors.csv data/sim/long_tunnel/t02/meta.yaml data/sim/long_tunnel/t02/SHA256SUMS
  data/sim/long_corridor/c02/bag/bag_0.mcap data/sim/long_corridor/c02/bag/metadata.yaml data/sim/long_corridor/c02/groundtruth.tum
  data/sim/long_corridor/c02/floors.csv data/sim/long_corridor/c02/meta.yaml
  data/maps/long_tunnel_survey/map.pcd data/maps/long_corridor_survey/map.pcd
  storeyloc.repos
  patches/lidar_localization_ros2/0001-gicp-hessian-degeneracy-and-solution-remapping.patch
  install_ll6/lidar_localization_ros2/lib/lidar_localization_ros2/lidar_localization_node
  install_ll6/lidar_localization_ros2/lib/liblidar_localization_component.so
  install_vio5/storeyloc_vio/lib/storeyloc_vio/vio_node
  install_vio5/storeyloc_vio/lib/libstoreyloc_vio.a
  install_vio5/storeyloc_vio/share/storeyloc_vio/launch/vio.launch.py
  install_vio5/storeyloc_vo/lib/libstoreyloc_vo.a
  src/storeyloc_vio/config/vio_sim_rig.yaml src/storeyloc_vio/launch/vio.launch.py
  src/storeyloc_localization/launch/localize_bag.launch.py src/storeyloc_localization/config/lidar_localization_sim.yaml
  src/storeyloc_localization/scripts/run_fusion_variant.sh src/storeyloc_localization/scripts/score_fusion.py
  src/storeyloc_localization/scripts/aggregate_repeats.py src/storeyloc_localization/scripts/record_extra.py
  src/storeyloc_localization/scripts/tf_static_from_bag.py src/storeyloc_localization/scripts/prep_start.py
  src/storeyloc_localization/scripts/eval_localization.py src/storeyloc_localization/scripts/record_tum.py
  install/storeyloc_localization/lib/storeyloc_localization/record_tum.py
  scripts/env_localhost.sh config/dds/cyclonedds_localhost.xml config/dds/fastdds_localhost.xml
  src/storeyloc_sim/worlds/long_tunnel/building.json src/storeyloc_sim/worlds/long_corridor/building.json
  data/results/phase4/heldout/run_tunnel_heldout.sh
)
: > "$OUT"
for f in "${FILES[@]}"; do
  case "$f" in \#*) continue;; esac
  [ -f "$f" ] || { echo "missing $f" >&2; exit 1; }
  sha256sum "$f" >> "$OUT"
done
(cd data/sim/long_tunnel/t02 && sha256sum --quiet -c SHA256SUMS) && echo "t02 SHA256SUMS verified"
sha256sum --quiet -c "$OUT" && echo "manifest verifies: $(wc -l < "$OUT") entries"
