cmake_minimum_required(VERSION 3.8)
project(storeyloc_localization)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/record_tum.py scripts/build_oracle_map.py scripts/eval_localization.py
  scripts/prep_start.py scripts/run_localization.sh scripts/publish_map_pcd.py scripts/register_map.py scripts/compare_maps.py
  scripts/record_multifloor.py scripts/run_multifloor.sh scripts/eval_multifloor.py scripts/aggregate_phase2.py scripts/viz_localization.py scripts/view_localization.sh scripts/viz_multifloor.py
  scripts/phase2/run_phase2.sh scripts/phase2/localize_with_offset.sh scripts/phase2/convergence.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
