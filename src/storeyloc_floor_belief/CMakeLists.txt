cmake_minimum_required(VERSION 3.8)
project(storeyloc_floor_belief)

if(NOT CMAKE_BUILD_TYPE)
  # the pose searches (grid + pattern refinement, ~300 ms unoptimised, ~10 ms optimised) must run optimised
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(storeyloc_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(floor_belief_lib src/floor_belief.cpp src/threshold_floor.cpp src/zones.cpp)
target_include_directories(floor_belief_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(floor_belief_lib PUBLIC Eigen3::Eigen yaml-cpp)

add_executable(floor_belief_node src/floor_belief_node.cpp)
target_link_libraries(floor_belief_node floor_belief_lib)
ament_target_dependencies(floor_belief_node rclcpp sensor_msgs geometry_msgs std_msgs storeyloc_interfaces)

add_executable(replay_csv tools/replay_csv.cpp)
target_link_libraries(replay_csv floor_belief_lib)

install(TARGETS floor_belief_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS floor_belief_node replay_csv DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/eval_floor.py scripts/gt_pose_pub.py scripts/zones_from_map.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_floor_belief test/test_floor_belief.cpp)
  target_link_libraries(test_floor_belief floor_belief_lib)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_zones_from_map test/test_zones_from_map.py)
endif()

ament_package()
