cmake_minimum_required(VERSION 3.8)
project(storeyloc_multifloor)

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
find_package(diagnostic_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(storeyloc_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(storeyloc_map_server REQUIRED)
find_package(storeyloc_reloc REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_library(floor_coordinator_lib src/floor_coordinator.cpp src/pose_search.cpp src/hypothesis_set.cpp)
target_include_directories(floor_coordinator_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(floor_coordinator_lib PUBLIC Eigen3::Eigen yaml-cpp)

add_executable(floor_coordinator_node src/floor_coordinator_node.cpp)
target_link_libraries(floor_coordinator_node floor_coordinator_lib storeyloc_map_server::strataslam_map storeyloc_reloc::storeyloc_reloc_lib)
ament_target_dependencies(floor_coordinator_node rclcpp sensor_msgs geometry_msgs std_msgs diagnostic_msgs nav_msgs storeyloc_interfaces)

install(TARGETS floor_coordinator_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS floor_coordinator_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose_search test/test_pose_search.cpp)
  target_link_libraries(test_pose_search floor_coordinator_lib)
  ament_add_gtest(test_hypothesis_set test/test_hypothesis_set.cpp)
  target_link_libraries(test_hypothesis_set floor_coordinator_lib)
  ament_add_gtest(test_floor_coordinator test/test_floor_coordinator.cpp)
  target_link_libraries(test_floor_coordinator floor_coordinator_lib)
  target_compile_definitions(test_floor_coordinator PRIVATE STOREYLOC_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_package()
