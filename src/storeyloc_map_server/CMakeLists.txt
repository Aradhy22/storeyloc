cmake_minimum_required(VERSION 3.8)
project(storeyloc_map_server)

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
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(strataslam_map src/strataslam_map.cpp)
target_include_directories(strataslam_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(strataslam_map PUBLIC ${PCL_LIBRARIES} Eigen3::Eigen yaml-cpp)

add_executable(map_server src/map_server_node.cpp)
target_link_libraries(map_server strataslam_map)
ament_target_dependencies(map_server rclcpp sensor_msgs geometry_msgs std_msgs pcl_conversions)

add_executable(export_floor_pcd src/export_floor_pcd.cpp)
target_link_libraries(export_floor_pcd strataslam_map)

install(TARGETS strataslam_map EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS map_server export_floor_pcd DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_strataslam_map test/test_strataslam_map.cpp)
  target_link_libraries(test_strataslam_map strataslam_map)
  target_compile_definitions(test_strataslam_map PRIVATE
    FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/two_floor_map")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(PCL Eigen3 yaml-cpp)
ament_package()
