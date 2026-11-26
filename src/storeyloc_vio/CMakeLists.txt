cmake_minimum_required(VERSION 3.16)
project(storeyloc_vio)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(storeyloc_vo REQUIRED)

# Pure Eigen library (ESKF + VIO pipeline); no ROS / OpenCV dependency.
add_library(storeyloc_vio src/eskf.cpp src/vio_pipeline.cpp)
target_include_directories(storeyloc_vio PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(storeyloc_vio PUBLIC Eigen3::Eigen)

add_executable(vio_node src/vio_node.cpp)
target_link_libraries(vio_node storeyloc_vio storeyloc_vo::storeyloc_vo)
ament_target_dependencies(vio_node rclcpp sensor_msgs nav_msgs geometry_msgs tf2_msgs tf2_ros diagnostic_msgs message_filters)

add_executable(vio_bag_tool src/vio_bag_tool.cpp)
target_link_libraries(vio_bag_tool storeyloc_vio storeyloc_vo::storeyloc_vo)
ament_target_dependencies(vio_bag_tool rclcpp rosbag2_cpp rosbag2_storage sensor_msgs tf2_msgs)

install(TARGETS storeyloc_vio EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS vio_node vio_bag_tool DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/eval_vio.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_eskf test/test_eskf.cpp)
  target_link_libraries(test_eskf storeyloc_vio)
  ament_add_gtest(test_vio_pipeline test/test_vio_pipeline.cpp)
  target_link_libraries(test_vio_pipeline storeyloc_vio storeyloc_vo::storeyloc_vo)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
