cmake_minimum_required(VERSION 3.16)
project(storeyloc_vo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc features2d calib3d)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

add_library(storeyloc_vo src/rgbd_odometry.cpp)
target_include_directories(storeyloc_vo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(storeyloc_vo PUBLIC ${OpenCV_LIBS} Eigen3::Eigen)

add_executable(vo_bag_tool src/vo_bag_tool.cpp)
target_link_libraries(vo_bag_tool storeyloc_vo)
ament_target_dependencies(vo_bag_tool rclcpp rosbag2_cpp rosbag2_storage sensor_msgs tf2_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS storeyloc_vo EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS vo_bag_tool DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/eval_vo.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rgbd_odometry test/test_rgbd_odometry.cpp)
  target_link_libraries(test_rgbd_odometry storeyloc_vo)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(OpenCV Eigen3)
ament_package()
