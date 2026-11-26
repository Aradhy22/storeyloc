cmake_minimum_required(VERSION 3.8)
project(storeyloc_reloc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc features2d calib3d imgcodecs)
find_package(Eigen3 REQUIRED)
find_package(strataslam_core REQUIRED)

add_library(storeyloc_reloc_lib src/visual_db.cpp src/features.cpp src/relocalizer.cpp)
target_include_directories(storeyloc_reloc_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(storeyloc_reloc_lib PUBLIC ${OpenCV_LIBS} Eigen3::Eigen strataslam::core)

add_library(bag_frames STATIC src/bag_frames.cpp)
target_link_libraries(bag_frames storeyloc_reloc_lib)
ament_target_dependencies(bag_frames rclcpp rosbag2_cpp sensor_msgs tf2_msgs)

add_executable(build_visual_db src/build_visual_db.cpp)
target_link_libraries(build_visual_db bag_frames)

add_executable(rebow_visual_db src/rebow_visual_db.cpp)
target_link_libraries(rebow_visual_db storeyloc_reloc_lib)

add_executable(eval_reloc src/eval_reloc.cpp)
target_link_libraries(eval_reloc bag_frames)

install(TARGETS storeyloc_reloc_lib EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS build_visual_db rebow_visual_db eval_reloc DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_reloc test/test_reloc.cpp)
  target_link_libraries(test_reloc storeyloc_reloc_lib)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 OpenCV strataslam_core)
ament_package()
