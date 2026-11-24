cmake_minimum_required(VERSION 3.8)
project(storeyloc_sim_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

add_library(storeyloc_trajectory src/trajectory.cpp src/scenario_io.cpp)
target_include_directories(storeyloc_trajectory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(storeyloc_trajectory PUBLIC yaml-cpp nlohmann_json::nlohmann_json)

add_executable(scenario_driver src/scenario_driver.cpp)
target_link_libraries(scenario_driver storeyloc_trajectory)
ament_target_dependencies(scenario_driver rclcpp std_msgs nav_msgs)

add_executable(gt_recorder src/gt_recorder.cpp)
target_link_libraries(gt_recorder nlohmann_json::nlohmann_json)
ament_target_dependencies(gt_recorder rclcpp std_msgs nav_msgs)

add_executable(trajectory_info src/trajectory_info.cpp)
target_link_libraries(trajectory_info storeyloc_trajectory)

install(TARGETS storeyloc_trajectory scenario_driver gt_recorder trajectory_info
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS scenario_driver gt_recorder trajectory_info
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY scenarios launch test DESTINATION share/${PROJECT_NAME}
  PATTERN "*.cpp" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_trajectory test/test_trajectory.cpp)
  target_link_libraries(test_trajectory storeyloc_trajectory)
  target_compile_definitions(test_trajectory PRIVATE
    TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test"
    SCENARIO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenarios")
endif()

ament_package()
