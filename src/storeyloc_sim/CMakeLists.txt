cmake_minimum_required(VERSION 3.8)
project(storeyloc_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds models config launch
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/generate_building.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
