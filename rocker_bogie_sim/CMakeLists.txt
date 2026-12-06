cmake_minimum_required(VERSION 3.16)
project(rocker_bogie_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/world_markers.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
