cmake_minimum_required(VERSION 3.16)
project(rocker_bogie_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch web
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/odom_to_path.py
    scripts/eval_odom.py
    scripts/poc_vision_node.py
    scripts/poc_mission_executive.py
    scripts/base_station_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
