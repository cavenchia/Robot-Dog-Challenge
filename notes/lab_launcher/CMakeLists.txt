cmake_minimum_required(VERSION 3.5)
project(lite3_launcher)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/odom_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
