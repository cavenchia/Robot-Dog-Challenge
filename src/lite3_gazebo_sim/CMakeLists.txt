cmake_minimum_required(VERSION 3.8)
project(lite3_gazebo_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

# Gazebo system plugin: moves the Lite3 model to the pose the kinematic driver publishes.
add_library(lite3_kinematic_pose SHARED src/kinematic_pose.cc)
target_compile_features(lite3_kinematic_pose PRIVATE cxx_std_17)
target_link_libraries(lite3_kinematic_pose
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register
  ignition-transport11::ignition-transport11
  ignition-msgs8::ignition-msgs8)
install(TARGETS lite3_kinematic_pose LIBRARY DESTINATION lib)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/gz_lite3 scripts/cloud_relay scripts/live_nav2 scripts/make_world scripts/random_layout scripts/random_arena scripts/practice
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
ament_package()
