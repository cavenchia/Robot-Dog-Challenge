cmake_minimum_required(VERSION 3.8)
project(lite3_gazebo_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
# Gazebo Fortress (ignition-gazebo6) is only needed to RUN the sim. Without it (a laptop or the
# group computer without ros-humble-ros-gz) the package still builds, minus the plugin, so a plain
# `colcon build` of the whole workspace works everywhere.
find_package(ignition-gazebo6 QUIET)
find_package(ignition-plugin1 QUIET COMPONENTS register)
find_package(ignition-transport11 QUIET)
find_package(ignition-msgs8 QUIET)

if(ignition-gazebo6_FOUND AND ignition-plugin1_FOUND AND ignition-transport11_FOUND AND ignition-msgs8_FOUND)
  # Gazebo system plugin: moves the Lite3 model to the pose the kinematic driver publishes.
  add_library(lite3_kinematic_pose SHARED src/kinematic_pose.cc)
  target_compile_features(lite3_kinematic_pose PRIVATE cxx_std_17)
  target_link_libraries(lite3_kinematic_pose
    ignition-gazebo6::ignition-gazebo6
    ignition-plugin1::register
    ignition-transport11::ignition-transport11
    ignition-msgs8::ignition-msgs8)
  install(TARGETS lite3_kinematic_pose LIBRARY DESTINATION lib)
else()
  message(WARNING "Gazebo Fortress development files (ignition-gazebo6) not found: building "
    "lite3_gazebo_sim WITHOUT its Gazebo plugin, so the Gazebo sim won't run. To run it: "
    "sudo apt install ros-humble-ros-gz, then rebuild this package.")
endif()

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/gz_lite3 scripts/cloud_relay scripts/color_compress scripts/objective_camera scripts/live_nav2 scripts/make_world scripts/random_layout scripts/random_arena scripts/grid_course scripts/challenge_course scripts/practice
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
ament_package()
