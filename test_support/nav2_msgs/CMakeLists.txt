# Stand-in for the real nav2_msgs (Humble), used only to build and test in the cloud
# where Nav2 can't be installed. Same type name and fields as the real NavigateToPose.
# Do NOT build this on the robot or group computer: they have the real nav2_msgs.
cmake_minimum_required(VERSION 3.8)
project(nav2_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/NavigateToPose.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
