cmake_minimum_required(VERSION 3.8)
project(arm_manual_interfaces)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CheckedPath.msg" "srv/JogJoint.srv" "srv/JogCartesian.srv" "srv/MoveTarget.srv"
  DEPENDENCIES geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
