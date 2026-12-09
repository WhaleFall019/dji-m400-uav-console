cmake_minimum_required(VERSION 3.16)
project(m400_control_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/FlightTransition.action"
  "action/TakeoffToHeight.action"
  "msg/ControlAuthority.msg"
  "msg/ControlStatus.msg"
  "msg/YawSetpoint.msg"
  DEPENDENCIES std_msgs action_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
