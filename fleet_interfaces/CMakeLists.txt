cmake_minimum_required(VERSION 3.22)
project(fleet_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Location.msg"
  "msg/LocationArray.msg"
  "msg/RobotState.msg"
  "msg/TaskCommand.msg"
  "msg/Task.msg"
  "msg/PrioritizedTask.msg"
  "msg/TaskFeedback.msg"
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime geometry_msgs)
ament_package()
