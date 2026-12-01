cmake_minimum_required(VERSION 3.8)
project(mobile_robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/RobotState.msg
  msg/FleetTask.msg
  msg/RouteCommand.msg
  msg/FleetStatus.msg
  srv/AddTask.srv
  srv/CancelTask.srv
  srv/AddRobot.srv
  srv/RemoveRobot.srv
  srv/MappingCommand.srv
  srv/SendRobot.srv
  srv/SetManual.srv
  srv/EditPlan.srv
  srv/RobotCommand.srv
  DEPENDENCIES builtin_interfaces
)

ament_package()
