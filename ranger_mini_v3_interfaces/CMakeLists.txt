cmake_minimum_required(VERSION 3.8)
project(ranger_mini_v3_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RebarNode.msg"
  "msg/TaskMap.msg"
  "msg/Station.msg"
  "msg/StationPlan.msg"
  "msg/DockingResult.msg"
  "msg/MissionReport.msg"
  "msg/TargetPrior.msg"
  "msg/TargetSupportPrior.msg"
  "srv/GetTaskMap.srv"
  "srv/PlanStations.srv"
  "action/DockToStation.action"
  "action/WorkAtStation.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
