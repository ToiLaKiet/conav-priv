cmake_minimum_required(VERSION 3.8)
project(vtr_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MissionState.msg"
  "msg/MappingStatus.msg"
  "msg/PlatformStatus.msg"
  "msg/LocalizationEstimate.msg"
  "msg/LocalizationBelief.msg"
  "srv/StartTeach.srv"
  "srv/StopTeach.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
