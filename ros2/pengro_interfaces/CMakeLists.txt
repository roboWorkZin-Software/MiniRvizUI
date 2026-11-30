cmake_minimum_required(VERSION 3.8)
project(pengro_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ObjectDetection.msg"
  "msg/ObjectDetectionArray.msg"
  "msg/PersonDetection.msg"
  "msg/PersonDetectionArray.msg"
  "srv/ManageExploration.srv"
  "srv/ManageOccupancyMap.srv"
  "srv/MeasureDepth.srv"
  DEPENDENCIES geometry_msgs nav_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
