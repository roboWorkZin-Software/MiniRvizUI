cmake_minimum_required(VERSION 3.8)
project(rf2o_stage0_core_probe LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

set(RF2O_CORE_SOURCE
  "/home/thanusree/pengro-mini-rviz/ros2/rf2o_laser_odometry/src/CLaserOdometry2D.cpp"
  CACHE FILEPATH "RF2O core source used by the offline probe")

add_executable(rf2o_core_probe
  probe.cpp
  "${RF2O_CORE_SOURCE}")
target_include_directories(rf2o_core_probe PRIVATE
  "/home/thanusree/pengro-mini-rviz/ros2/rf2o_laser_odometry/include")
target_link_libraries(rf2o_core_probe Eigen3::Eigen)
ament_target_dependencies(rf2o_core_probe
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs)
