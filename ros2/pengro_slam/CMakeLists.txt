cmake_minimum_required(VERSION 3.8)
project(pengro_slam)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/odom_compat_relay.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME odom_compat_relay
)

install(PROGRAMS scripts/slam_readiness.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME slam_readiness
)

install(PROGRAMS scripts/imu_calibration.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME imu_calibration
)

install(PROGRAMS scripts/sensor_calibration_tools.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sensor_calibration_tools
)

install(PROGRAMS scripts/imu_conditioner.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME imu_conditioner
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_sensor_fusion_launch test/test_sensor_fusion_launch.py)
  ament_add_pytest_test(test_slam_readiness_tf test/test_slam_readiness_tf.py)
  ament_add_pytest_test(test_imu_conditioner test/test_imu_conditioner.py)
  ament_add_pytest_test(test_imu_offline_calibration test/test_imu_offline_calibration.py)
  ament_add_pytest_test(test_sensor_calibration_tools test/test_sensor_calibration_tools.py)
endif()

ament_package()
