# IMU node executable
add_executable(imu_node imu.cpp)
ament_target_dependencies(imu_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  corgi_msgs
)
target_link_libraries(imu_node Eigen3::Eigen mip)

# Raw IMU node executable (1000 Hz accel + gyro for corgi_odometry)
add_executable(imu_raw_node imu_raw.cpp)
ament_target_dependencies(imu_raw_node
  rclcpp
  corgi_msgs
)
target_link_libraries(imu_raw_node Eigen3::Eigen mip)

# IMU listener node executable
add_executable(imu_node_listener imu_listener.cpp)
ament_target_dependencies(imu_node_listener
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  corgi_msgs
)
target_link_libraries(imu_node_listener Eigen3::Eigen mip)

# Install executables
install(TARGETS
  imu_node
  imu_raw_node
  imu_node_listener
  DESTINATION lib/${PROJECT_NAME}
)