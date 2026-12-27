# Executables
add_executable(walk_main walk_main.cpp)
target_link_libraries(walk_main ${PROJECT_NAME})
ament_target_dependencies(walk_main
  rclcpp
  corgi_msgs
)

add_executable(trot_main trot_main.cpp)
target_link_libraries(trot_main ${PROJECT_NAME})
ament_target_dependencies(trot_main
  rclcpp
  corgi_msgs
)

add_executable(walk_exp walk_exp.cpp)
target_link_libraries(walk_exp ${PROJECT_NAME})
ament_target_dependencies(walk_exp
  rclcpp
  corgi_msgs
)

# Offline: gait cycle for a stair (no ROS)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
add_executable(optimize_stair_plan optimize_stair_plan.cpp)
target_link_libraries(optimize_stair_plan ${PROJECT_NAME} Eigen3::Eigen Threads::Threads)

# Install executables
install(TARGETS
  walk_main
  trot_main
  walk_exp
  optimize_stair_plan
  DESTINATION lib/${PROJECT_NAME}
)
