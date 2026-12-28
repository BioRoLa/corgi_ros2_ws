# MPC core, without ROS, so it can be linked into tests and other nodes.
add_library(corgi_mpc_core STATIC mpc.cpp)
target_include_directories(corgi_mpc_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../include)
ament_target_dependencies(corgi_mpc_core corgi_utils Eigen3)
target_link_libraries(corgi_mpc_core osqp::osqp OsqpEigen::OsqpEigen yaml-cpp::yaml-cpp)

add_executable(walk_closed walk_closed.cpp)
ament_target_dependencies(walk_closed
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2_msgs
  corgi_msgs
  corgi_utils
  corgi_walk
)
target_link_libraries(walk_closed corgi_mpc_core)

# Open-loop walk: WalkGait straight to motor/command
add_executable(walk_open walk_open.cpp)
ament_target_dependencies(walk_open
  rclcpp
  std_msgs
  corgi_msgs
  corgi_walk
)

install(TARGETS
  walk_closed
  walk_open
  DESTINATION lib/${PROJECT_NAME}
)
