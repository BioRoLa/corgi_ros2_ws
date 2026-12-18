cmake_minimum_required(VERSION 3.8)
project(corgi_utils)

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(corgi_msgs REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# Library target
add_library(${PROJECT_NAME}
  src/leg_model.cpp
  src/bezier.cpp
  src/swing_planner.cpp
  src/trajectory_plan.cpp
)

# Include directories (Modern CMake)
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${EIGEN3_INCLUDE_DIR}
)

# Dependencies for the library
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  std_msgs
  geometry_msgs
  corgi_msgs
)

# Install library
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# The per-leg direction table both hardware boundaries read (CONVENTIONS.md)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Export for downstream packages
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  std_msgs
  geometry_msgs
  corgi_msgs
  Eigen3
)

add_subdirectory(src)

# module_frame.hpp / module_directions.hpp: the ROS <-> leg-module conversion
# and its table (CONVENTIONS.md section 5)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_module_frame test/test_module_frame.cpp)
  target_include_directories(test_module_frame PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  find_package(yaml-cpp REQUIRED)
  target_link_libraries(test_module_frame yaml-cpp)
  target_compile_definitions(test_module_frame PRIVATE
    MODULE_DIRECTIONS_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/module_directions.yaml")
  # leg_frame.hpp: leg-model frame <-> body frame (CONVENTIONS.md section 4)
  ament_add_gtest(test_leg_frame test/test_leg_frame.cpp)
  target_include_directories(test_leg_frame PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${EIGEN3_INCLUDE_DIR})
endif()

ament_package()
