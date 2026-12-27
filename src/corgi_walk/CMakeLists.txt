cmake_minimum_required(VERSION 3.8)
project(corgi_walk)

# Compiler settings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(corgi_msgs REQUIRED)
find_package(corgi_utils REQUIRED)

# Library
add_library(${PROJECT_NAME}
  src/walk_gait.cpp
  src/trot_gait.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  std_msgs
  geometry_msgs
  corgi_msgs
  corgi_utils
)

# Install
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY plans
  DESTINATION share/${PROJECT_NAME}
)

# Export
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  std_msgs
  geometry_msgs
  corgi_msgs
  corgi_utils
)

# Subdirectory (executables)
add_subdirectory(src)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_swing_height test/test_swing_height.cpp)
  target_link_libraries(test_swing_height ${PROJECT_NAME})
  ament_add_gtest(test_contact_events test/test_contact_events.cpp)
  target_link_libraries(test_contact_events ${PROJECT_NAME})
  ament_add_gtest(test_body_sway test/test_body_sway.cpp)
  target_link_libraries(test_body_sway ${PROJECT_NAME})
  ament_add_gtest(test_stair_plan test/test_stair_plan.cpp)
  target_link_libraries(test_stair_plan ${PROJECT_NAME})
  target_compile_definitions(test_stair_plan PRIVATE PLAN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/plans")
endif()

ament_package()