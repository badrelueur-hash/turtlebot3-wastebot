cmake_minimum_required(VERSION 3.8)
project(pid_controller)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# ===== Compilation du nœud PID Rotation =====
add_executable(pid_rotation src/pid_rotation.cpp)
ament_target_dependencies(pid_rotation
  rclcpp
  geometry_msgs
  nav_msgs
)

# ===== Compilation de mon nouveau nœud PID Navigation =====
add_executable(pid_navigation src/pid_navigation.cpp)
ament_target_dependencies(pid_navigation
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
)

# Suivi de trajectoire non lineaire
add_executable(trajectory_tracking src/trajectory_tracking.cpp)
ament_target_dependencies(trajectory_tracking rclcpp geometry_msgs nav_msgs sensor_msgs)

# Navigation autonome avec LiDAR
add_executable(obstacle_avoidance src/obstacle_avoidance.cpp)
ament_target_dependencies(obstacle_avoidance rclcpp geometry_msgs sensor_msgs)

install(TARGETS
  obstacle_avoidance
  trajectory_tracking
  pid_rotation
  pid_navigation
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
