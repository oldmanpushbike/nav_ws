cmake_minimum_required(VERSION 3.8)
project(go2w_nav_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(go2w_nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Pure tracking math (no ROS), unit tested below.
add_library(trajectory_tracker src/trajectory_tracker.cpp)
target_include_directories(trajectory_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(trajectory_tracker PUBLIC Eigen3::Eigen)

add_library(trajectory_adapter src/trajectory_adapter.cpp)
target_include_directories(trajectory_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(trajectory_adapter Eigen3::Eigen)
ament_target_dependencies(trajectory_adapter nav_msgs geometry_msgs go2w_nav_msgs)

add_executable(trajectory_controller_node src/trajectory_controller_node.cpp)
target_link_libraries(trajectory_controller_node trajectory_tracker)
ament_target_dependencies(trajectory_controller_node
  rclcpp nav_msgs geometry_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs go2w_nav_msgs)

# B-spline input from SCAN-Planner is optional: only enabled when its packages
# are visible in the environment (source SCAN-Planner/install first).
find_package(scan_planner_msgs QUIET)
find_package(bspline_opt QUIET)

add_executable(trajectory_adapter_node src/trajectory_adapter_node.cpp)
target_link_libraries(trajectory_adapter_node trajectory_adapter)
ament_target_dependencies(trajectory_adapter_node
  rclcpp nav_msgs geometry_msgs go2w_nav_msgs)
if(scan_planner_msgs_FOUND AND bspline_opt_FOUND)
  target_compile_definitions(trajectory_adapter_node PRIVATE HAVE_SCAN_BSPLINE)
  ament_target_dependencies(trajectory_adapter_node scan_planner_msgs bspline_opt)
  message(STATUS "trajectory_adapter: B-spline input ENABLED")
else()
  message(STATUS "trajectory_adapter: B-spline input disabled (SCAN-Planner not found)")
endif()

install(TARGETS trajectory_controller_node trajectory_adapter_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_trajectory_tracker test/test_trajectory_tracker.cpp)
  if(TARGET test_trajectory_tracker)
    target_link_libraries(test_trajectory_tracker trajectory_tracker)
  endif()
endif()

ament_package()
