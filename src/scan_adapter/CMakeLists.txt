cmake_minimum_required(VERSION 3.8)
project(scan_adapter)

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
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Pure conversion logic lives in a small library so it can be unit tested
# without spinning up a ROS node.
add_library(odometry_math src/odometry_math.cpp)
target_include_directories(odometry_math PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(odometry_math rclcpp nav_msgs geometry_msgs tf2_ros)

add_executable(tf_to_odometry_node src/tf_to_odometry_node.cpp)
target_link_libraries(tf_to_odometry_node odometry_math)
ament_target_dependencies(tf_to_odometry_node
  rclcpp nav_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs)

add_executable(path_relay_node src/path_relay_node.cpp)
ament_target_dependencies(path_relay_node rclcpp nav_msgs geometry_msgs)

install(TARGETS tf_to_odometry_node path_relay_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_odometry_math test/test_odometry_math.cpp)
  if(TARGET test_odometry_math)
    target_link_libraries(test_odometry_math odometry_math)
    ament_target_dependencies(test_odometry_math rclcpp nav_msgs geometry_msgs)
  endif()
endif()

ament_package()
