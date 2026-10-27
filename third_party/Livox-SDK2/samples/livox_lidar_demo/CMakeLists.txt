cmake_minimum_required(VERSION 3.0)
project(livox_lidar_demo)

include_directories(${PROJECT_SOURCE_DIR}/../../include)

# Demo 1: 基础点云接收 + 保存 PCD
add_executable(livox_lidar_demo livox_lidar_demo.cpp)
target_link_libraries(livox_lidar_demo
    ${PROJECT_SOURCE_DIR}/../../build/sdk_core/liblivox_lidar_sdk_static.a
    pthread rt
)

# Demo 2: ROS2 Bridge - 需要 ROS2 jazzy 环境
# 用法: 先 source ~/miniconda3/etc/profile.d/conda.sh && conda activate ros2jazzy
#       然后再编译这个 demo
find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)
find_package(builtin_interfaces QUIET)

if(rclcpp_FOUND AND sensor_msgs_FOUND AND builtin_interfaces_FOUND)
    message(STATUS "[ROS2] 找到 ROS2 (rclcpp + sensor_msgs + builtin_interfaces)")

    add_executable(livox_ros2_bridge livox_ros2_bridge.cpp)
    target_link_libraries(livox_ros2_bridge
        ${PROJECT_SOURCE_DIR}/../../build/sdk_core/liblivox_lidar_sdk_static.a
        rclcpp::rclcpp
        sensor_msgs::sensor_msgs
        builtin_interfaces::builtin_interfaces
        pthread rt
    )
    message(STATUS "[ROS2] 将编译 livox_ros2_bridge")
else()
    message(STATUS "[ROS2] ROS2 未找到，跳过 livox_ros2_bridge")
endif()

# Demo 3: OpenGL + SDL2 实时 3D 可视化（无需 ROS2）
find_package(SDL2 QUIET)
find_package(OpenGL QUIET)
find_package(FreeGLUT QUIET)

if(SDL2_FOUND AND OPENGL_FOUND)
    message(STATUS "[VIEWER] 找到 SDL2 + OpenGL")

    add_executable(livox_viewer livox_viewer.cpp)
    target_include_directories(livox_viewer PRIVATE ${SDL2_INCLUDE_DIRS})
    target_link_libraries(livox_viewer
        ${PROJECT_SOURCE_DIR}/../../build/sdk_core/liblivox_lidar_sdk_static.a
        ${SDL2_LIBRARIES}
        GL GLU
        /home/pc/miniconda3/envs/ros2jazzy/lib/libglut.so.3
        pthread rt
    )
    message(STATUS "[VIEWER] 将编译 livox_viewer")
else()
    message(STATUS "[VIEWER] SDL2/OpenGL 未找到，跳过 livox_viewer")
endif()