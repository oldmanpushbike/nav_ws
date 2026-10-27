// Livox SDK → ROS2 Bridge
// 把 Livox Mid360S 点云和 IMU 数据转发到 ROS2 topic，让 RViz2 可视化
//
// 编译: 见 CMakeLists.txt
// 运行: ./livox_ros2_bridge /tmp/mid360s_test.json
//
// RViz2 添加:
//   - /livox/pointcloud (sensor_msgs/PointCloud2)
//   - /livox/imu (sensor_msgs/Imu)
//   - Fixed Frame: livox_frame

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <thread>

#include "livox_lidar_api.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/imu.hpp>

using namespace std::chrono;

namespace {
std::atomic<bool> g_running{true};
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr g_pc_pub;
rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr g_imu_pub;
rclcpp::Node::SharedPtr g_node;

void SignalHandler(int) {
  std::cout << "\n[信号] 停止中..." << std::endl;
  g_running = false;
  rclcpp::shutdown();
}

void FillPC2Message(sensor_msgs::msg::PointCloud2& msg,
                    const LivoxLidarCartesianHighRawPoint* points,
                    uint32_t count,
                    const builtin_interfaces::msg::Time& stamp) {
  msg.header.stamp = stamp;
  msg.header.frame_id = "livox_frame";
  msg.height = 1;
  msg.width = count;
  msg.is_dense = false;
  msg.is_bigendian = false;

  // 定义字段: x, y, z, intensity, tag
  msg.fields.clear();
  sensor_msgs::msg::PointField f;
  f.datatype = sensor_msgs::msg::PointField::FLOAT32;
  f.count = 1;

  f.name = "x"; f.offset = 0; msg.fields.push_back(f);
  f.name = "y"; f.offset = 4; msg.fields.push_back(f);
  f.name = "z"; f.offset = 8; msg.fields.push_back(f);
  f.name = "intensity"; f.offset = 12;
  f.datatype = sensor_msgs::msg::PointField::UINT8; msg.fields.push_back(f);
  f.name = "tag"; f.offset = 13;
  f.datatype = sensor_msgs::msg::PointField::UINT8; msg.fields.push_back(f);

  msg.point_step = 14;  // 4+4+4+1+1
  msg.row_step = msg.point_step * count;
  msg.data.resize(count * 14);
  std::memcpy(msg.data.data(), points, count * 14);
}
}  // namespace

// IMU 回调
void ImuCb(uint32_t, const uint8_t, LivoxLidarEthernetPacket* data, void*) {
  if (!data || data->data_type != kLivoxLidarImuData || !g_imu_pub) return;
  auto* imu_raw = reinterpret_cast<LivoxLidarImuRawPoint*>(data->data);
  sensor_msgs::msg::Imu msg;
  msg.header.stamp = g_node->now();
  msg.header.frame_id = "livox_imu";
  msg.linear_acceleration.x = imu_raw->acc_x;
  msg.linear_acceleration.y = imu_raw->acc_y;
  msg.linear_acceleration.z = imu_raw->acc_z;
  msg.angular_velocity.x = imu_raw->gyro_x;
  msg.angular_velocity.y = imu_raw->gyro_y;
  msg.angular_velocity.z = imu_raw->gyro_z;
  g_imu_pub->publish(msg);
}

// 点云回调
void PointCloudCb(uint32_t, const uint8_t dev_type,
                  LivoxLidarEthernetPacket* data, void*) {
  if (!data || data->data_type != kLivoxLidarCartesianCoordinateHighData) return;
  if (!g_pc_pub) return;

  auto* pts = reinterpret_cast<LivoxLidarCartesianHighRawPoint*>(data->data);
  sensor_msgs::msg::PointCloud2 msg;
  FillPC2Message(msg, pts, data->dot_num, g_node->now());
  g_pc_pub->publish(msg);
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "用法: " << argv[0] << " <config.json>\n";
    return 1;
  }

  std::signal(SIGINT, SignalHandler);

  // 先初始化 Livox SDK（在 ROS2 init 之前，避免 spdlog 冲突）
  if (!LivoxLidarSdkInit(argv[1])) {
    std::cerr << "[错误] Livox SDK 初始化失败\n";
    return 1;
  }
  SetLivoxLidarPointCloudCallBack(PointCloudCb, nullptr);
  SetLivoxLidarImuDataCallback(ImuCb, nullptr);

  // 再初始化 ROS2（用默认 logging 配置）
  rclcpp::init(argc, argv);
  g_node = rclcpp::Node::make_shared("livox_bridge");
  g_pc_pub = g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/livox/pointcloud", 10);
  g_imu_pub = g_node->create_publisher<sensor_msgs::msg::Imu>(
      "/livox/imu", 10);

  std::cout << "=== Livox → ROS2 Bridge 已启动 ===\n"
            << "  /livox/pointcloud (sensor_msgs/PointCloud2)\n"
            << "  /livox/imu (sensor_msgs/Imu)\n"
            << "配置: " << argv[1] << "\n";

  // ROS spin 线程
  std::thread spin_thread([]() {
    while (g_running && rclcpp::ok()) {
      rclcpp::spin_some(g_node);
      std::this_thread::sleep_for(milliseconds(10));
    }
  });

  // 主线程等待
  while (g_running && rclcpp::ok()) {
    std::this_thread::sleep_for(milliseconds(200));
  }

  spin_thread.join();
  LivoxLidarSdkUninit();
  std::cout << "退出\n";
  return 0;
}