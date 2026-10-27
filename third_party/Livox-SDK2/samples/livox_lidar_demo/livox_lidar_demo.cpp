// Livox Mid360S Point Cloud Demo
// - 实时显示雷达点云数据
// - 保存为 PCD 文件
// - 显示帧率和带宽
// - Ctrl+C 优雅退出
//
// 编译: g++ -o livox_lidar_demo livox_lidar_demo.cpp \
//         -I ../../include -L ../../build/sdk_core \
//         -llivox_lidar_sdk_static -lpthread -lrt
//
// 运行: ./livox_lidar_demo <config.json>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>

#include "livox_lidar_api.h"

namespace {

// ============ 全局变量 ============
std::atomic<bool> g_running{true};
std::atomic<uint64_t> g_total_points{0};
std::atomic<uint32_t> g_total_frames{0};
std::chrono::steady_clock::time_point g_start_time;

// ============ 信号处理 ============
void SignalHandler(int signum) {
  std::cout << "\n[信号 " << signum << "] 正在停止..." << std::endl;
  g_running = false;
}

// ============ PCD 文件保存（ASCII 格式，可用 cloudcompare / pcl_viewer 打开） ============
static void SavePCD(const std::string& filename,
                    const std::vector<LivoxLidarCartesianHighRawPoint>& points) {
  std::ofstream ofs(filename);
  if (!ofs.is_open()) {
    std::cerr << "无法打开 PCD 文件: " << filename << std::endl;
    return;
  }
  ofs << "# .PCD v0.7 - Point Cloud Data file format\n"
      << "VERSION 0.7\n"
      << "FIELDS x y z intensity tag\n"
      << "SIZES 4 4 4 1 1\n"
      << "TYPE F F F U U\n"
      << "COUNT 1 1 1 1 1\n"
      << "WIDTH " << points.size() << "\n"
      << "HEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << points.size() << "\n"
      << "DATA ascii\n";
  for (const auto& p : points) {
    // Livox 高精度笛卡尔：x,y,z 是 mm，转成 m
    ofs << (p.x / 1000.0f) << " "
        << (p.y / 1000.0f) << " "
        << (p.z / 1000.0f) << " "
        << static_cast<int>(p.reflectivity) << " "
        << static_cast<int>(p.tag) << "\n";
  }
  ofs.close();
  std::cout << "  ✓ 已保存 " << points.size() << " 个点到 " << filename << std::endl;
}

}  // namespace

// ============ IMU 回调 ============
void ImuDataCallback(uint32_t handle, const uint8_t dev_type,
                     LivoxLidarEthernetPacket* data, void* client_data) {
  if (data == nullptr || data->data_type != kLivoxLidarImuData) return;
  auto* imu = reinterpret_cast<LivoxLidarImuRawPoint*>(data->data);
  // Livox IMU 单位: gyro rad/s, acc m/s²
  // 这里只打印一次（实际可用时不需要每条都打）
  static std::chrono::steady_clock::time_point last_print;
  auto now = std::chrono::steady_clock::now();
  if (now - last_print > std::chrono::seconds(2)) {
    std::cout << "[IMU] acc: (" << std::fixed << std::setprecision(3)
              << imu->acc_x << ", " << imu->acc_y << ", " << imu->acc_z
              << ") m/s²  gyro: (" << imu->gyro_x << ", " << imu->gyro_y
              << ", " << imu->gyro_z << ") rad/s\n";
    last_print = now;
  }
}

// ============ 点云回调（关键）============
void PointCloudCallback(uint32_t handle, const uint8_t dev_type,
                        LivoxLidarEthernetPacket* data, void* client_data) {
  if (data == nullptr) return;

  // 累计统计
  g_total_points += data->dot_num;
  g_total_frames++;

  // 计算实时带宽
  auto now = std::chrono::steady_clock::now();
  double elapsed = std::chrono::duration<double>(now - g_start_time).count();
  double rate = (elapsed > 0) ? g_total_points.load() / elapsed : 0;

  // 解析点云数据
  if (data->data_type == kLivoxLidarCartesianCoordinateHighData) {
    auto* p = reinterpret_cast<LivoxLidarCartesianHighRawPoint*>(data->data);

    // 每 50 帧保存一次完整 PCD（每秒约 10 次），避免文件过大
    static uint32_t frame_count = 0;
    frame_count++;
    if (frame_count % 50 == 0) {
      std::vector<LivoxLidarCartesianHighRawPoint> pts(
          reinterpret_cast<LivoxLidarCartesianHighRawPoint*>(data->data),
          reinterpret_cast<LivoxLidarCartesianHighRawPoint*>(data->data) + data->dot_num);
      char filename[128];
      std::time_t t = std::time(nullptr);
      std::strftime(filename, sizeof(filename),
                    "livox_%Y%m%d_%H%M%S.pcd", std::localtime(&t));
      SavePCD(std::string(filename), pts);
    }

    // 实时打印
    static auto last_print = std::chrono::steady_clock::now();
    if (now - last_print > std::chrono::milliseconds(500)) {
      std::cout << "[" << std::fixed << std::setprecision(1) << elapsed << "s] "
                << "frame: " << g_total_frames.load()
                << "  pts: " << g_total_points.load()
                << "  rate: " << (rate / 1000.0) << "K pts/s"
                << "  (last frame: " << data->dot_num << " pts @"
                << data->frame_cnt << ")\n";
      last_print = now;
    }
  }
  else if (data->data_type == kLivoxLidarCartesianCoordinateLowData) {
    std::cout << "[低精度笛卡尔] " << data->dot_num << " pts\n";
  }
  else if (data->data_type == kLivoxLidarSphericalCoordinateData) {
    std::cout << "[球坐标] " << data->dot_num << " pts\n";
  }
}

// ============ 工作模式切换回调 ============
void WorkModeCallback(livox_status status, uint32_t handle,
                      LivoxLidarAsyncControlResponse* response, void* client_data) {
  if (status == kLivoxLidarStatusSuccess) {
    std::cout << "[工作模式] 雷达已切换到 Normal (开始采样)\n";
  } else {
    std::cerr << "[工作模式] 切换失败 status=" << status << std::endl;
  }
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "用法: " << argv[0] << " <config.json>\n"
              << "示例: " << argv[0] << " /tmp/mid360s_test.json\n"
              << "\n按 Ctrl+C 停止并保存数据\n";
    return 1;
  }

  std::string config_path = argv[1];

  // 注册信号处理
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  std::cout << "========================================\n"
            << " Livox Mid360S 点云 Demo\n"
            << "========================================\n"
            << "配置文件: " << config_path << "\n"
            << "按 Ctrl+C 停止\n\n";

  g_start_time = std::chrono::steady_clock::now();

  // 初始化 SDK
  if (!LivoxLidarSdkInit(config_path.c_str())) {
    std::cerr << "[错误] SDK 初始化失败！请检查:\n"
              << "  1. 雷达 IP 192.168.1.182 是否在网段\n"
              << "  2. 配置文件 host_ip 是否正确\n"
              << "  3. 端口 56000-56500 是否被占用\n";
    return 1;
  }

  // 注册回调
  SetLivoxLidarPointCloudCallBack(PointCloudCallback, nullptr);
  SetLivoxLidarImuDataCallback(ImuDataCallback, nullptr);
  SetLivoxLidarInfoChangeCallback(
      [](uint32_t handle, const LivoxLidarInfo* info, void* client_data) {
        char ip[16] = {0};
        snprintf(ip, sizeof(ip), "%d.%d.%d.%d",
                 info->lidar_ip[0], info->lidar_ip[1],
                 info->lidar_ip[2], info->lidar_ip[3]);
        std::cout << "[设备发现] " << ip << " (handle=" << handle
                  << " sn=" << info->sn << ")\n";
      },
      nullptr);

  // 等待设备发现并切到 Normal 模式
  std::this_thread::sleep_for(std::chrono::seconds(3));

  // 主循环：等待信号
  while (g_running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  // 退出统计
  auto end_time = std::chrono::steady_clock::now();
  double total_time = std::chrono::duration<double>(end_time - g_start_time).count();
  std::cout << "\n========================================\n"
            << " 统计\n"
            << "========================================\n"
            << "总帧数:       " << g_total_frames.load() << "\n"
            << "总点数:       " << g_total_points.load() << "\n"
            << "运行时长:     " << std::fixed << std::setprecision(2)
                               << total_time << " 秒\n"
            << "平均频率:     " << (g_total_frames.load() / total_time)
                               << " Hz\n"
            << "平均点速率:   " << (g_total_points.load() / total_time / 1000.0)
                               << " K pts/s\n";

  // 关闭 SDK
  LivoxLidarSdkUninit();
  std::cout << "\n已退出\n";
  return 0;
}
