# 02 · 硬件与网络

## 硬件配置

| 设备 | 型号 | 说明 |
|---|---|---|
| 机器人 | Unitree Go2-W | 轮腿四足 |
| 雷达 | Livox MID360 | 360° 固态激光雷达，内置 IMU |
| 主控 | N150 Mini PC | Ubuntu 24.04 |
| ROS | ROS 2 Jazzy | `/opt/ros/jazzy` |

---

## 网络配置

### 网卡地址

```
enp2s0   192.168.123.99/24    与 Go2-W 通信
enp2s0   192.168.1.50/24      与雷达通信（双 IP）
wlp1s0   10.158.105.217/24    手机所在 Wi-Fi
```

**注意**：`enp2s0` 配了两个 IP，同时服务雷达和机器狗。

### 设备 IP

| 设备 | IP |
|---|---|
| Livox MID360 | `192.168.1.182` |
| Go2-W | `192.168.123.x` 段内 |

### 雷达配置

配置文件：

```
install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json
```

关键字段：

```json
{
  "host_net_info": {
    "cmd_data_ip": "192.168.1.50",
    "push_msg_ip": "192.168.1.50",
    "point_data_ip": "192.168.1.50",
    "imu_data_ip": "192.168.1.50"
  },
  "lidar_configs": [{
    "ip": "192.168.1.182"
  }]
}
```

UDP 端口：`56101 / 56201 / 56301 / 56401 / 56501`

### 检查网络

```bash
# 网卡状态
ip -br addr

# 雷达连通性
ping -c 3 192.168.1.182

# 机器狗连通性
ping -c 3 192.168.123.161

# 雷达数据（需先启动驱动）
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

**期望**：`/livox/lidar` 约 10 Hz，`/livox/imu` 约 200 Hz。

---

## 手机访问网络

### 场景

手机与 Mini PC 连同一个 Wi-Fi（`10.158.105.x` 段）。

### 访问地址

| 服务 | 地址 |
|---|---|
| 建图工作台 | `http://10.158.105.217:8090/` |
| 导航网页 | `http://10.158.105.217:8081/` |
| rosbridge | `ws://10.158.105.217:9090` |

### 前提

1. 服务绑定 `0.0.0.0`（启动脚本已默认）；
2. 手机与电脑同网段；
3. 热点/路由器未开客户端隔离；
4. 防火墙放行（如启用 ufw）。

```bash
# 检查监听
ss -ltn | grep -E ':8081|:8090|:9090'

# 期望看到 0.0.0.0:8090 而非 127.0.0.1:8090
```

### 安全限制

| 风险 | 说明 |
|---|---|
| **9090 无认证** | 任何能连上的人可发布 ROS 指令 |
| 8090 无认证 | 可启动定位、改地图、启停导航 |
| 8081 有授权机制 | 需显式"确认授权运动"才能动 |

**仅在可信网络使用。** 更安全的绑定方式：

```bash
GO2W_WORKBENCH_BIND=10.158.105.217 \
GO2W_WEB_BIND=10.158.105.217 \
bash scripts/start_workbench.sh
```

---

## 常见网络问题

### 雷达连不上

**症状**：

```
[livox_ros_driver2] Livox lidar bind failed
```

**排查**：

```bash
ip -br addr | grep 192.168.1.50    # 确认 IP 存在
ip link show enp2s0                # 确认 UP
ping 192.168.1.182                 # 确认连通
```

**原因**：网卡 DOWN、IP 未配置、雷达未上电、网线问题。

### 手机打不开

| 现象 | 原因 | 处理 |
|---|---|---|
| 完全打不开 | 服务绑 127.0.0.1 | 改 `GO2W_WORKBENCH_BIND=0.0.0.0` |
| 403 "仅允许 localhost" | Host 白名单 | 已修复，按 bind 动态生成 |
| 501 Unsupported method | 缺 do_HEAD | 已修复 |
| 超时 | 不同网段/客户端隔离 | 检查 Wi-Fi |
| 拒绝连接 | 防火墙 | `sudo ufw allow 8090/tcp` |

### rosbridge 占用

**症状**：

```
端口 9090 已被占用
```

**原因**：上次导航未正常退出，rosbridge 残留。

**处理**：

```bash
pkill -f rosbridge_websocket
pkill -f workbench_navigation.launch
sleep 2
ss -ltn | grep 9090    # 确认释放
```

---

## 硬件接口

### Go2-W 通信

```cpp
// go2w_cmd_bridge.cpp
ChannelFactory::Instance()->Init(0, "enp2s0");
SportClient client;
client->Move(vx, vy, vyaw);
```

**要求**：
- `enp2s0` 上有 `192.168.123.x` 段 IP；
- 机器狗处于**可接收运动指令状态**（不是趴下/锁死）。

### 安全限制

```cpp
declare_parameter<double>("max_vx", 0.10);       // 默认 0.1 m/s
declare_parameter<double>("max_vy", 0.05);
declare_parameter<double>("max_vyaw", 0.25);
declare_parameter<double>("cmd_timeout", 0.5);   // 0.5s 无指令发零速
declare_parameter<bool>("send_stopmove_on_disable", true);
declare_parameter<bool>("start_enabled", false); // 默认禁用
```

**实际启动参数**（`workbench_navigation.launch.py`）：

```python
max_vx 0.7, max_vy 0.5, max_vyaw 0.9    # 较宽松，需现场评估
start_enabled false
cmd_timeout 0.5
```
