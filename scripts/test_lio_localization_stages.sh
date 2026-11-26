#!/bin/bash
# LIO + 定位 分阶段测试
# 用法: bash scripts/test_lio_localization_stages.sh [stage]
#   stage: sensors | lio | loc | all

# 注意：不能用 set -u，ROS 的 setup.bash 会引用未定义变量
WS=/home/pc/go2w_nav_ws
MAP=$WS/maps/bundle_20261113_161758_537643/localization.pcd
LOG=/tmp/liotest
mkdir -p "$LOG"

stage="${1:-all}"

setup_env() {
  set +u          # setup.bash 依赖未定义变量
  source /opt/ros/jazzy/setup.bash
  cd "$WS"
  source install/setup.bash
  export ROS_DOMAIN_ID=30
  export RCUTILS_LOGGING_BUFFERED_STREAM=1
  set -u
}

kill_all() {
  pkill -9 -f fastlio_mapping 2>/dev/null
  pkill -9 -f livox_ros_driver2_node 2>/dev/null
  pkill -9 -f open3d_loc_node 2>/dev/null
  sleep 2
}

echo "══════════════════════════════════════════════"
echo " LIO + 定位 分阶段测试"
echo "══════════════════════════════════════════════"

# ─────────────────────────────────────────────
# 阶段 1：传感器
# ─────────────────────────────────────────────
if [ "$stage" = "sensors" ] || [ "$stage" = "all" ]; then
  echo
  echo "【阶段 1】传感器"
  kill_all
  setup_env

  setsid ros2 launch livox_ros_driver2 msg_MID360s_launch.py \
    > "$LOG/livox.log" 2>&1 &
  echo "等待雷达启动..."
  sleep 12

  echo -n "  /livox/lidar  : "
  timeout 6 ros2 topic hz /livox/lidar 2>/dev/null | head -1 || echo "无数据"
  echo -n "  /livox/imu    : "
  timeout 6 ros2 topic hz /livox/imu   2>/dev/null | head -1 || echo "无数据"

  if [ "$stage" = "sensors" ]; then
    echo "（--sensors 模式，保留进程）"
    exit 0
  fi
fi

# ─────────────────────────────────────────────
# 阶段 2：LIO 静止稳定性
# ─────────────────────────────────────────────
if [ "$stage" = "lio" ] || [ "$stage" = "all" ]; then
  echo
  echo "【阶段 2】LIO 静止稳定性（10 秒）"
  setup_env

  setsid ros2 run fast_lio fastlio_mapping --ros-args \
    --params-file "$WS/src/FAST_LIO_ROS2/config/mid360.yaml" \
    > "$LOG/lio.log" 2>&1 &
  echo "等待 LIO 初始化..."
  sleep 15

  if ! pgrep -x fastlio_mapping > /dev/null; then
    echo "  ✗ LIO 进程已退出"
    tail -10 "$LOG/lio.log"
    exit 1
  fi

  timeout 30 python3 - <<'PY'
import rclpy, time, numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('t_lio')
o = []
n.create_subscription(Odometry, '/Odometry',
    lambda m: o.append((time.time(), m.pose.pose.position.x,
                        m.pose.pose.position.y, m.pose.pose.position.z)), 10)
t0 = time.time()
while time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.1)
if len(o) > 20:
    a = np.array([[x, y, z] for _, x, y, z in o])
    t = np.array([tt for tt, _, _, _ in o])
    d = np.linalg.norm(np.diff(a, axis=0), axis=1)
    sp = d / np.maximum(np.diff(t), 1e-3)
    tot = np.linalg.norm(a[-1] - a[0])
    print(f'  样本 {len(o)}  跨度 {t[-1]-t[0]:.1f}s')
    print(f'  10s 位移: {tot:.4f} m        (通过标准 < 0.05)')
    print(f'  速度 p50: {np.median(sp):.4f} m/s  max: {sp.max():.2f}')
    print(f'  终点位置: {a[-1].round(3)}')
    print('  判定:', '✅ 通过' if tot < 0.05 else '❌ 漂移过大')
else:
    print(f'  ✗ /Odometry 样本不足 ({len(o)})，LIO 可能无输出')
rclpy.shutdown()
PY

  echo -n "  /cloud_registered 滞后: "
  timeout 20 python3 - <<'PY'
import rclpy, time
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
rclpy.init(); n = Node('t_lag')
got = []
n.create_subscription(PointCloud2, '/cloud_registered',
    lambda m: got.append(m.header.stamp), rclpy.qos.qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 8 and not got:
    rclpy.spin_once(n, timeout_sec=0.2)
now = n.get_clock().now().to_msg()
ns = now.sec + now.nanosec * 1e-9
if got:
    ts = got[0].sec + got[0].nanosec * 1e-9
    lag = ns - ts
    print(f'{lag:.3f}s  (通过标准 < 0.15)  {"✅" if lag < 0.15 else "❌ 仍在积压"}')
else:
    print('无数据 ❌')
rclpy.shutdown()
PY

  echo -n "  日志 No point 次数: "
  tr -d '\000' < "$LOG/lio.log" 2>/dev/null | grep -c 'No point' || echo 0

  if [ "$stage" = "lio" ]; then
    echo "（--lio 模式，保留进程）"
    exit 0
  fi
fi

# ─────────────────────────────────────────────
# 阶段 3：定位
# ─────────────────────────────────────────────
if [ "$stage" = "loc" ] || [ "$stage" = "all" ]; then
  echo
  echo "【阶段 3】定位（open3d）"
  setup_env

  setsid ros2 run open3d_loc open3d_loc_node --ros-args \
    -p map_path:="$MAP" \
    -p odometry_topic:=/Odometry \
    -p scan_topic:=/cloud_registered \
    -p max_correction_translation:=0.0 \
    -p max_correction_angle_deg:=0.0 \
    > "$LOG/loc.log" 2>&1 &
  echo "等待定位收敛..."
  sleep 18

  if ! pgrep -x open3d_loc_node > /dev/null; then
    echo "  ✗ 定位进程已退出"
    tail -10 "$LOG/loc.log"
    exit 1
  fi

  timeout 25 python3 - <<'PY'
import rclpy, json, time
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); n = Node('t_loc')
got = []
n.create_subscription(String, '/workbench/localization_status',
                      lambda m: got.append(m.data), 10)
t0 = time.time()
while time.time() - t0 < 12 and len(got) < 4:
    rclpy.spin_once(n, timeout_sec=0.2)
if got:
    best = None
    for g in got:
        d = json.loads(g)
        f = d.get('fitness', 0)
        print(f"  accepted={d.get('accepted')}  fitness={f:.3f}"
              f"  rmse={d.get('rmse', 0):.3f}  {d.get('reason', '')}")
        if best is None or f > best:
            best = f
    print('  判定:', '✅ 通过' if best and best > 0.8 else
          ('⚠ 偏低' if best and best > 0.5 else '❌ 匹配失败'))
else:
    print('  ✗ 无定位状态输出')
rclpy.shutdown()
PY

  echo
  echo "  定位日志尾部："
  tail -5 "$LOG/loc.log" | sed 's/^/    /'
fi

echo
echo "══════════════════════════════════════════════"
echo " 测试结束，进程保留用于检查"
echo "  日志: $LOG/"
echo "══════════════════════════════════════════════"
