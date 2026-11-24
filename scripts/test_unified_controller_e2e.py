"""统一控制器的端到端测试。

验证链路：
  发布 nav_msgs/Path → trajectory_adapter → /local_trajectory
                    → trajectory_controller → /cmd_vel

同时模拟 TF(map→base_link) 与安全门控话题，确认：
  1. 收到有效速度指令（非零）
  2. 定位失效时立即停车
  3. 桥禁用时立即停车
  4. 手动 /web_cmd_vel 有更高优先级
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster


def main() -> int:
    rclpy.init()
    node = Node('unified_ctrl_e2e')

    cmds = []
    node.create_subscription(Twist, '/cmd_vel', lambda m: cmds.append(m), 10)
    statuses = []
    from std_msgs.msg import String
    node.create_subscription(String, '/controller/status', lambda m: statuses.append(m.data), 10)

    path_pub = node.create_publisher(Path, '/planned_path', 10)
    # Give DDS time to discover the adapter before the first publish.
    spin_warmup = 1.0
    loc_pub = node.create_publisher(Bool, '/navigation/localization_valid', 10)
    bridge_pub = node.create_publisher(Bool, '/go2w_cmd_enabled', 10)
    manual_pub = node.create_publisher(Twist, '/web_cmd_vel', 10)

    br = StaticTransformBroadcaster(node)

    def send_tf(yaw=0.0):
        t = TransformStamped()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.header.stamp = node.get_clock().now().to_msg()
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.4
        t.transform.rotation.z = math.sin(yaw / 2)
        t.transform.rotation.w = math.cos(yaw / 2)
        br.sendTransform(t)

    def make_path():
        p = Path()
        p.header.frame_id = 'map'
        for x, y in [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0), (6.0, 0.0)]:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = 0.4
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        return p

    gate = {'loc': True, 'bridge': True, 'publish_path': False}
    path_msg = make_path()

    def spin(sec):
        # Republish gates every tick: a single publish can be lost before DDS
        # discovery completes, which looks like "localization invalid".
        end = time.time() + sec
        while time.time() < end:
            send_tf()
            loc_pub.publish(Bool(data=gate['loc']))
            bridge_pub.publish(Bool(data=gate['bridge']))
            if gate['publish_path'] and int(time.time() * 2) % 2 == 0:
                path_pub.publish(path_msg)   # planners republish periodically
            rclpy.spin_once(node, timeout_sec=0.02)

    def last_cmd():
        return cmds[-1] if cmds else None

    ok = True

    # ---- 阶段 1：门控打开 + 有路径 → 应有非零前进速度 ----
    print('[1] 定位有效 + 桥使能 + 有路径 → 期望非零速度')
    gate['loc'] = True
    gate['bridge'] = True
    gate['publish_path'] = True
    spin(6.0)
    c = last_cmd()
    if c is None:
        print('    ❌ 未收到 /cmd_vel'); ok = False
    else:
        print(f'    vx={c.linear.x:.3f} vy={c.linear.y:.3f} wz={c.angular.z:.3f}')
        if abs(c.linear.x) < 1e-3:
            print('    ❌ 速度为零，控制器未跟踪')
            print('    最近状态:', (statuses[-1] if statuses else '(无 status)'))
            ok = False
        else:
            print('    ✔ 正在跟踪轨迹')

    # ---- 阶段 2：定位失效 → 应停车 ----
    print('[2] 定位失效 → 期望停车')
    gate['loc'] = False
    spin(1.5)
    c = last_cmd()
    print(f'    vx={c.linear.x:.3f}')
    if abs(c.linear.x) > 1e-6 or abs(c.angular.z) > 1e-6:
        print('    ❌ 定位失效后仍在运动'); ok = False
    else:
        print('    ✔ 已停车')

    # ---- 阶段 3：恢复定位但禁用桥 → 应停车 ----
    print('[3] 桥禁用 → 期望停车')
    gate['loc'] = True
    gate['bridge'] = False
    spin(1.5)
    c = last_cmd()
    print(f'    vx={c.linear.x:.3f}')
    if abs(c.linear.x) > 1e-6 or abs(c.angular.z) > 1e-6:
        print('    ❌ 桥禁用后仍在运动'); ok = False
    else:
        print('    ✔ 已停车')

    # ---- 阶段 4：手动优先 ----
    print('[4] 手动指令 → 应覆盖自主控制')
    gate['bridge'] = True
    spin(0.5)
    m = Twist()
    m.linear.x = 0.12
    m.angular.z = 0.20
    for _ in range(20):
        manual_pub.publish(m)
        spin(0.05)
    c = last_cmd()
    print(f'    vx={c.linear.x:.3f} wz={c.angular.z:.3f}')
    if abs(c.linear.x - 0.12) > 0.02:
        print('    ❌ 手动指令未生效'); ok = False
    else:
        print('    ✔ 手动优先生效')

    print('\n结论:', '✅ 全部通过' if ok else '❌ 存在失败项')
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
