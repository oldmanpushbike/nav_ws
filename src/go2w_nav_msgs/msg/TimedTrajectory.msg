# 统一轨迹消息：带时间参数化的路径，供统一控制器跟踪。
#
# 设计目的：三种场景（室内 A* 折线 / SCAN B 样条 / 室外高德折线）都转成
# 这一种格式，控制器只实现一次跟踪逻辑。
#
# 时间语义：
#   - t=0 对应 header.stamp
#   - points[i] 在 times[i] 时刻到达（times 单调递增，单位秒）
#   - 控制器按当前时间在 points 间线性插值取目标点与期望速度

std_msgs/Header header

# 轨迹点（map 系或室外局部平面系，与 header.frame_id 一致）
geometry_msgs/Point[] points

# 每个点对应的到达时刻（秒，相对 header.stamp）
float64[] times

# 轨迹完成时的目标朝向（弧度，NaN 表示不要求）
float64 goal_yaw

# 巡航速度（m/s），用于航向/限速参考；0 表示由控制器配置决定
float64 cruise_speed

# 轨迹标识，重规划时递增，控制器据此判断是否需要重新对齐时间
int64 traj_id

# 轨迹来源：1=A*折线 2=SCAN B样条 3=高德路线 9=其它
int32 source
