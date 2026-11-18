# 01 · 系统架构

## 数据流总览

```
┌─ 建图（离线，一次性）───────────────────────────────┐
│ Livox MID360 → FAST-LIO → scans.pcd                 │
│      ↓                                              │
│ 预处理（下采样 5cm + 统计滤波）                      │
│      ↓                                              │
│ 人工确认地面 → 找平（地面设为 z=0）                  │
│      ↓                                              │
│ 生成 bundle：localization.pcd + navigation/         │
│     navigation/ 内含：layers.npz, meta.yaml,        │
│                       octomap_msg.npz, map.bt       │
└─────────────────────────────────────────────────────┘

┌─ 定位（实时）───────────────────────────────────────┐
│ Livox → FAST-LIO → /Odometry (camera_init 系)       │
│           ↓                                         │
│           /cloud_registered      (camera_init 系)   │
│           /cloud_registered_body (body 系) ← 关键   │
│      ↓                                              │
│ FAST_LIO_LOCALIZATION2                              │
│   ICP 把当前扫描对齐到 localization.pcd             │
│      ↓ /map_to_odom                                 │
│ transform_fusion                                    │
│      ↓ TF: map → camera_init → body → base_link     │
└─────────────────────────────────────────────────────┘

┌─ 全局规划 ──────────────────────────────────────────┐
│ 高度图模型（每列局部地面 + 4邻域高差分级）           │
│      ↓                                              │
│ 三层：traversable / preblocked / risk               │
│      ↓                                              │
│ A*（代价：贴墙距离衰减 + 台坎 + 转向惩罚）           │
│      ↓ /planned_path (nav_msgs/Path)                │
└─────────────────────────────────────────────────────┘

┌─ 控制 ──────────────────────────────────────────────┐
│ d1_controller                                       │
│   纯追踪 κ=2sin(α)/L，蓝球沿折线弧长插值             │
│   + 斜率限制 + 一阶滤波 + 大角度先转                 │
│      ↓ /cmd_vel                                     │
│ go2w_cmd_bridge                                     │
│   授权保活（2s 超时）+ 限幅 + 超时停车               │
│      ↓                                              │
│ Unitree SportClient::Move() → Go2-W                 │
└─────────────────────────────────────────────────────┘

┌─ 界面 ──────────────────────────────────────────────┐
│ 8090 工作台：建图/定位/打包/导航管理/服务监测         │
│ 8081 导航网页：地图/选点/摇杆/授权/限速/碰撞半径     │
│ 9090 rosbridge：WebSocket ↔ ROS                     │
└─────────────────────────────────────────────────────┘
```

---

## 关键文件地图

### 建图与地图处理

| 功能 | 文件 |
|---|---|
| PCD → OctoMap 体素化 | `src/jie_3d_nav/jie_octomap/src/pcd_to_octomap_node.cpp` |
| 占据体素 → Marker | `src/jie_3d_nav/jie_octomap/src/octomap_to_occupied_markers_node.cpp` |
| 地图包管理（保存/加载） | `src/jie_3d_nav/jie_octomap/jie_octomap/map_package_manager.py` |
| Qt 地图编辑器 | `src/jie_3d_nav/jie_octomap/jie_octomap/map_viewer_gui.py` |
| 打包脚本 | `scripts/workbench_package.py` |
| 地面识别与找平 | `scripts/workbench_ground.py` |

### 规划与控制

| 功能 | 文件 |
|---|---|
| **通行层/禁行层/代价层生成** | `src/jie_3d_nav/octo_planner/src/jie_path_node.cpp` |
| **A\* 搜索** | 同上（`planAndPublish()`） |
| **路径跟踪控制器** | `src/jie_3d_nav/octo_planner/src/d1_controller.cpp` |
| 控制器参数 | `src/jie_3d_nav/octo_planner/config/nav_params.yaml` |

### 定位

| 功能 | 文件 |
|---|---|
| ICP 定位 | `src/FAST_LIO_LOCALIZATION2/fast_lio_localization/global_localization.py` |
| TF 融合 | `src/FAST_LIO_LOCALIZATION2/fast_lio_localization/transform_fusion.py` |
| 自动重定位（实验） | `src/FAST_LIO_LOCALIZATION2/fast_lio_localization/automatic_relocalization.py` |
| LIO 主程序 | `src/FAST_LIO_ROS2/src/laserMapping.cpp` |
| LIO 参数 | `src/FAST_LIO_ROS2/config/mid360_nuc_mapping.yaml` |

### 执行

| 功能 | 文件 |
|---|---|
| **Go2-W 指令桥** | `src/go2w_cmd_bridge/src/go2w_cmd_bridge.cpp` |

### 界面

| 功能 | 文件 |
|---|---|
| 工作台后端 | `scripts/workbench_server.py` |
| 工作台前端 | `web/workbench/{index.html,main.js,style.css}` |
| 导航网页 | `src/jie_3d_nav/jie_octomap/web/{index.html,main.js,styles.css}` |
| rosbridge 分片解码 | `src/jie_3d_nav/jie_octomap/web/rosbridge_decoder.js` |
| 控制授权模块 | `src/jie_3d_nav/jie_octomap/web/control_authorization.js` |

### 启动脚本

| 脚本 | 用途 |
|---|---|
| `scripts/start_workbench.sh` | 启动建图工作台 |
| `scripts/start_navigation_web.sh` | 独立启动导航网页 |
| `scripts/workbench_navigation.launch.py` | 导航全套启动（规划器+控制器+网页+桥） |

---

## 话题清单（导航运行时）

### 定位相关

| 话题 | 类型 | 说明 |
|---|---|---|
| `/Odometry` | `nav_msgs/Odometry` | FAST-LIO 里程计 |
| `/cloud_registered` | `PointCloud2` | 配准后点云（`camera_init` 系） |
| `/cloud_registered_body` | `PointCloud2` | **机体系点云（`body` 系）** |
| `/map_to_odom` | `Odometry` | ICP 修正 |
| `/workbench/localization_status` | `String`(JSON) | 定位状态（fitness/RMSE/accepted） |
| `/navigation/localization_valid` | `Bool` | 定位有效性（工作台发布） |

### 规划相关

| 话题 | 类型 | 说明 |
|---|---|---|
| `/octomap` | `octomap_msgs/Octomap` | 八叉树地图 |
| `/octomap_occupied_markers` | `Marker` | 占据体素可视化 |
| `/traversable_cells_markers` | `Marker` | 可通行层（绿） |
| `/preblocked_cells_markers` | `Marker` | 禁行层（红） |
| `/risk_cost_cells` | `PointCloud2` | 代价层（紫，intensity=权重） |
| `/planned_path` | `nav_msgs/Path` | 规划路径 |
| `/tracking_point_marker` | `Marker` | **蓝球（跟踪点）** |
| `/start_point`, `/goal_point` | `PointStamped` | 起终点 |
| `/start_navigation`, `/stop_navigation` | `Bool` | 执行/停止 |

### 控制相关

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | `Twist` | 控制器输出 |
| `/web_cmd_vel` | `Twist` | 网页摇杆 |
| `/nav_speed_limit` | `Float32MultiArray` | 运行时限速 `[线速度, 角速度]` |
| `/go2w_cmd_enable` | `Bool` | 桥使能 |
| `/go2w_cmd_enabled` | `Bool` | 桥实际状态（反馈） |
| `/go2w_control_heartbeat` | `Bool` | 授权保活（400ms，2s 超时） |

### TF 链

```
map ──(ICP 修正)──> camera_init ──(LIO)──> body ──(静态)──> base_link
```

---

## 设计原则

### 1. 定位与规划分离

- **LIO 负责位姿**，规划器只消费位姿，不参与定位；
- 定位不可靠时，规划器无法补偿，只能停车。

### 2. 全局与局部分离

- **全局 A\***：决定大致路线，避开静态地图上的禁行区；
- **局部规划**（待接入）：避开实时出现的动态障碍。

### 3. 安全兜底独立于上层

无论哪层出问题，最终保护是：

```text
定位失效 → 控制器停车（already implemented）
点云断流 → 桥超时停车（already implemented）
手机断连 → 授权保活超时 → 桥禁用
```

### 4. 参数运行时可调

已支持通过 rosapi 在网页改：

- `robot_radius`（碰撞半径）
- `/nav_speed_limit`（限速）

改动后自动重算规划层并重新规划。

### 5. 默认禁止运动

- 桥启动 `start_enabled:=false`
- 需要在网页显式"确认授权运动"
- 授权 2 秒无保活自动禁用

---

## 决策记录

| 决策 | 理由 | 日期 |
|---|---|---|
| 8081 而非 8080 | 保留 KPanel 不动 | - |
| 单一导航栈复用 | 避免重复节点抢 TF | - |
| 高度图替代 3D 体素启发式 | 后者产生多层禁行环堵死走廊 | 2026-11 |
| 纯追踪替代双增益 | 双增益正反馈导致摆动 | 2026-11 |
| 蓝球弧长插值 | 路径简化后直接取顶点会跳 30 m | 2026-11-13 |
| 定位失效可恢复 | 永久 initialized=False 导致必须重启 | 2026-11-13 |
