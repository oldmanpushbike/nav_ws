# 19 · 原型流程与现有接口对照

验证日期：2026-11-29。基于当前工作树及提交 f1a1816 的后端源码。

## 结论

简洁布局可以保留，但不能把服务准备、定位有效性、规划结果和执行确认合成一次无条件的“开始”。本次已修正原型的关键前置条件和停止语义。

验证分为两部分：静态检查现有 API、ROS 发布/订阅及配置；浏览器验证原型的模拟状态和请求事件。原型没有发送实际 HTTP 动作请求，没有启动 ROS、SDK 桥或机器人。

## 已修正的原型行为

| 功能         | 原来的不一致                     | 对齐后的流程                                                                        |
| ------------ | -------------------------------- | ----------------------------------------------------------------------------------- |
| 定位准备     | 打开页面就显示定位就绪           | 默认尚未定位；准备定位、等待里程计/匹配状态，再由用户核对位置和朝向                 |
| 导航准备     | 无启动定位和导航服务步骤         | 模拟 localize → 状态读取 → start_nav → nav_goal → 等待路径                          |
| 执行         | 本地画出折线便可执行             | 路径返回后才开放确认执行；nav_execute 提交后还需等待控制器状态                      |
| 停止         | 暂停后沿原时间轴继续             | 改为 nav_stop；清除原型的路径就绪状态，重新规划并再次确认                           |
| 结束定位     | 切换场景只换界面                 | 切换地图/场景前结束定位；执行中阻止直接切换                                         |
| 网页停止     | 显示“急停已复位”                 | 明确为“停止运动”请求；返回检查不会使能运动。网页按钮不代替硬件急停                  |
| 停止与建图   | 停止运动会清除录制进度           | nav_stop 不终止录制或地图处理；返回后继续查看、结束或处理当前地图                   |
| 地图保存     | 结束录制后立即命名并处理         | finish → 等待 stopping/pending → 预览后 keep 或 discard；当前后端不接受自定义归档名 |
| 预处理       | 当前点云一直作为后续输入         | process 后等待新 prepared 文件；地面识别使用新文件，打包使用找平后的文件            |
| 地面确认     | 直接点击找平，没有候选标识       | GET /api/ground → 选择 candidate → 勾选目视确认 → level                             |
| 参数范围     | 分辨率和限速上限超出当前配置     | 分辨率 0.1–0.5 m，车体半径 0.2–1.5 m；原型线速度上限对齐当前控制器 0.35 m/s         |
| 避障方式     | 看起来可在运行中立即切换         | 对应 start_nav 的 controller_mode；定位启动后锁定选项，结束定位后可重选             |
| 命名点位     | 容易误解为后端永久保存           | 标为本次会话暂存；当前 API 无点位持久化动作                                         |
| 初始点位     | 默认 Open3D 下选择点位就改变位姿 | 仅手动定位方式提交 initialpose；默认自动匹配方式禁用初始点位输入                    |
| 非完整地图包 | 所有地图项目均能用于导航         | 未完成打包的样例禁用；真实接入必须筛选完整 bundle 并通过后端一致性检查              |

以上异步步骤在原型中使用短延时及模拟请求事件表示。真正接入后，必须使用后端返回的状态和文件结果，不能保留“延时到了就成功”的判断。

## 接口映射

动作均通过 POST /api/action 携带 action；查询通过 GET。

| 用户操作      | 接口/ROS 通道           | 必要数据或条件                                                                  |
| ------------- | ----------------------- | ------------------------------------------------------------------------------- |
| 查看状态      | GET /api/status         | mode、telemetry、localization、navigation、controller                           |
| 地图预览      | GET /api/preview?file=… | maps 下已有 PCD；需把预览结果与当前选择文件对应                                 |
| 查看规划层    | GET /api/layers?file=…  | bundle 下的 localization.pcd                                                    |
| 启动定位      | localize                | file；localization_backend 为 open3d 或 python；服务端须处于 idle               |
| 手动初值      | initialpose             | x/y/z 为米、yaw 为度；localizing 且里程计足够新鲜                               |
| 准备导航      | start_nav               | 已启动配套定位；bundle.json、定位图哈希、地图包文件完整；controller_mode        |
| 设置目标      | nav_goal                | x/y/z 为 map 米制坐标，yaw 为度；定位 accepted 且未过期；已有导航服务           |
| 确认执行      | nav_execute             | 当前路径非空、定位有效、不处于手动授权                                          |
| 停止运动      | nav_stop                | 清除手动授权，ROS 队列请求 stop 并禁用桥；不停止建图进程                        |
| 关闭定位/导航 | stop_localization       | 停止指令桥、导航、融合、定位、FAST-LIO、雷达服务                                |
| 录制点云      | start → finish          | idle → mapping → stopping → pending                                             |
| 保留/放弃     | keep / discard          | 必须处于 pending；后端按时间戳归档，忽略显示名称                                |
| 预处理        | process                 | file、voxel；完成后重新读取文件列表，确认新 prepared 文件                       |
| 地面候选      | GET /api/ground?file=…  | idle；候选缓存绑定源文件路径和修改时间                                          |
| 找平          | level                   | 同一文件的有效 candidate 索引；输出新的找平文件                                 |
| 打包          | package                 | file、resolution、radius；processing 后等待 idle、result 及文件完整性           |
| 运行时限速    | /nav_speed_limit        | std_msgs/msg/Float32MultiArray，data=[vx,wz]；当前 HTTP action 不提供 set_speed |

源码依据：scripts/workbench_server.py、scripts/workbench_navigation.launch.py、
src/go2w_nav_controller/config/controller.yaml、
src/go2w_nav_controller/src/trajectory_controller_node.cpp。

注意：当前原型的像素坐标、点云、路径和定位结果仍是演示数据。真实接入时必须由真实渲染坐标反投影获得 map 坐标，保留目标处的 z 和朝向；不可把演示像素公式发给机器人。

## 需要后端修复或联调确认的阻塞项

### 1. 默认 Open3D 定位节点没有接收 initialpose

服务端 initialpose 会排队并发布 /initialpose。但默认启动的 open3d_loc_node.cpp 只订阅里程计和点云，初值取启动参数 init_x 等，没有 /initialpose 订阅。

因此 HTTP 动作被接受不代表手动起点生效。原型将手动初值限定到现有 Python 后端。若要在默认 C++ 后端支持自选起点，需要补齐订阅、初值更新、滤波器重置及重新匹配状态。

依据：scripts/workbench*server.py 的 localize、initialpose、initial_pose；
src/open3d_loc_ros2/src/open3d_loc_node.cpp 的订阅初始化和 init_pose*。

### 2. 静态全局路径与 3 秒轨迹过期策略不一致

默认 unified 模式中，A\* 路径通过 trajectory_adapter_node 的 onPath 转成轨迹，适配器没有定时重发。规划器的周期任务重发地图层，未周期重发规划路径。

统一控制器按 now - traj*received* > trajectory_timeout 判断过期，默认值为 3 秒。因此没有新路径更新时，长路径执行或较长的人工确认可能进入 trajectory stale。

这是从代码推导出的阻塞风险，尚未用 ROS 运行复现。不能用原型中的持续动画证明其已解决。

建议把静态路径任务的生命周期与 SCAN 滚动轨迹的新鲜度分开，并明确何时接受、激活、停止、作废轨迹。不要直接对所有来源关闭超时，也不要无限重发 SCAN 初始路径。

依据：src/go2w_nav_controller/src/trajectory_adapter_node.cpp 的 onPath；
src/go2w_nav_controller/src/trajectory_controller_node.cpp 的 Trajectory freshness；
src/go2w_nav_controller/config/controller.yaml；
src/jie_3d_nav/octo_planner/src/jie_path_node.cpp 的定时任务和 publishPath。

### 3. 当前没有真实暂停/恢复或执行回执协议

HTTP 仅有 nav_execute/nav_stop，没有 pause/resume。统一控制器也未订阅 /start_navigation、/stop_navigation；当前实际运动门控依赖定位和桥使能。

nav_stop 不会清除服务端 navigation.path。原型因此强制重新规划，不能保证复用旧轨迹的时间基准仍有效。

POST 返回 ok 仅表示进入服务端命令队列。实际接入还需结合桥状态、定位时效、controller.mode/reason 判断是否运行；现有 controller 状态没有命令关联标识和接收时间，需补齐或在联调中明确回执策略。

### 4. 地图/点位管理接口尚未完整

keep 不使用 name 参数；没有点位 CRUD 或地图项目重命名动作。process 完成后没有像 level/package 一样设置 state.result，新输出文件需从 files 的变化中识别；建议统一返回任务 ID、产物路径及明确错误状态。

### 5. 高德室外链路尚未实现

当前 HTTP action 没有 GPS 接入、高德算路或室外任务入口。不能仅在前端增加室外按钮就认为已有对应能力。需另行接入定位融合、坐标转换、全局路线和通行性审核。

### 6. 接入时必须恢复后台任务状态

页面首次打开或刷新后，应先读取 /api/status，恢复 pending、processing、localizing 等已有任务，不能把静态演示的初始空闲状态直接用于真实服务。后端启动时还会恢复未保留的 pending 地图。

另外，workbench_auto_authorized 在服务端维护，页面关闭不等于自主导航授权自动取消。实际产品需要明确“任务继续后台运行”还是“客户端失联停车”，并提供对应状态恢复或授权超时策略；当前原型不证明任何一种行为已实现。

## 本次验证证据与边界

- 静态解析后端，得到 18 个已实现的 action；浏览器模拟请求的动作名全部属于该集合。
- 浏览器验证了默认未定位、人工确认门控、准备服务、规划、确认执行、停止后重规划、切换地图/场景结束定位。
- 验证了默认定位方式禁用初始点位、手动方式产生 initialpose、准备期间锁定避障方式。
- 验证了建图保留/放弃、文件交接、候选确认、参数范围、停止运动不丢弃录制进度。
- 注入 nav_goal 失败，页面不展示可执行路径，也不产生 nav_execute 事件。
- 1440、1024、768、390、320 宽度通过页面布局检查，无横向溢出、重复 ID 或无名称按钮；浏览器无脚本错误。
- JavaScript 语法与 git diff --check 通过。
- scripts/test_prototype_api_contract.py 提供 10 项针对真实 Workbench 的无硬件接口用例。该测试执行调用被拒绝，尚未运行，不能计入通过项。
- 未构建 ROS 包，未验证真实 API 轮询、点云渲染、SDK 桥、控制器运行或实机停车。

原型验证通过只说明其演示状态与已检查的接口约束更一致；正式接入前需优先解决上述后端阻塞项。
