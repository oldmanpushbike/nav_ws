# 本地建图工作台（第一版）

## 启动

```bash
cd ~/go2w_nav_ws
bash scripts/start_workbench.sh
```

浏览器打开 **http://127.0.0.1:8090**。只监听本机，默认 ROS_DOMAIN_ID=30。
当前机器使用 `/opt/ros/jazzy`，不要求旧启动脚本中的 Conda。

只检查页面而不操作硬件/地图：

```bash
bash scripts/start_workbench.sh --no-ros
```

## 已实现

1. 启动 Livox 和 FAST-LIO；不启动 controller 或机器人 SDK 桥。
2. 订阅 `/cloud_registered`，每帧最多采样 6000 点，网页累积最多 120000 点。订阅 `/Odometry` 显示轨迹、机体坐标轴、位姿和线速度；显示点云预览更新率及数据是否中断。静态 PCD 支持最多 10 万点的高度着色预览与 XYZ 范围统计。网格仅为参考，不代表识别出的地面。
3. 结束建图时给 FAST-LIO 发 SIGINT，等待正常退出（最多 90 秒），不强杀。
4. 验证本次生成的 `src/FAST_LIO_ROS2/PCD/scans.pcd` 并复制到临时归档。
5. 用户选择保存到 `maps/fastlio_时间戳/scans.pcd`，或丢弃临时归档。
6. 浏览 maps 下的 PCD，使用 jie_3d_nav 自带的统计滤波实现，再做体素下采样，输出独立 prepared 目录。
7. 查看进程退出码、日志、点云坐标系和点数。

建图会开启 FAST-LIO 全量点云缓存，长时间采集可能耗尽内存。首轮应短时间采集并检查保存结果。
点云显示为扫描采样预览，不是完整地图。超过 2 秒没收到点云应检查雷达和日志；进程存在不等于数据正常。
建图前先关闭手动启动的 FAST-LIO / Livox。当前仅检查已知进程名称，不替代完整 ROS 图检查。

## 文件与恢复

- 参数副本：`maps/.workbench/mapping.yaml`，不修改源配置。
- 日志：`maps/.workbench/logs/`。
- 待确认地图：`maps/.workbench/pending/时间戳/scans.pcd`。
- 重启工作台后会重新发现待确认归档，逐一保存或丢弃。
- 原生 FAST-LIO 输出仍保留在 PCD/scans.pcd，下次建图可能覆盖它；“丢弃”仅移除临时归档，不删除原生输出。
- 预处理输出：`maps/prepared_时间戳/localization.pcd` 和 `processing.json`。
- 不覆盖 `maps/localization/big_localization_raw.pcd`。

## 地面、定位及配套地图包

地面候选由 RANSAC 提议，绿色显示供人工确认。确认后整图刚体旋转并将参考地面设为 Z=0，另存 leveled 目录及变换记录。不要把桌面/天花板当作地面。

定位验证仅启动 Livox、FAST-LIO 和 ICP 定位节点，不启动运动；选初始 XY/朝向并确认机体 Z，观察粉色扫描与地图对齐。ICP fitness 不是正确定位的概率。

第五区域的“生成配套地图包”调用项目的 `pcd_to_octomap_node`、`jie_path_node` 和 `map_package_manager/save_package`。独立 domain 71（实时 domain 为 71 时改用 72），不会与默认 domain 30 的机器人话题互通。输出：

```text
maps/bundle_时间戳/
  localization.pcd           # 与导航坐标相同的定位图副本
  map.bt                     # 原生 binary OctoMap
  bundle.json                # 配套关系、PCD SHA256、参数和待检查状态
  source_processing.json     # 若输入有处理记录则保留
  occupied_preview.npz
  navigation/
    octomap_msg.npz
    layers.npz               # 可通行、预禁行、风险层
    meta.yaml
  *.log
```

生成后选择该目录中的 localization.pcd，点击“预览配套规划层”，切换占据/可通行/预禁行/风险显示。点层最多采样显示 5 万点。

默认分辨率 0.3m、近似半径 0.55m 仅是示例参数，必须按实测机器人尺寸和环境审核。为避免丢掉细障碍，转换保留所有有效占据体素（每体素至少一点，不删除小连通簇）。PCD 不含完整激光射线，不能证明未知空间空闲；现有规划器半径近似不是完整车体碰撞模型。地图包状态始终是 generated_requires_review，不代表可安全运动。

## 尚未完成（不能视为导航闭环）

- 完整车体尺寸、路径段和转向的碰撞验证。
- 定位可靠性与失效停车联锁。
- 网页加载成对地图包并启动完整导航栈，以及单独运动使能。

原先的临时 `scripts/process_map_nuc.py` 和 `scripts/pcd_to_octomap.py` 已删除。网页处理复用 `jie_octomap.pcd_processing`，与项目自带导入 GUI 的统计/半径滤波保持一致。
现有 `pcd_to_octomap_node` 保留项目体素统计/连通簇逻辑，读取库改为 PCL，不再依赖 Open3D C++。已通过 `colcon build --packages-select jie_octomap` 编译。
当前预处理保留原坐标，不自动减高度或旋转，避免未经确认的地图变换造成定位/规划坐标不一致。

## 测试

```bash
python3 scripts/test_workbench.py
python3 scripts/test_workbench_ground.py
node --check web/workbench/main.js
```

测试只覆盖路径限制、待确认地图保存/丢弃、测试模式与 HTTP 安全检查，不验证实机建图或导航。
