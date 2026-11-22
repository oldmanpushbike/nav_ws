# 13 · Open3D C++ 定位（open3d_loc）

> 定位后端从 Python 的 `FAST_LIO_LOCALIZATION2` 切换为 C++ 的 Open3D 多尺度 ICP。
> 移植自 [deepglint/FAST_LIO_LOCALIZATION_HUMANOID](https://github.com/deepglint/FAST_LIO_LOCALIZATION_HUMANOID)（Apache-2.0）。

---

## 一、切换后的定位链路

```
Livox MID360
    ↓
FAST-LIO ── /Odometry ──────┐
         └─ /cloud_registered┤
                             ↓
                   [新] open3d_loc_node  (C++)
                             ↓ /map_to_odom
                   transform_fusion（不变）
                             ↓ TF: map → camera_init → body → base_link
```

**关键：`/map_to_odom` 接口与旧 Python 节点一致，下游（transform_fusion、
控制器、网页）完全不用改。**

---

## 二、与原 Python 实现的差异

| 项 | FAST_LIO_LOCALIZATION2 (Python) | open3d_loc (C++) |
|---|---|---|
| ICP 尺度 | 2 级（scale 5 / 1） | **3 级（6 / 4 / 1）** |
| 粗配准 | 无 | **FPFH + RANSAC（可选）** |
| 定位频率 | 0.5 Hz | **1 Hz（可配到 2 Hz）** |
| 卡尔曼平滑 | 无 | **三轴独立一维 KF** |
| 接受门限 | 单一 0.8 | **初始化 0.6 / 稳定后 0.8** |
| 点云上限 | 无 | **source 5 万 / target 20 万** |
| 位姿跳变保护 | 有（0.5 m / 10°） | 有（0.6 m / 12°，可配） |
| 停滞保护 | 有（1s / 5s） | 有（`stale_timeout` 3s + idle 判断） |
| 语言 | Python | **C++（性能高一个量级）** |

### 卡尔曼平滑为什么重要

旧实现每帧直接用 ICP 结果覆盖 `T_map_to_odom`，**ICP 的一点点抖动会原封不动地
传导到 TF**，表现为机器人位置小幅跳动。新实现每个平移轴跑一个独立的一维
卡尔曼滤波器（过程噪声/观测噪声可配），把高频抖动滤掉，只保留真实位移。

---

## 三、包的组成

```
src/open3d_loc_ros2/
├── include/open3d_loc/registration.hpp   配准接口
├── src/
│   ├── registration.cpp                  FPFH / 多尺度 ICP / overlap 评估 / 预处理
│   └── open3d_loc_node.cpp               ROS 2 节点（订阅、KF、发布）
├── config/open3d_loc.yaml                默认参数
├── launch/open3d_loc.launch.py           独立启动
└── CMakeLists.txt
```

**二进制 38 MB（静态链接 Open3D）**，运行时无外部 Open3D 依赖。

---

## 四、参数

```yaml
# 输入
map_path: ""                    # 离线点云地图（.pcd / .ply），必填
odometry_topic: "/Odometry"
scan_topic: "/cloud_registered"
map_frame: "map"
odom_frame: "camera_init"

# 配准
voxel_size: 0.3                 # 多尺度 ICP 基础体素
max_points_source: 50000
max_points_target: 200000
loc_period: 1.0                 # 定位周期（秒）

# 接受门限
threshold_fitness_init: 0.6     # 初始化阶段
threshold_fitness: 0.8          # 稳定后

# 安全限制
max_correction_translation: 0.6 # 单帧平移修正上限（米）
max_correction_angle_deg: 12.0  # 单帧旋转修正上限（度）
stale_timeout: 3.0              # 点云/里程计停滞多少秒跳过 ICP

# 初始位姿（map → camera_init）
init_x: 0.0
init_y: 0.0
init_z: 0.0
init_roll: 0.0
init_pitch: 0.0
init_yaw: 0.0

# 一维卡尔曼：[过程噪声, 观测噪声]
kf:
  x: [0.001, 0.002]
  y: [0.001, 0.005]
  z: [0.00001, 0.04]
```

**`init_*` 是当前位姿的初值。** 机器人不在原点时必须填写，否则 ICP 可能收
敛到错误位置（尤其是重复结构场景）。

---

## 五、启动

### 独立启动

```bash
cd /home/pc/go2w_nav_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch open3d_loc open3d_loc.launch.py \
  map_path:=/home/pc/go2w_nav_ws/maps/bundle_XXX/localization.pcd \
  init_x:=3.0 init_z:=0.5
```

### 通过工作台

④ 区选择「定位后端 → Open3D C++ 多尺度 ICP」，然后点「用选中 PCD 启动定位」。

工作台会自动带上 `map_path`（选中的 PCD）和默认参数。

### 回退到 Python 版

工作台 ④ 区选「原 FAST_LIO_LOCALIZATION2（Python）」，或命令行：

```bash
ros2 run open3d_loc ... # 换成
python3 src/FAST_LIO_LOCALIZATION2/fast_lio_localization/global_localization.py \
  --ros-args -p pcd_map_path:=<map.pcd>
```

---

## 六、Open3D 依赖的重建（重要）

**本发行版（Ubuntu 24.04 / Jazzy）没有 Open3D C++ 的 apt 包**，必须从源码编译。
已编译好的静态库放在 `third_party/open3d/`（约 301 MB，**已被 git 忽略**）。

如果该目录丢失，按以下步骤重建：

### 6.1 拉源码

```bash
cd /tmp
git clone --depth 1 --branch v0.18.0 \
  https://ghfast.top/https://github.com/isl-org/Open3D.git Open3D
```

### 6.2 准备 ISPC（否则 CMake 会尝试下载并超时）

```bash
curl -sL -o /tmp/ispc.tar.gz \
  "https://ghfast.top/https://github.com/ispc/ispc/releases/download/v1.16.1/ispc-v1.16.1-linux.tar.gz"
tar -xzf /tmp/ispc.tar.gz -C /tmp
mkdir -p ~/.local/bin
cp /tmp/ispc-v1.16.1-linux/bin/ispc ~/.local/bin/
chmod +x ~/.local/bin/ispc
export PATH="$HOME/.local/bin:$PATH"
```

### 6.3 配置（headless，不要 GUI）

```bash
cd /tmp/Open3D && mkdir -p build && cd build

cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_PYTHON_MODULE=OFF -DBUILD_EXAMPLES=OFF -DBUILD_UNIT_TESTS=OFF \
  -DBUILD_BENCHMARKS=OFF -DBUILD_GUI=OFF -DBUILD_VISUALIZATION=OFF \
  -DUSE_SYSTEM_EIGEN3=ON -DUSE_SYSTEM_PCL=ON -DUSE_SYSTEM_FMT=ON \
  -DUSE_SYSTEM_TBB=ON -DUSE_SYSTEM_JPEG=ON -DUSE_SYSTEM_PNG=ON \
  -DUSE_SYSTEM_JSONCPP=ON -DWITH_OPENMP=ON
```

### 6.4 编译（4 核机器约 40~60 分钟）

```bash
export PATH="$HOME/.local/bin:$PATH"
make -j3
```

**已知问题与处理**：

| 问题 | 处理 |
|---|---|
| ISPC 下载失败 | 6.2 手动准备 |
| `assimp` 报 `-Werror=array-bounds` | `make CXX_FLAGS="-Wno-error"` |
| `ExtractZIP.cpp: unzip.h not found` | `sed -i 's\|^CXX_INCLUDES = \|CXX_INCLUDES = -I/usr/include/minizip \|' cpp/open3d/utility/CMakeFiles/utility.dir/flags.make` 后重跑 |
| `make install` 被 tools 目录的失败挡住 | **不需要 install**，见 6.5 |

### 6.5 组装第三方安装目录

Open3D 的 `make install` 会被 `cpp/tools/` 下的可视化工具卡住，但**核心静态库
已经生成**，手工组装即可：

```bash
PREFIX=/home/pc/go2w_nav_ws/third_party/open3d
rm -rf $PREFIX
mkdir -p $PREFIX/{include,lib/cmake/Open3D}

cp -r /tmp/Open3D/cpp/open3d $PREFIX/include/
cp /tmp/Open3D/build/lib/Release/libOpen3D*.a $PREFIX/lib/
```

然后写 `$PREFIX/lib/cmake/Open3D/Open3DConfig.cmake`：

```cmake
get_filename_component(_O3D_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)

set(Open3D_INCLUDE_DIRS "${_O3D_PREFIX}/include")
set(Open3D_VERSION "0.18.0")
set(Open3D_CONFIG "${CMAKE_CURRENT_LIST_FILE}")

find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)

if(NOT TARGET Open3D::Open3D)
  add_library(Open3D::Open3D STATIC IMPORTED)
  set_target_properties(Open3D::Open3D PROPERTIES
    IMPORTED_LOCATION "${_O3D_PREFIX}/lib/libOpen3D.a"
    INTERFACE_INCLUDE_DIRECTORIES "${_O3D_PREFIX}/include"
    INTERFACE_LINK_LIBRARIES
      "${_O3D_PREFIX}/lib/libOpen3D_3rdparty_rply.a;${_O3D_PREFIX}/lib/libOpen3D_3rdparty_liblzf.a;${_O3D_PREFIX}/lib/libOpen3D_3rdparty_qhullcpp.a;${_O3D_PREFIX}/lib/libOpen3D_3rdparty_qhull_r.a;Threads::Threads;Eigen3::Eigen"
  )
endif()

set(Open3D_LIBRARIES Open3D::Open3D)
set(Open3D_DEFINITIONS "")
set(Open3D_LIBRARY_DIRS "${_O3D_PREFIX}/lib")
```

### 6.6 编译本包

```bash
cd /home/pc/go2w_nav_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon build --packages-select open3d_loc \
  --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
```

`CMakeLists.txt` 默认查找 `third_party/open3d/lib/cmake/Open3D`，可用
`-DOpen3D_DIR=<path>` 覆盖。

---

## 七、验证

### 7.1 离线端到端（无需雷达）

```bash
# 终端 1：启动定位
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=92
ros2 launch open3d_loc open3d_loc.launch.py \
  map_path:=$PWD/maps/bundle_XXX/localization.pcd \
  init_x:=3.0 init_z:=0.5

# 终端 2：模拟 FAST-LIO 输入
export ROS_DOMAIN_ID=92
python3 scripts/test_open3d_loc_e2e.py \
  $PWD/maps/bundle_XXX/localization.pcd
```

**期望输出**：

```
{"accepted":true,"fitness":0.656,"rmse":0.398,
 "transform":[[0.999999,0.001364,-0.000532,3.002409], ...]}
结果: ✅ 定位收敛
```

实测：初值 (3.0, 0, 0.5) 收敛到 3.002 m，**误差 2 mm**，旋转误差 0.1°。

### 7.2 实机检查清单

```text
□ FAST-LIO 正常输出 /Odometry 和 /cloud_registered
□ 工作台选定 bundle 的 localization.pcd
□ 选择 Open3D 后端启动定位
□ 状态栏出现 accepted=true 且 fitness > 0.8
□ 机器人位置标记与实际位置一致
□ 推动机器人，标记跟随
□ 低速行驶，位置不漂
```

---

## 八、已知限制

| 限制 | 说明 |
|---|---|
| **跨楼层仍会漂** | 单平面地图 + 等间距楼梯 → 感知混叠。需 Elevator-LIO |
| **依赖初值** | `init_*` 填错时，重复结构场景可能收敛到错误位置 |
| **首次收敛需要 1~2 帧** | 双阈值机制：首帧用 0.6，稳定后 0.8 |
| **FPFH 默认未启用** | 代码支持，但当前走多尺度 ICP；若要全局重定位需另行接入 |
| **未实机验证** | 目前只有离线端到端验证 |

---

## 九、故障排查

| 现象 | 检查 |
|---|---|
| 启动报 `Open3D C++ not found` | `third_party/open3d` 是否存在，或传 `-DOpen3D_DIR` |
| `accepted` 一直 false | 看 `reason`：`fitness` 太低 → 初值不对或地图与现场不符 |
| `点云/里程计停滞` | FAST-LIO 跳帧，检查 `No point, skip this scan!` |
| 位置缓慢漂移 | 地图质量（建图漂移）或楼梯场景 |
| 位置跳动 | 调大 `kf` 的观测噪声，或减小 `voxel_size` |
