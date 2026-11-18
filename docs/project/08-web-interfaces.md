# 08 · Web 界面

## 三个界面

| 端口 | 名称 | 用途 | 手机可访问 |
|---|---|---|---|
| **8090** | 建图工作台 | 建图/定位/打包/导航管理/服务监测 | ✅ |
| **8081** | 导航网页 | 地图/选点/摇杆/授权/限速 | ✅ |
| **9090** | rosbridge | WebSocket ↔ ROS 桥 | — |
| 8080 | KPanel（原有） | **不动** | — |

---

## 8090 建图工作台

### 功能分区

| 区 | 功能 |
|---|---|
| ① | 建图控制（开始/结束） |
| ② | PCD 预处理（下采样、滤波） |
| ③ | 地面识别与找平 |
| ④ | 定位验证（启动定位、选位姿、提交初始位姿） |
| ⑤ | 地图包生成与规划层预览 |
| ⑥ | 实机导航（启动导航、选目标、执行、手动授权） |
| — | 服务监测、进程日志、3D 视口 |

### 关键操作

**启动导航**（⑥ 区）：

```
启动配套导航软件
    ↓
同时启动：规划器 + 控制器 + 8081 网页 + rosbridge + 指令桥
    ↓
桥默认禁用（start_enabled=false）
```

**默认参数**：

```python
radius = 0.25
web_bind = 0.0.0.0
rosbridge_bind = 0.0.0.0
```

### 全屏

3D 视口工具条有「全屏」按钮：

- 标准浏览器 → 原生全屏（`requestFullscreen`）
- iOS Safari → 降级为隐藏侧栏铺满窗口

### 服务监测面板

显示：

- 各进程（livox/fastlio/localization/fusion/navigation/cmd_bridge）运行状态
- 端口监听（8081/8090/9090）
- 定位有效性

### 一键操作

| 按钮 | 行为 |
|---|---|
| 一键关闭导航软件 | 停路径 + 零速 + 关 navigation launch + 关桥（保留定位链） |
| 停止所有服务 | 全部停止（雷达/LIO/定位/导航/桥） |

---

## 8081 导航网页

### 布局

```
┌─ 左上：地图 3D 视图 ────────────────┐
│  机器人模型 / 实时扫描 / 路径       │
│  可通行(绿) / 禁行(红) / 代价(紫)   │
└─────────────────────────────────────┘

┌─ 左下：操作面板 ────────────────────┐
│  [导航目标] [起始点] [目标点]        │
│  检查路径 / 打开执行确认              │
│  停止导航并禁用桥                     │
│                                       │
│  导航速度上限                         │
│    线速度 [====] 0.35 m/s            │
│    角速度 [====] 0.60 rad/s          │
│  [应用导航速度]                       │
│                                       │
│  碰撞半径 [==] 0.25 m                │
│  [应用碰撞半径]                       │
│                                       │
│  手动控制（摇杆）                     │
│  原地旋转 [======]                    │
│                                       │
│  [确认授权运动] [停止并禁用]          │
└─────────────────────────────────────┘
```

### 选点模式

| 按钮 | 行为 |
|---|---|
| **导航目标** | 从实时 TF 取起点，选目标后规划（推荐） |
| 起始点 | 手工指定规划起点（离线测试用） |
| 目标点 | 手工指定目标（离线测试用） |

### 执行确认

规划后弹窗：

- **开始导航** → 发 `/start_navigation=true`
- **只显示路线** → 不执行

**注意**：如果没有弹窗，检查「检查路径 / 打开执行确认」按钮是否可用。

### 运动授权

```
[确认授权运动]
    ↓ 二次确认
发 /go2w_cmd_enable=true + /go2w_control_heartbeat（400ms 保活）
    ↓
桥收到保活，2s 内有效
    ↓
页面切后台/关闭/断连 → 停止保活 → 桥 2s 后自动禁用
```

**授权状态显示**：读取 `/go2w_cmd_enabled`（桥的真实状态）。

### 速度与半径调节

通过 rosapi 修改规划器/控制器参数：

```javascript
// 限速 → 话题
speedLimitTopic.publish({ data: [linear, angular] });   // /nav_speed_limit

// 碰撞半径 → 服务
setParam.callService({
    name: '/jie_path_node/robot_radius',
    value: '0.35',
});   // 触发规划器重算三层 + 重新规划
```

### 蓝球与路径显示

| 元素 | 来源 |
|---|---|
| 青色路径线 | `/planned_path` |
| 蓝球 | `/tracking_point_marker` |
| 机器人模型 | TF `map→camera_init→body` |
| 粉色扫描 | `/cur_scan_in_map` |

---

## 9090 rosbridge

### 作用

Web 页面通过 WebSocket 与 ROS 通信。

### 安全问题（重要）

**9090 无任何认证**，任何能连上的人可以：

- 发布 `/cmd_vel`
- 发布 `/go2w_cmd_enable`
- 修改任意参数
- 调用任意服务

**只能用于可信网络。** 不要暴露公网，不要在公共 Wi-Fi 开放。

### 大消息分片

OctoMap 点云会分片发送（>1 MB）。前端用 `rosbridge_decoder.js` 重组：

```javascript
ros = new ROSLIB.Ros({
    url,
    transportOptions: { decoder: createRosbridgeDecoder() }
});
```

**历史问题**：不加解码器时，大地图消息会丢失，导致地图显示空白。

---

## 手机访问配置

### 启动

```bash
cd /home/pc/go2w_nav_ws
bash scripts/start_workbench.sh
```

**默认绑定 `0.0.0.0`**，启动时打印：

```
[workbench] 导航网页/rosbridge 绑定: 0.0.0.0
[workbench] 本机可用地址: 10.158.105.217 172.18.0.1 ...
[workbench] 建图/定位工作台: http://<上列地址>:8090/
[workbench] 手机请访问 http://<上列地址>:8081/
```

### 访问

| 服务 | 手机地址 |
|---|---|
| 工作台 | `http://10.158.105.217:8090/` |
| 导航网页 | `http://10.158.105.217:8081/` |
| rosbridge | `ws://10.158.105.217:9090` |

### 更安全的绑定

```bash
# 只绑 Wi-Fi 地址，不放行其他网卡
GO2W_WORKBENCH_BIND=10.158.105.217 \
GO2W_WEB_BIND=10.158.105.217 \
bash scripts/start_workbench.sh
```

---

## 历史问题与修复

### 问题 1：手机打不开，显示 "仅允许 localhost"

**原因**：Host 白名单硬编码：

```python
def local_host(self):
    return host in ('localhost', '127.0.0.1')   # 手机 Host 是 IP，被拒
```

**修复**：按 `--bind` 动态生成白名单：

```python
@staticmethod
def build_allowed_hosts(bind_addr):
    hosts = {'localhost', '127.0.0.1', '::1'}
    if bind_addr in ('0.0.0.0', '::', ''):
        hosts.update(_local_ipv4_addresses())   # 放行本机所有地址
    else:
        hosts.add(bind_addr)
    return hosts
```

### 问题 2：手机报 501 Unsupported method

**原因**：`Handler` 只实现了 `do_GET`/`do_POST`，手机浏览器发 HEAD/OPTIONS。

**修复**：补 `do_HEAD`（返回 Content-Length）和 `do_OPTIONS`（返回 204 + CORS 头）。

**踩坑**：修这个时我的脚本把 `class Handler` 声明插到了后面，导致所有方法变成函数内的局部定义。诊断方法：

```python
print(hasattr(Handler, 'do_GET'))   # False 说明类结构坏了
```

### 问题 3：跳转导航网页跳到 localhost

**原因**：链接硬编码 `<a href="http://127.0.0.1:8081">`，手机点了会跳到自己。

**修复**：按当前 hostname 动态生成：

```javascript
const host = window.location.hostname;
navLink.href = `${proto}://${host}:8081/`;
```

### 问题 4：端口被占用，Python 抛 traceback

**原因**：上次测试的进程残留，占着 8090。

**修复**：启动脚本加端口检查：

```bash
if ss -ltn | awk -v p=":$WB_PORT" '$4 ~ p"$"' | grep -q .; then
    echo "✖ 端口 $WB_PORT 已被占用：" >&2
    ss -ltnp | grep ":$WB_PORT" >&2
    echo "  请先执行：pkill -f workbench_server.py" >&2
    exit 1
fi
```

### 问题 5：大地图消息丢失，地图空白

**原因**：rosbridge 分片传输（>1 MB 拆成多段），`roslib.min.js` 不重组。

**修复**：`rosbridge_decoder.js` 处理分片：

```javascript
export function createRosbridgeDecoder() {
    // 支持乱序、去重、30s 过期
    // 限制：最多 16 个未完成消息 / 4096 段 / 64 MiB
}
```

---

## 前端文件结构

### 工作台

```
web/workbench/
├── index.html          # 单页，分区布局
├── main.js             # 3D 渲染、API 调用、服务监测
└── style.css           # 左栏独立滚动、全屏样式
```

### 导航网页

```
src/jie_3d_nav/jie_octomap/web/
├── index.html
├── main.js                      # 3D 渲染、选点、摇杆
├── styles.css
├── rosbridge_decoder.js         # 大消息分片重组
├── control_authorization.js     # 运动授权模块
└── vendor/
    ├── roslib.min.js
    ├── three.module.js
    └── jsm/controls/OrbitControls.js
```

---

## 前端 API（工作台）

| 接口 | 方法 | 用途 |
|---|---|---|
| `/api/status` | GET | 全量状态（mode/processes/logs/telemetry/localization/services） |
| `/api/layers?file=` | GET | 读取规划层 |
| `/api/cloud` | GET | 实时点云 |
| `/api/preview?file=` | GET | 静态预览 |
| `/api/ground?file=` | GET | 地面候选 |
| `/api/action` | POST | 所有操作（见下） |

**action 列表**：

```text
start          开始建图
finish         结束建图
keep/discard   保存/丢弃
package        生成 bundle
level          找平
localize       启动定位
initialpose    提交初始位姿
stop_localization  停止定位
start_nav      启动导航
nav_goal       规划目标
nav_execute    执行导航
nav_stop       停止（零速）
manual_enable  手动授权
manual_keepalive  保活
shutdown_navigation  一键关闭导航
kill_all_services    停止所有服务
```
