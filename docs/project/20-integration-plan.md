# 20 · 接入实施计划

> 目标：把 `web/workbench-next/` 原型接上真实后端，并补齐原型里尚无后端支撑的功能
> （命名点位、项目目录）。
>
> 原则：接口分层、职责单一、不耦合；不确定的先问。
>
> **旧工作台 `web/workbench/` + `scripts/workbench_server.py` 保留不动**，
> 新后端独立运行在不同端口，验证通过后再切换。

---

## 一、现状盘点

### 已有后端（`scripts/workbench_server.py`，960 行，单文件）

| 类别 | 内容 |
|---|---|
| GET | `/api/status` `/api/layers` `/api/ground` `/api/preview` |
| POST 动作（20 个）| `start` `finish` `keep` `discard` `process` `level` `package` `localize` `stop_localization` `initialpose` `start_nav` `nav_goal` `nav_execute` `nav_stop` `nav_height` `nav_web` `manual_enable` `manual_keepalive` `shutdown_navigation` `kill_all_services` |
| ROS 订阅 | `/cloud_registered` `/Odometry` `/workbench/localization_status` `/controller/status` `/planned_path` `TF` |
| 进程管理 | `process_manager.py`（已重构，按进程组）|

**问题**：所有逻辑挤在一个 960 行文件里，`Workbench.action()` 是一个巨大的 if/elif 链。

### 原型期望但后端没有的

| 功能 | 原型位置 | 后端现状 |
|---|---|---|
| **命名点位** | 定位启动下拉、精化按钮 | ❌ 完全没有 |
| **地图项目目录** | 项目下拉、阶段显示 | ❌ 仍是平铺 `bundle_*` |
| **交付确认（keep/discard）** | 建图结束流程 | ⚠️ 有，但无自定义名 |
| **地面候选选择** | 候选列表 | ⚠️ 有 `/api/ground`，无 candidate 选择传递 |
| **路径就绪状态** | 执行前置 | ⚠️ `/planned_path` 有，但 status 未暴露 |

---

## 二、目标架构

### 分层

```text
web/workbench-next/            前端（纯静态，直连 HTTP/rosbridge）
        │  HTTP JSON
        ▼
workbench/api/                 路由层：只做参数校验 + 分派，不含业务
        │
        ├── workbench/tasks/   任务层：建图 / 定位 / 导航 生命周期
        ├── workbench/maps/    地图层：项目目录、阶段、PCD 处理
        ├── workbench/poses/   点位层：命名点位的读写与精化
        └── workbench/runtime/ 运行时：ROS 桥、进程管理
                │
                ▼
        scripts/process_manager.py   （复用，不改）
```

### 为什么这样分

| 层 | 只关心 | 不关心 |
|---|---|---|
| `api/` | 路由、参数、HTTP 状态码 | 业务规则 |
| `tasks/` | 任务状态机 | 文件放哪、ROS 怎么发 |
| `maps/` | 目录结构、PCD 处理 | 谁调用 |
| `poses/` | 点位数据 | 定位怎么跑 |
| `runtime/` | ROS/进程 | 业务语义 |

**好处**：加一个新动作 = 加一个 handler + 在 tasks 里加一个方法，不碰其它层。

---

## 三、模块清单

### 3.1 `workbench/maps/project.py` — 项目目录

```python
@dataclass(frozen=True)
class Project:
    root: Path                    # maps/2026-05-10_门厅
    name: str
    created: str
    stage: str                    # raw | prepared | leveled | bundle
    stages: dict                  # 各阶段详情

    # 阶段目录（唯一约定，其它模块不硬编码路径）
    @property
    def raw_dir(self)      -> Path: return self.root / "01_raw"
    @property
    def prepared_dir(self) -> Path: return self.root / "02_prepared"
    @property
    def leveled_dir(self)  -> Path: return self.root / "03_leveled"
    @property
    def bundle_dir(self)   -> Path: return self.root / "04_bundle"
    @property
    def poses_file(self)   -> Path: return self.bundle_dir / "poses.json"

    def save(self) -> None: ...
```

```python
class ProjectStore:
    """扫描 maps/ 下的项目。兼容旧的平铺目录（只读）。"""

    def list(self) -> list[Project_summary]      # 新格式 + 旧格式
    def create(self, name: str) -> Project       # 建目录 + project.json
    def load(self, name: str) -> Project
    def unique_name(self, name: str) -> str      # 重名加 _2
```

**兼容策略**：

- 有 `project.json` → 新项目，可读写
- 匹配 `bundle_*` / `leveled_*` / `prepared_*` / `fastlio_*` → 旧地图包，**只读**
- 其它目录 → 忽略

### 3.2 `workbench/poses/store.py` — 命名点位

```python
@dataclass
class NamedPose:
    id: str          # 稳定标识（slug）
    name: str        # 显示名
    x: float
    y: float
    z: float
    yaw: float
    roll: float = 0.0
    pitch: float = 0.0
    source: str = "manual"   # manual | refined | collected
    fitness: float | None = None
    created: str = ""
    notes: str = ""
```

```python
class PoseStore:
    """点位绑在项目上，读 04_bundle/poses.json。"""

    def __init__(self, project: Project)
    def list(self) -> list[NamedPose]
    def add(self, pose: NamedPose) -> NamedPose
    def update(self, pose_id: str, **fields) -> NamedPose
    def remove(self, pose_id: str) -> None
    def verify_map(self) -> bool     # sha256 与 bundle.json 比对
```

**校验**：`map_sha256` 不一致 → 读时标记 `stale: true`，前端提示需重新标定。

### 3.3 `workbench/tasks/` — 任务层

```python
class TaskContext:               # 所有任务共享的运行时句柄
    projects: ProjectStore
    poses: PoseStore | None
    runtime: Runtime             # 进程 + ROS
    clock: Callable
    emit: Callable[[str, dict]]  # 事件推送（可选）
```

| 模块 | 职责 | 关键方法 |
|---|---|---|
| `mapping.py` | 建图录制 | `start()` `finish(name)` `keep()` `discard()` |
| `preprocess.py` | PCD 处理 | `process(voxel)` `propose_ground()` `level(candidate)` `package(resolution, radius)` |
| `localize.py` | 定位 | `start(project, pose_id\|manual, backend)` `refine(pose_id)` `stop()` |
| `navigate.py` | 导航 | `start(project, controller)` `set_goal(x,y,z,yaw)` `execute()` `stop()` |

**每个方法统一返回**：

```python
@dataclass
class TaskResult:
    ok: bool
    message: str = ""
    data: dict = field(default_factory=dict)
```

### 3.4 `workbench/runtime/` — 运行时

```python
class Runtime:
    """封装 ROS 与进程，业务层不直接碰 subprocess。"""

    def spawn(self, name, args, ports=()) -> None
    def stop(self, *names) -> list[str]      # 返回未释放的端口
    def status(self) -> dict                 # 进程 + 端口 + 遥测
    def publish(self, topic, msg_type, payload) -> None
    def subscribe(self, topic, callback) -> None
```

内部复用 `scripts/process_manager.py`（已重构，11 项测试通过）。

### 3.5 `workbench/api/` — 路由

```python
ROUTES = {
    ("GET",  "/api/status"):        status_handler,
    ("GET",  "/api/projects"):      projects_list,
    ("GET",  "/api/projects/<name>"): project_detail,
    ("GET",  "/api/poses"):         poses_list,      # ?project=xxx
    ("GET",  "/api/preview"):       preview,
    ("GET",  "/api/ground"):        ground_propose,
    ("GET",  "/api/layers"):        layers,
    ("POST", "/api/action"):        action_dispatch, # 保持单一入口，兼容前端
}
```

**`/api/action` 保持为唯一写入口**，内部按 `action` 名分派到 tasks。
理由：前端原型已经是这个结构，不引入无谓改动。

新增 action：

| action | 参数 | 归属 |
|---|---|---|
| `project_create` | `name` | maps |
| `finish` | `name`（**新增**）| mapping |
| `pose_add` | `project, name, x, y, z, yaw, ...` | poses |
| `pose_update` | `project, id, **fields` | poses |
| `pose_remove` | `project, id` | poses |
| `pose_refine` | `project, id` | localize |
| `localize` | **新增** `pose_id` | localize |

---

## 四、对现有代码的改动

### 不改

| 文件 | 原因 |
|---|---|
| `scripts/workbench_server.py` | **原样保留**，旧工作台继续可用 |
| `scripts/process_manager.py` | 直接复用 |
| `scripts/workbench_ground.py` | 直接复用 |
| `scripts/workbench_package.py` | 直接复用 |
| `scripts/workbench_navigation.launch.py` | 直接复用 |
| `web/workbench/` | 旧前端保留 |

### 新增

```text
workbench/
├── __init__.py
├── api/
│   ├── __init__.py
│   ├── server.py          # HTTP 服务 + 路由表
│   └── handlers.py        # 各端点实现
├── tasks/
│   ├── __init__.py
│   ├── base.py            # TaskResult, TaskContext
│   ├── mapping.py
│   ├── preprocess.py
│   ├── localize.py
│   └── navigate.py
├── maps/
│   ├── __init__.py
│   └── project.py
├── poses/
│   ├── __init__.py
│   └── store.py
├── runtime/
│   ├── __init__.py
│   ├── process.py         # 包装 process_manager
│   └── ros.py             # ROS 订阅/发布
└── main.py                # 入口：python -m workbench.main
```

**规模预估**：约 1800 行（含测试），分 6 个独立模块，单文件最大 300 行。

### 测试

```text
tests/workbench/
├── test_project.py         # 项目目录：创建、重名、旧格式兼容
├── test_poses.py           # 点位：增删改、sha256 校验、stale 标记
├── test_tasks_mapping.py   # 建图状态机（mock Runtime）
├── test_tasks_localize.py  # 定位（mock ROS）
├── test_api_routes.py      # 路由：参数校验、错误码
└── test_e2e_offline.py     # 全流程，不启动 ROS
```

**要求**：所有测试用 mock，**不启动 ROS、不连机器人**。

---

## 五、实施顺序

| 阶段 | 内容 | 可独立验证 | 依赖 |
|---|---|---|---|
| **1** | `maps/project.py` + 测试 | ✅ `pytest test_project.py` | 无 |
| **2** | `poses/store.py` + 测试 | ✅ `pytest test_poses.py` | 1 |
| **3** | `runtime/` + `tasks/base.py` | ✅ 单测 | 无 |
| **4** | `api/server.py` + 路由（先只读端点） | ✅ curl 验证 | 1,3 |
| **5** | `tasks/preprocess.py`（建图后半段） | ✅ 用现有 PCD 验证 | 1,3,4 |
| **6** | `tasks/mapping.py` + `localize.py` | ✅ mock 验证 | 3,4 |
| **7** | `tasks/navigate.py` | ✅ mock 验证 | 3,4 |
| **8** | 前端接线（逐场景切换） | ✅ 浏览器验证 | 4-7 |
| **9** | 端到端（真机，按 `17` 的 8 阶段） | — | 全部 |

**每阶段结束都可运行，不留半成品。**

---

## 六、已确认的决策（2026-11-30）

| 决策 | 结论 |
|---|---|
| ① 新后端端口 | **8091**（旧版 8090，可同时运行）|
| ② ROS 订阅代码 | **新写一份**在 `runtime/ros.py`，旧文件不动 |
| ③ `finish` 加 name | **可选参数**，不传保持旧行为 |
| ④ 点位坐标 | **完整 6DoF**，手标可留空，ICP 精化后补全 |
| ⑤ 旧地图包 | **显示在列表**，可用于导航，不可继续处理 |

## 六-附：原决策记录

### ① 新后端端口

旧工作台 8090，新后端建议 **8091**（避免冲突，可同时运行对比）。

### ② 新后端是否复用旧后端的 ROS 订阅代码？

旧 `workbench_server.py` 里有一段 ROS 订阅（`ros_cloud`、`nav_commands` 等，约 200 行）。

- **方案 A**：抽出来共用（改旧文件）
- **方案 B**：新写一份在 `runtime/ros.py`（旧文件不动）

**我倾向 B** —— 你说旧工作台先放着别删，那就不改它。代价是有约 200 行重复，但两者独立、互不影响。

### ③ 建图的 `finish` 要加 `name` 参数

现在的 `finish` 不接受名字，归档是自动时间戳。新流程要在结束时命名。

**兼容做法**：`finish` 可选传 `name`；不传则保持旧行为（自动命名）。

### ④ 命名点位的坐标语义

`16-named-poses.md` 里我写的是 `map` 系完整 6DoF。

但原型里只要 `x, y, yaw`。**z 和 roll/pitch 怎么来？**

- **方案 A**：只存 `x, y, yaw`，z 由后端按「地面高度 + 固定机体高度」算
- **方案 B**：存完整 6DoF，精化时由 ICP 结果填充

**我倾向 B** —— 精化后能拿到完整位姿，直接存更准确。手标时 z 可先留空，精化后补。

### ⑤ 旧地图包在项目下拉里怎么显示

`bundle_20261113_161758` 这类旧目录：

- **方案 A**：显示在列表里，可用于导航，但不能继续处理（无原始数据）
- **方案 B**：完全隐藏，只在「导入旧地图」模式下可见

**我倾向 A** —— 你现在能用的就是这张图，隐藏了就没法测。

---

## 七、风险与对策

| 风险 | 对策 |
|---|---|
| 新后端 ROS 逻辑与旧版行为不一致 | 阶段 8 前端接线时逐场景对比旧版输出 |
| 项目目录改造破坏现有地图 | 旧目录只读，不迁移、不删除 |
| 点位数据丢失 | `poses.json` 每次写入前备份 `.bak` |
| 任务状态机卡死 | 每个任务有超时，超时自动回 idle 并报错 |

---

## 八、暂不做

| 项 | 原因 |
|---|---|
| TravExplorer 自主建图 | 优先级低，`11-roadmap.md` 后续 |
| Elevator-LIO 替换 | 需先解决当前 LIO 断流问题 |
| 室外导航 | 未开始 |
| 旧工作台删除 | 用户明确要求保留 |
