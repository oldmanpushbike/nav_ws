# 00 · 项目总览与索引

> 本目录是 Go2-W 导航项目的**分册文档**。每册独立，按需查阅。

---

## 分册索引

| 文件 | 内容 | 何时看 |
|---|---|---|
| [01-architecture.md](01-architecture.md) | 系统架构、数据流、文件地图 | 想理解整体设计 |
| [02-hardware-network.md](02-hardware-network.md) | 硬件、网络、IP 配置 | 现场调试前 |
| [03-mapping.md](03-mapping.md) | 建图、预处理、找平、bundle | 重新建图时 |
| [04-localization.md](04-localization.md) | 定位原理、漂移原因、可恢复机制 | 定位出问题时 |
| [05-traversability.md](05-traversability.md) | 通行层、禁行层、代价场 | 地图不通/误判时 |
| [06-control.md](06-control.md) | 控制器、纯追踪、蓝球、平滑 | 行走不贴合路线时 |
| [07-scan-planner.md](07-scan-planner.md) | SCAN 移植、编译、接口、决策 | 做实时避障时 |
| [08-web-interfaces.md](08-web-interfaces.md) | 8090/8081/9090 三个界面 | 改界面或手机访问 |
| [09-operations.md](09-operations.md) | 启动、编译、编辑命令 | 日常操作 |
| [10-issues-log.md](10-issues-log.md) | 问题与解决过程记录 | 遇到类似问题时 |
| [11-roadmap.md](11-roadmap.md) | 已完成、进行中、计划中 | 规划下一步 |
| [12-scan-integration.md](12-scan-integration.md) | SCAN 接入实施记录与测试结果 | 部署/调试 SCAN |
| [13-open3d-localization.md](13-open3d-localization.md) | Open3D C++ 定位引擎与重建步骤 | 部署/重建定位 |
| [14-unified-web-redesign.md](14-unified-web-redesign.md) | 统一 Web 工作台重构计划（三场景） | 规划/确认需求 |
| [15-unified-controller.md](15-unified-controller.md) | 统一轨迹控制器（三场景共用） | 调试控制/换控制器 |

---

## 一句话现状

**基础导航已跑通；SCAN 实时避障链路已打通并离线验证，未上实机；跨楼层定位未解决。**

---

## 当前关键状态

| 项 | 状态 |
|---|---|
| 建图 | ✅ 可用（有漂移风险） |
| 定位 | ⚠️ Open3D C++ 多尺度 ICP（单层可用，楼梯必飘） |
| 全局规划 | ✅ 高度图模型 |
| 路径跟踪 | ✅ 纯追踪 + 蓝球插值 |
| 实时避障 | 🟡 **SCAN 链路已通，待实机** |
| 跨楼层 | 🔴 未支持 |
| 手机访问 | ✅ 可用 |

---

## 端口分配

| 端口 | 服务 | 性质 |
|---|---|---|
| 8080 | KPanel（原有） | **不动** |
| 8090 | 建图工作台 | 可开放手机 |
| 8081 | 导航网页 | 可开放手机 |
| 9090 | rosbridge | **无认证，仅可信网络** |
| 74 | Qt 地图编辑（ROS domain） | 本机 |
| 71 | 地图打包（ROS domain） | 本机 |
| 30 | 实时导航（ROS domain） | 本机 |

---

## 快速开始

```bash
cd /home/pc/go2w_nav_ws

# 1. 启动工作台
bash scripts/start_workbench.sh

# 2. 浏览器打开
#    电脑：http://127.0.0.1:8090/
#    手机：http://10.158.105.217:8090/

# 3. 工作台内依次：
#    ③ 地面确认 → ⑤ 生成地图包 → ④ 启动定位 → ⑥ 启动导航
```

详细命令见 [09-operations.md](09-operations.md)。

---

## 文档维护约定

- **每次重大改动后更新对应分册**，不堆在总览里
- 问题与解决过程记入 [10-issues-log.md](10-issues-log.md)，标注日期
- 决策变更记入对应分册的"决策记录"小节
- 不确定的内容明确标注"未验证"，不要写成结论
