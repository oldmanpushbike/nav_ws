/* Go2-W 工作台前端。
 *
 * 数据来源全部是真实后端与 ROS：
 * - 业务流程走 /api/action（api.js）
 * - 3D 渲染走 map3d.js，数据来自 /cloud_registered 与项目 PCD
 * - 位姿与路径走 rosbridge（rosbridge.js）
 */
import { MapView3D } from "./map3d.js";
import workbenchApi from "./api.js";
import { RosBridge } from "./rosbridge.js";
import { poseToMatrix, multiplyMatrix, transformPoints } from "./geometry.js";

(() => {
  "use strict";
  /**
   * 空元素桩：元素不存在时返回它，让 `el.onclick = ...`、`el.value`
   * 这类访问不会抛错。界面上删掉某个控件后，残留的绑定不应让整页失效。
   */
  function nullElement(selector) {
    return {
      __missing: selector,
      value: "",
      checked: false,
      hidden: true,
      disabled: true,
      textContent: "",
      innerHTML: "",
      className: "",
      dataset: {},
      style: {},
      classList: { add() {}, remove() {}, toggle() {}, contains: () => false },
      setAttribute() {},
      getAttribute() { return null; },
      removeAttribute() {},
      toggleAttribute() {},
      appendChild(c) { return c; },
      append() {},
      insertBefore(n) { return n; },
      remove() {},
      addEventListener() {},
      removeEventListener() {},
      querySelector() { return null; },
      querySelectorAll() { return []; },
      getBoundingClientRect() { return { left: 0, top: 0, width: 0, height: 0 }; },
      checkValidity() { return true; },
      showModal() {},
      close() {},
      focus() {},
      click() {},
    };
  }

  const $ = (s) => document.querySelector(s) || nullElement(s),
    $$ = (s) => [...document.querySelectorAll(s)];
  const visible = (s, on) => {
    const element = document.querySelector(s);
    if (element) element.toggleAttribute("hidden", !on);
  };

  /** 目的地：由点位列表动态生成，不再是写死的三个坐标。 */
  const goals = {};
  const state = {
    scene: "nav",
    goal: "",
    robot: { x: 0, y: 0, z: 0, yaw: 0 },
    route: [],
    distance: 0,
    progress: 0,
    localized: false,
    confirmed: false,
    prepared: false,
    pathReady: false,
    running: false,
    stopped: false,
    busy: false,
    operation: "",
    epoch: 0,
    phase: "idle",
    backend: "open3d",
    controllerMode: "unified",
    picking: false,
    // map ← camera_init 变换（来自 /map_to_odom），用于把扫描叠到地图上
    mapToOdom: null,
    lastScan: null,
    //: 累积的扫描点（建图时逐渐拼出整张地图，像原工作台那样）
    accumulatedScan: [],
    //: 累积点上限，超过就丢最早的部分
    maxAccumulated: 120000,
    frame: 0,
    last: 0,
    view: "cloud",
    stage: 0,
    nameMode: "pose",
    mapName: "一层门厅",
    projectName: "",
    mappingFile: "",
    candidateReady: false,
  };
  let pointer = null,
    toastTimer,
    seed = 4217;
  const random = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  function toast(message) {
    $("#toast").textContent = message;
    visible("#toast", true);
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => visible("#toast", false), 3300);
  }
  function setStatus(message) {
    $("#motion-status").textContent = message;
  }
  // Trace the planned API contract for review/testing; this is not a transport.
  function intent(action, data = {}, method = "POST", path = "/api/action") {
    const detail = { method, path, ...(action ? { action } : {}), ...data };
    document.dispatchEvent(new CustomEvent("prototype:request", { detail }));
  }

  // ── 真实后端调用 ──────────────────────────────────────
  // 两者共用同一套流程约束（等状态、不许跳步），只是数据来源不同。
  /** 读数字输入框；元素不存在时用默认值（设置里的旧控件已移除）。 */
  function inputNumber(selector, fallback) {
    const el = $(selector);
    if (!el) return fallback;
    const value = Number(el.value);
    return Number.isFinite(value) ? value : fallback;
  }

  /** 读 checkbox；元素不存在时用默认值。 */
  function inputChecked(selector, fallback) {
    const el = $(selector);
    return el ? el.checked : fallback;
  }

  const api = workbenchApi;

  //: 结束建图时先用这个名字暂存，用户点「保存地图」时才改成正式名字
  const STATE_TEMP_PROJECT_NAME = "未命名建图";

  function requireApi() {
    return api;
  }

  /** 取当前选中的项目名（后端只认目录名）。 */
  /** 后端项目列表缓存，供选择器与各处查找。 */
  let projectCache = [];
  /** 弹层里选中但尚未加载的项目名。 */
  let pendingProject = "";

  async function refreshProjects() {
    if (!api) return projectCache;
    try {
      const data = await api.projects();
      projectCache = data.projects || [];
    } catch (error) {
      projectCache = [];
      toast("读取地图列表失败：" + error.message);
    }
    return projectCache;
  }

  /** 当前选中的项目。必须由用户显式选择，不做字符串猜测。 */
  async function currentProject() {
    
    if (!projectCache.length) await refreshProjects();
    if (!projectCache.length) throw new Error("没有可用的地图项目");
    const byName = projectCache.find((p) => p.name === state.projectName);
    if (byName) {
      if (!byName.nav_ready && state.scene === "nav") {
        throw new Error(`「${byName.name}」还没有完成打包，不能用于导航`);
      }
      return byName.name;
    }
    // 必须由用户显式选择，不替用户挑第一张图
    throw new Error("请先在「当前地图」里选择并加载一张地图");
  }

  /** 用后端数据渲染地图选择列表。 */
  function renderProjectList() {
    renderMappingProjects();
    const host = $("#project-list");
    if (!host) return;
    host.innerHTML = "";
    if (!projectCache.length) {
      const empty = document.createElement("p");
      empty.className = "empty-hint";
      empty.textContent = "还没有地图项目，请先在「建图」里创建。";
      host.appendChild(empty);
      return;
    }
    projectCache.forEach((project) => {
      const button = document.createElement("button");
      button.dataset.project = project.name;

      const label = document.createElement("span");
      const stageText = {
        raw: "仅录制",
        prepared: "已预处理",
        leveled: "已找平",
        bundle: "可导航",
      }[project.stage] || project.stage;
      label.textContent = `${project.name}`;
      const meta = document.createElement("small");
      meta.textContent =
        (project.legacy ? "旧格式 · " : "") + stageText +
        (project.nav_ready ? "" : "（不能导航）");
      meta.style.cssText = "display:block;font-size:11.5px;color:#86868b;font-weight:400";
      label.appendChild(meta);

      const check = document.createElement("span");
      check.className = "project-check";
      check.textContent = "✓";
      check.hidden = project.name !== state.projectName;

      button.append(label, check);
      button.disabled = !project.nav_ready;
      if (!project.nav_ready) {
        button.title = "该地图还没有完成打包，不能用于导航";
      }
      button.onclick = () => {
        if (state.running || state.busy || [1, 2].includes(state.stage)) {
          return toast("请先结束当前任务。");
        }
        if (!project.nav_ready) return toast("该地图还没有完成打包");
        // 只记录选择，点「加载地图」才真正切换
        pendingProject = project.name;
        $$("#project-list [data-project]").forEach((p) => {
          p.classList.toggle("selected", p === button);
          p.querySelector(".project-check").hidden = p !== button;
        });
        $("#project-load").disabled = false;
      };
      host.appendChild(button);
    });
  }

  /** 轮询 /api/status 直到条件满足或超时。 */
  async function waitFor(predicate, { timeout = 20000, interval = 400 } = {}) {
    const deadline = Date.now() + timeout;
    while (Date.now() < deadline) {
      const snapshot = await requireApi().status();
      if (predicate(snapshot)) return snapshot;
      await new Promise((r) => setTimeout(r, interval));
    }
    throw new Error("等待超时，请检查后端状态");
  }

  /**
   * 统一的后端调用入口。
   * 真实模式下失败会抛出带中文说明的 Error。
   */
  async function call(action, data, message, method, path) {
        setStatus(message || "处理中…");
    const client = requireApi();
    if (!action) return client.request(path);
    switch (action) {
      case "localize":
        return client.startLocalization({
          project: await currentProject(),
          backend: data.backend || data.localization_backend || "open3d",
          poseId: data.pose_id,
          manualPose: data.manual_pose,
        });
      case "initialpose":
        return client.action("initialpose", {
          project: await currentProject(),
          ...data,
        });
      case "start_nav":
        return client.startNav(await currentProject(),
                               data.controller_mode || "unified");
      case "nav_goal":
        if (data && data.pose_id) {
          return client.navGoalPose(await currentProject(), data.pose_id);
        }
        return client.navGoal(data);
      case "nav_execute":
        return client.navExecute();
      case "nav_stop":
        return client.navStop();
      case "finish":
        return client.finishMapping(data.name);
      case "start":
        return client.startMapping();
      case "stop_localization":
        return client.stopLocalization();
      case "process":
        return client.process(await currentProject(), data.voxel);
      case "ground_propose":
        return client.proposeGround(await currentProject());
      case "level":
        return client.level(await currentProject(), data.candidate);
      case "package":
        return client.package(await currentProject(), data.resolution,
                              data.robot_radius);
      case "pose_add":
        return client.addPose(await currentProject(), data.pose || {});
      case "pose_refine":
        return client.refinePose(await currentProject(), data.id);
      case "pose_remove":
        return client.removePose(await currentProject(), data.id);
      default:
        return client.action(action, data);
    }
  }

  // ── 3D 视图 ──────────────────────────────────────────
  let view3d = null;

  function initView3D() {
    const host = $("#map3d");
    if (!host || view3d) return;
    view3d = new MapView3D(host, {
      onPick: (point) => handleMapPick(point),
    });
  }

  /**
   * 实时点云改为 HTTP 轮询，不再走 rosbridge WebSocket。
   *
   * 原工作台就是这么做的：只依赖 8091，不需要维持长连接。
   * WebSocket 虽然延迟低，但在浏览器/代理/防火墙环境下容易连不上，
   * 建图看效果 2Hz 足够，不值得为这点延迟引入一堆连接问题。
   */
  let cloudPollTimer = null;
  let lastCloudStamp = 0;

  function startCloudPolling() {
    if (cloudPollTimer) return;
    const poll = async () => {
      cloudPollTimer = setTimeout(poll, 500);
      if (!api) return;
      try {
        const data = await api.request("/api/cloud");
        // 传感器停了之后后端仍会留着最后一帧，若照画会让人以为还在建图。
        // 建图/定位都没在跑时，收到数据也只清不画。
        const active = state.backendMode === "mapping"
          || state.backendMode === "localizing";
        if (!active) {
          if (state.lastScan) {
            state.lastScan = null;
            state.accumulatedScan = [];
            if (view3d) view3d.setScanCloud(null);
          }
          return;
        }
        if (data.count && data.stamp !== lastCloudStamp && data.points?.length) {
          lastCloudStamp = data.stamp;
          handleCloudFrame(data.points, data.frame);
        }
      } catch {
        /* 传感器还没起来时静默跳过，下一轮再试 */
      }
    };
    poll();
  }

  function stopCloudPolling() {
    if (cloudPollTimer) clearTimeout(cloudPollTimer);
    cloudPollTimer = null;
  }

  /** 一帧点云到了。points 是 [[x,y,z], ...]。 */
  function handleCloudFrame(points, frame) {
    if (!view3d) return;
    const positions = new Float32Array(points.length * 3);
    points.forEach((p, i) => {
      positions[i * 3] = p[0];
      positions[i * 3 + 1] = p[1];
      positions[i * 3 + 2] = p[2];
    });

    const firstFrame = !state.lastScan;
    state.lastScan = { positions, count: points.length };

    // 轨迹与当前位置一律用后端的里程计数据，不用点云中心。
    // 点云中心会被场景形状带偏（雷达扫到墙就偏），看起来就是乱飘。
    // 原工作台正是用 /Odometry 累积轨迹，位移超过 0.05m 记一点。

    // 建图开始后第一帧到了，把视角调到位（一次性），之后由用户自己控制
    if (firstFrame && state.scene === "map") {
      view3d.resetView();
    }

    renderScan();
    updateWsIndicator(true);
  }

  /**
   * 用后端的里程计数据驱动 3D 里的机体位置与轨迹。
   *
   * 照原工作台：trajectory 是后端从 /Odometry 累积的米制坐标，
   * pose 是当前位姿。前端不做任何插值或加工，直接画。
   */
  function applyLivePoseAndTrail(snapshot) {
    if (!view3d) return;

    const odom = snapshot.odometry;
    const active = state.backendMode === "mapping"
      || state.backendMode === "localizing";

    if (odom && odom.fresh) {
      state.livePose = { x: odom.x, y: odom.y, z: odom.z, yaw: odom.yaw };
      view3d.setRobotPose(odom.x, odom.y, odom.z, odom.yaw);
    } else if (!active) {
      // 建图/定位都结束了，机器人标记该跟着一起消失
      state.livePose = null;
      view3d.clearRobotPose();
    }

    const trail = snapshot.trajectory || [];
    if (trail.length) view3d.setTrajectory(trail);
    else if (!active) view3d.setTrajectory([]);
  }

  /** 状态栏上的实时数据指示灯。 */
  function updateWsIndicator(hasData) {
    const chip = $("#svc-rosbridge");
    if (!chip) return;
    chip.classList.toggle("up", hasData);
    chip.classList.toggle("down", !hasData);
    chip.textContent = `实时 ${hasData ? "✓" : "✗"}`;
  }

  /**
   * 显示实时扫描：累积显示，照原工作台的做法。
   * 单帧只有几百点，直接覆盖画看起来像空的；累积起来才能看出走过的区域。
   */
  function renderScan() {
    if (!view3d || !state.lastScan) return;
    const { positions } = state.lastScan;

    const frame = state.mapToOdom
      ? transformPoints(new Float32Array(positions), state.mapToOdom)
      : new Float32Array(positions);

    const acc = state.accumulatedScan;
    acc.push(frame);
    let total = 0;
    for (const chunk of acc) total += chunk.length / 3;

    while (total > state.maxAccumulated && acc.length > 1) {
      total -= acc[0].length / 3;
      acc.shift();
    }

    const merged = new Float32Array(total * 3);
    let offset = 0;
    for (const chunk of acc) {
      merged.set(chunk, offset);
      offset += chunk.length;
    }
    view3d.setScanCloud({ positions: merged, count: total });
  }

  /** 清空累积扫描（换地图、重新建图时调用）。 */
  function resetScanAccumulation() {
    state.accumulatedScan = [];
    state.lastScan = null;
    lastCloudStamp = 0;
    if (view3d) {
      view3d.setScanCloud(null);
      view3d.setTrajectory([]);
    }
  }

  function quatToYaw(q) {
    return Math.atan2(
      2 * (q.w * q.z + q.x * q.y),
      1 - 2 * (q.y * q.y + q.z * q.z),
    );
  }

  function pathLength(points) {
    let total = 0;
    for (let i = 1; i < points.length; i++) {
      total += Math.hypot(
        points[i][0] - points[i - 1][0],
        points[i][1] - points[i - 1][1],
      );
    }
    return total;
  }

  // ── 建图点云预览 ──────────────────────────────────────
  const STAGE_ORDER = ["raw", "prepared", "leveled", "bundle"];

  async function loadPreview() {
    if (!api || !view3d) return;
    const stage = $("#preview-stage").value;
    const info = $("#preview-info");
    info.className = "preview-info";
    info.textContent = "加载中…";

    try {
      const project = await currentProject();
      const parsed = await RosBridge.fetchPcd(
        `/api/pcd?project=${encodeURIComponent(project)}&stage=${stage}`,
      );
      view3d.setStaticCloud(parsed);
      view3d.resetView();

      let text = `${stage} · ${parsed.count.toLocaleString()} 点`;

      // 对比：加载上一阶段叠在一起看
      if ($("#preview-compare").checked) {
        const index = STAGE_ORDER.indexOf(stage);
        if (index > 0) {
          const previous = STAGE_ORDER[index - 1];
          try {
            const before = await RosBridge.fetchPcd(
              `/api/pcd?project=${encodeURIComponent(project)}&stage=${previous}`,
            );
            view3d.setCompareCloud(before);
            const delta = parsed.count - before.count;
            const sign = delta >= 0 ? "+" : "";
            text += `　对比 ${previous} ${before.count.toLocaleString()} 点` +
                    `（${sign}${delta.toLocaleString()}）`;
          } catch (error) {
            text += `　对比 ${previous} 不可用`;
          }
        } else {
          text += "　已是最早阶段，无法对比";
        }
      } else {
        view3d.clearCompareCloud();
      }

      info.textContent = text;
    } catch (error) {
      info.className = "preview-info warn";
      info.textContent = error.message;
    }
  }

  // ── 建图入口：新建 / 处理已有 ─────────────────────────
  let mappingMode = "new";

  function renderMappingProjects() {
    const select = $("#mapping-project");
    if (!select) return;
    const current = select.value;
    select.innerHTML = "";
    // 能继续处理的项目：新格式且未到 bundle 阶段，或已完成但想重做
    const usable = projectCache.filter((p) => !p.legacy);
    if (!usable.length) {
      select.append(new Option("还没有可处理的项目", ""));
      return;
    }
    usable.forEach((project) => {
      const stageText = {
        raw: "已录制",
        prepared: "已预处理",
        leveled: "已找平",
        bundle: "已完成",
      }[project.stage] || project.stage;
      select.append(new Option(`${project.name} · ${stageText}`, project.name));
    });
    if (current && usable.some((p) => p.name === current)) select.value = current;
  }

  function setMappingMode(mode) {
    mappingMode = mode;
    $$("[data-mapmode]").forEach((b) => {
      b.classList.toggle("selected", b.dataset.mapmode === mode);
    });
    const row = $("#mapping-project-row");
    if (row) row.hidden = mode !== "continue";

    // 切到「处理已有」时，把阶段对齐到所选项目
    if (mode === "continue") {
      renderMappingProjects();
      const name = $("#mapping-project").value;
      if (name) adoptProjectStage(name);
    } else {
      state.stage = 0;
      state.mappingFile = "";
      $("#mapping-name").textContent = "新建地图";
    }
    updateMapping();
  }

  /** 按项目已有阶段跳到对应步骤，避免重复处理。 */
  function adoptProjectStage(name) {
    const project = projectCache.find((p) => p.name === name);
    if (!project) return;
    state.projectName = project.name;
    $("#mapping-name").textContent = project.name;
    // raw=0 已录制待预处理 → 3；prepared=4；leveled=6；bundle=7
    state.stage = { raw: 3, prepared: 4, leveled: 6, bundle: 7 }[project.stage] ?? 0;
    state.mappingFile = project.pcd || "";
    updateMapping();
  }

  $$("[data-mapmode]").forEach((button) => {
    button.onclick = () => setMappingMode(button.dataset.mapmode);
  });
  $("#mapping-project").onchange = () => {
    adoptProjectStage($("#mapping-project").value);
    if ($("#preview-info").textContent !== "尚未加载") loadPreview();
  };

  // ── 地面候选高亮 ──────────────────────────────────────
  let groundCandidates = [];

  /** 把选中的候选平面画成绿色，便于目视确认是不是地面。 */
  function showGroundCandidate() {
    if (!view3d) return;
    const index = Number($("#ground-candidate").value);
    const candidate = groundCandidates[index];
    if (!candidate || !candidate.points) {
      view3d.setGroundCandidate(null);
      return;
    }
    view3d.setGroundCandidate(candidate.points);
    const info = $("#ground-info");
    if (info) {
      info.textContent =
        `候选 ${index + 1}：高度 ${Number(candidate.height).toFixed(2)} m · ` +
        `倾角 ${Number(candidate.tilt).toFixed(1)}° · ` +
        `${Number(candidate.count).toLocaleString()} 点`;
    }
  }

  $("#ground-candidate").onchange = showGroundCandidate;

  // ── keep / discard ────────────────────────────────────
  $("#keep-map").onclick = async () => {
    if (!api) return;
    // 保存时才让用户命名：此时已经录完，能对着点云判断该叫什么
    const name = window.prompt("给这张地图起个名字", "一层门厅");
    if (!name || !name.trim()) return;

    state.busy = true;
    updateMapping();
    try {
      const result = await api.action("rename_and_keep", {
        project: state.projectName,
        name: name.trim(),
      });
      if (result && result.project) {
        // 用目录名（唯一），重名时会带 _2 后缀
        state.projectName = result.project.folder || result.project.name;
        const label = $("#mapping-name");
        if (label) label.textContent = result.project.name;
      }
      // 保存后进入预处理，接着把点云变成可导航的地图
      state.stage = 3;
      // 清掉本轮建图的实时痕迹：点云、轨迹、视角都回归干净状态
      clearMappingTraces();
      toast(`已保存为「${name.trim()}」`);
      setStatus("点云已保存，下一步：预处理");
    } catch (error) {
      toast(error.message);
    } finally {
      state.busy = false;
      updateMapping();
    }
  };

  $("#preview-load").onclick = loadPreview;
  $("#preview-stage").onchange = () => {
    if ($("#preview-info").textContent !== "尚未加载") loadPreview();
  };
  $("#preview-compare").onchange = () => {
    if ($("#preview-info").textContent !== "尚未加载") loadPreview();
  };

  // ── 规划层 ────────────────────────────────────────────
  const LAYER_IDS = ["traversable", "preblocked", "risk", "occupied"];
  let layersCache = null;
  let layersResolution = 0.3;

  /** 读取项目规划层。打包后才存在，失败不报错，只是没有可叠加的层。 */
  async function loadLayers() {
    if (!api || !view3d) return;
    try {
      const project = await currentProject();
      const data = await api.layers(project);
      layersCache = data.layers || {};
      layersResolution = Number((data.metadata || {}).resolution) || 0.3;
      applyLayers();
    } catch (error) {
      layersCache = null;
      // 未打包的项目没有规划层，属于正常情况，不打扰用户
      console.info("[workbench] 没有规划层：", error.message);
    }
  }

  /** 按当前开关状态把图层加进场景。 */
  function applyLayers() {
    if (!view3d || !layersCache) return;
    // 分辨率来自 bundle.json，决定体素方块的实际尺寸
    const resolution = Number(layersResolution) || 0.3;
    LAYER_IDS.forEach((name) => {
      const toggle = $("#layer-" + name);
      const wanted = toggle && toggle.checked;
      const layer = layersCache[name];
      view3d.setLayerPoints(name, wanted && layer ? layer.points : null, resolution);
    });
    view3d.setGroupVisible("grid", LAYER_IDS.some((n) => {
      const toggle = $("#layer-" + n);
      return toggle && toggle.checked;
    }));
  }

  LAYER_IDS.forEach((name) => {
    const toggle = $("#layer-" + name);
    if (toggle) toggle.onchange = applyLayers;
  });

  /** 加载项目静态地图到 3D 视图。 */
  async function loadStaticMap() {
    if (!api || !view3d) return;
    if (!state.projectName) {
      // 还没选地图：清空视图，显示占位提示
      view3d.setStaticCloud(null);
      view3d.clearCompareCloud();
      setMapEmpty(true);
      return;
    }
    try {
      const project = await currentProject();
      const parsed = await RosBridge.fetchPcd(
        `/api/map.pcd?project=${encodeURIComponent(project)}`,
      );
      view3d.setStaticCloud(parsed);
      view3d.resetView();
      setMapEmpty(false);
      await loadLayers();
      toast(`已加载地图：${parsed.count.toLocaleString()} 点`);
    } catch (error) {
      toast("加载地图失败：" + error.message);
    }
  }

  function updateRobotDisplay(x, y, z, yaw) {
    showRobot(x, y, z, yaw);
  }

  /** 用户在地图上点击：坐标为 map 系米制。 */
  function handleMapPick(point) {
    if (!state.picking) return;
    // 拖动过程中不能退出选点模式，否则后续 move/up 全收不到
    if (!point.dragging) setPicking(false);

    // 目标不同：指定初始位置 vs 选导航目的地
    if (state.pickTarget === "start-pose") {
      // 位置与朝向只在拖动过程中更新，松手不提交。
      // 用户可能想多拖几次调整，所以选点模式保持，直到点「完成」。
      pickedStartPose = {
        x: point.x,
        y: point.y,
        z: 0,
        yawRad: point.yaw ?? pickedStartPose?.yawRad ?? 0,
      };
      updatePickedStartPose();
      drawStartPoseMarker();
      return;
    }

    state.goalPoint = { x: point.x, y: point.y, z: 0 };
    state.goal = "picked";
    goals.picked = { name: "地图选点", ...state.goalPoint };
    $("#goal-x").value = point.x.toFixed(2);
    $("#goal-y").value = point.y.toFixed(2);
    renderNav();
    toast(`已选 (${point.x.toFixed(2)}, ${point.y.toFixed(2)})`);
  }

  function setPicking(on) {
    state.picking = on;
    if (view3d) view3d.setPicking(on);
    visible("#pick-notice", on);
  }

  function showRobot(x, y, z = 0, yaw = 0) {
    state.robot = { x, y, z, yaw };
    if (view3d) view3d.setRobotPose(x, y, z, yaw);
  }

  function mapPose(p) {
    return {
      x: Number(p.x),
      y: Number(p.y),
      z: Number(p.z || 0),
      yaw: inputNumber("#goal-yaw", 0),
    };
  }

  function length(points) {
    return points
      .slice(1)
      .reduce(
        (s, p, i) => s + Math.hypot(p[0] - points[i][0], p[1] - points[i][1]),
        0,
      );
  }

  function clearPreparation() {
    state.epoch++;
    stopAnimation();
    if (state.locStarted) intent("stop_localization");
    state.locStarted = false;
    state.localized = false;
    state.localized = false;
    state.prepared = false;
    state.pathReady = false;
    state.busy = false;
    state.operation = "";
    state.phase = "idle";
    setPicking(false);
    renderNav();
  }
  async function prepareLocalization() {
    state.busy = true;
    state.operation = "nav";
    renderNav();
    try {
      state.backend = "open3d";

      // 启动方式：pose 固定点位 / manual 地图指定
      const mode = startMode.value;
      let poseId = null;
      let manualPose = null;

      if (mode === "pose") {
        poseId = startPoseSelect.value;
        if (!poseId) throw new Error("请先选择一个固定点位");
      } else if (mode === "manual") {
        if (!pickedStartPose) {
          throw new Error("请先在地图上指定起始位置");
        }
        // yaw 来自鼠标拖动方向，和位置一起构成完整初值
        manualPose = {
          x: pickedStartPose.x,
          y: pickedStartPose.y,
          z: 0,
          yaw: Number(pickedStartPose.yawRad || 0),
        };
      }

      await call(
        "localize",
        {
          backend: state.backend,
          pose_id: poseId || undefined,
          manual_pose: manualPose || undefined,
        },
        poseId ? "从固定点位启动定位…" : "按指定位置启动定位…",
      );
      state.locStarted = true;
      // 必须等后端报告定位有效，不能只看请求成功
      await waitFor(
        (s) => (s.localization && s.localization.accepted) || s.mode === "idle",
        { timeout: 30000 },
      );
      // 定位算法给出 accepted 就算通过，不再要求人工勾选核对
      const finalStatus = await api.status();
      state.localized = Boolean(
        finalStatus.localization && finalStatus.localization.accepted,
      );
      if (state.localized) {
        setStatus("定位已通过，可以开始导航");
      } else {
        setStatus("定位尚未通过，请检查初值或换个位置");
      }
    } catch (error) {
      clearPreparation();
      toast(error.message);
      setStatus("定位准备未完成，请重试");
    } finally {
      state.busy = false;
      state.operation = "";
      renderNav();
    }
  }
  async function planGoal() {
    if (!state.prepared || state.stopped || state.busy) return;
    state.pathReady = false;
    state.busy = true;
    state.operation = "nav";
    state.phase = "idle";
    renderNav();
    try {
      // 点位直接传 id，让后端用点位里存的坐标；地图选点才传坐标
      const goal = state.goal === "picked"
        ? mapPose(goals.picked)
        : { pose_id: state.goal };
      await call("nav_goal", goal, "正在规划路径…");
      // 路径就绪由后端判断：定位有效 + 路径新鲜
      await waitFor((s) => s.readiness && s.readiness.path_points >= 2,
                    { timeout: 30000 });
      // 路径由 rosbridge 的 /planned_path 推送到 3D 视图，
      // 这里只等状态确认，不再本地画线。
      state.progress = 0;
      state.pathReady = true;
      setStatus("路径已就绪，请确认后执行");
    } catch (error) {
      state.pathReady = false;
      toast(error.message);
      setStatus("未取得路径，请重试");
    } finally {
      state.busy = false;
      state.operation = "";
      renderNav();
    }
  }
  async function startNavigation() {
    $("#confirm-dialog").close();
    if (state.stopped || state.busy || !state.localized || !state.pathReady)
      return;
    state.busy = true;
    state.operation = "nav";
    renderNav();
    try {
      await call("nav_execute", {}, "执行请求已提交，等待控制器…");
      await call(null, {}, "等待控制器反馈运行状态…", "GET", "/api/status");
      state.running = true;
      state.last = 0;
      state.phase = "running";
      setStatus("正在前往目的地");
      state.frame = requestAnimationFrame(tick);
    } catch (error) {
      state.pathReady = false;
      toast(error.message);
      setStatus("执行未确认，请重新规划");
    } finally {
      state.busy = false;
      state.operation = "";
      renderNav();
    }
  }
  function stopNavigation(reached = false) {
    if (!reached) intent("nav_stop");
    stopAnimation();
    state.pathReady = false;
    state.phase = reached ? "arrived" : "idle";
    setStatus(reached ? "已到达" : "已请求停止，需重新规划");
    renderNav();
  }
  // ── 缺失函数恢复（3D 版本）────────────────────────────
  /** 停止本地动画。真实运动由控制器负责，这里只是界面动画。 */
  function stopAnimation() {
    if (state.frame) cancelAnimationFrame(state.frame);
    state.frame = 0;
    state.running = false;
    state.last = 0;
  }

  /** 沿路径按比例取点，用于显示行进进度。 */
  function pointAt(ratio) {
    const route = state.route;
    if (!route || route.length < 2) return { x: 0, y: 0 };
    const total = routeLength(route);
    if (total <= 0) return { x: route[0][0], y: route[0][1] };
    let target = Math.max(0, Math.min(1, ratio)) * total;
    for (let i = 1; i < route.length; i++) {
      const dx = route[i][0] - route[i - 1][0];
      const dy = route[i][1] - route[i - 1][1];
      const segment = Math.hypot(dx, dy);
      if (target <= segment || i === route.length - 1) {
        const t = segment > 0 ? Math.min(1, target / segment) : 0;
        return {
          x: route[i - 1][0] + dx * t,
          y: route[i - 1][1] + dy * t,
        };
      }
      target -= segment;
    }
    const last = route[route.length - 1];
    return { x: last[0], y: last[1] };
  }

  function routeLength(route) {
    let total = 0;
    for (let i = 1; i < route.length; i++) {
      total += Math.hypot(
        route[i][0] - route[i - 1][0],
        route[i][1] - route[i - 1][1],
      );
    }
    return total;
  }

  /** 更新行程距离与预计时间显示。 */
  function estimate() {
    const speed = inputNumber("#speed", 0.2) || 0.2;
    const distance = state.distance || routeLength(state.route);
    const trip = $("#trip-distance");
    const time = $("#trip-time");
    if (!trip) return;
    if (!distance) {
      trip.textContent = "尚未规划";
      if (time) time.textContent = "";
      return;
    }
    trip.textContent = `${distance.toFixed(1)} m`;
    if (time) time.textContent = `约 ${Math.max(1, Math.round(distance / speed))} 秒`;
  }

  /** 全屏浮层：显示定位与路径状态，不额外请求。 */
  function syncFullscreenHud() {
    const localization = $("#hud-localization");
    const path = $("#hud-path");
    if (localization) {
      localization.textContent = state.localized
        ? "已确认"
        : state.localized
          ? "待确认"
          : "未通过";
    }
    if (path) {
      path.textContent = state.stopped
        ? "已停止"
        : state.running
          ? "跟踪中"
          : state.pathReady
            ? "已规划"
            : "无";
    }
  }

  /** 界面状态总入口。任何状态变化最后都调它，保证显示一致。 */
  function renderNav() {
    const localized = state.localized;
    const gated = $("#nav-gated");
    if (gated) gated.setAttribute("aria-disabled", localized ? "false" : "true");

    const navigate = $("#navigate");
    if (navigate) {
      // 按流程给出当前该做什么，避免用户不知道下一步点哪
      navigate.textContent = state.running
        ? "停止导航"
        : state.phase === "arrived"
          ? "已到达"
          : !localized
            ? "准备定位"
            : !state.prepared
              ? "开始导航"
              : !state.pathReady
                ? "规划路径"
                : "开始行走";
      navigate.disabled = state.stopped || state.busy || state.phase === "arrived";
    }

    // 目的地只在导航栈起来后才可选；规划出路径后要先能重选
    const goalBlocked = !state.prepared || state.running;
    const pickGoal = $("#pick-goal");
    if (pickGoal) pickGoal.disabled = goalBlocked;

    const endButton = $("#end-navigation");
    if (endButton) {
      endButton.hidden = !state.localized || state.running || state.busy;
      endButton.textContent = "结束定位";
    }

    const places = $("#places");
    if (places) {
      places.querySelectorAll("[data-goal]").forEach((button) => {
        const on = button.dataset.goal === state.goal;
        button.classList.toggle("selected", on);
        button.setAttribute("aria-pressed", String(on));
      });
    }

    renderLocalizationCard();
    syncFullscreenHud();
    estimate();
  }

  $("#navigate").onclick = async () => {
    if (state.stopped || state.busy) return;
    if (state.running) {
      stopNavigation();
      return;
    }
    if (!state.localized) {
      await prepareLocalization();
      return;
    }
    if (!state.prepared) {
      // 定位已通过，这一步启动导航栈并使能机器人
      if (!window.confirm(
        "开始导航会启动导航栈并请求使能机器狗，机器人将能接受控制指令。\n\n" +
        "请确认急停在手、场地安全。继续？")) {
        return;
      }
      await startNavigationService();
      return;
    }
    if (!state.pathReady) {
      await planGoal();
      return;
    }
    if (state.distance < 0.15) return toast("已在目标附近，请选择其他目的地。");
    $("#confirm-goal").textContent = goals[state.goal].name;
    $("#confirm-dialog").showModal();
  };
  $("#confirm-start").onclick = startNavigation;
  $("#end-navigation").onclick = () => {
    intent("nav_stop");
    clearPreparation();
    setStatus("定位与导航已结束");
  };
  async function startNavigationService() {
    if (state.stopped || state.busy) return;
    state.localized = true;
    state.busy = true;
    state.operation = "nav";
    renderNav();
    try {
      state.controllerMode = inputChecked("#avoidance", true)
        ? "unified_scan"
        : "unified";
      await call(
        "start_nav",
        { controller_mode: state.controllerMode },
        "启动导航服务，保持指令桥禁用…",
      );
      state.prepared = true;
    } catch (error) {
      state.prepared = false;
      toast(error.message);
      setStatus("导航服务未启动，请重试");
    } finally {
      state.busy = false;
      state.operation = "";
      renderNav();
    }
    if (state.prepared) await planGoal();
  };
  function selectGoal(id, button) {
    if (state.stopped || state.busy) return toast("请先完成当前操作。");
    if (state.running) return toast("请先停止导航。");
    state.goal = id;
    state.pathReady = false;
    state.phase = "idle";
    setPicking(false);
    $$(".place").forEach((b) => {
      b.classList.toggle("selected", b === button);
      b.setAttribute("aria-pressed", String(b === button));
    });
    renderNav();
    if (state.prepared) void planGoal();
    else setStatus("请先准备定位");
  }
  $$("[data-goal]").forEach(
    (b) => (b.onclick = () => selectGoal(b.dataset.goal, b)),
  );
  /**
   * 切换场景。
   * @param {string} scene
   * @param {{force?: boolean}} options force 用于程序化切换（如刷新后
   *   发现后端在建图），跳过「请先结束建图」这类交互拦截。
   */
  function setScene(scene, options = {}) {
    const force = Boolean(options.force);
    if (scene === state.scene) return;
    if (!force) {
      if (state.stopped || state.busy) return toast("请先完成当前操作。");
      if (state.running) return toast("请先停止导航。");
      if ([1, 2].includes(state.stage))
        return toast("请先结束建图并保留或放弃点云。");
    }
    if (!force) clearPreparation();
    state.scene = scene;
    $$("[data-scene]").forEach((b) => {
      b.classList.toggle("selected", b.dataset.scene === scene);
      b.setAttribute("aria-pressed", String(b.dataset.scene === scene));
    });
    $$("[data-panel]").forEach((p) => (p.hidden = p.dataset.panel !== scene));
    syncViewButtons();
    updateView();
    updateLocal();
    if (scene === "map") updateMapping();
    else {
      renderNav();
      setStatus("请先准备定位");
    }
  }
  $$("[data-scene]").forEach(
    (b) => (b.onclick = () => setScene(b.dataset.scene)),
  );
  $("#emergency").onclick = () => {
    if (state.stopped) return;
    intent("nav_stop");
    stopAnimation();
    state.stopped = true;
    state.pathReady = false;
    state.phase = "idle";
    if (state.operation !== "map") {
      state.epoch++;
      state.busy = false;
      state.operation = "";
    }
    setPicking(false);
    $$("dialog[open]").forEach((d) => d.close());
    visible("#stop-overlay", true);
    $("#emergency").setAttribute("aria-pressed", "true");
    $("#mapping-action").disabled = true;
    renderNav();
    $("#stop-overlay p").textContent =
      state.operation === "map"
        ? "地图任务仍在后台处理，请返回后查看状态。"
        : state.stage === 1
          ? "点云录制仍在继续，请返回后结束建图。"
          : "网页停止会禁用指令桥，不代替硬件急停。";
    setStatus("已请求停止运动");
  };
  $("#release-stop").onclick = () => {
    state.stopped = false;
    visible("#stop-overlay", false);
    $("#emergency").setAttribute("aria-pressed", "false");
    if (state.scene === "map") updateMapping();
    else {
      renderNav();
      setStatus(state.prepared ? "请重新规划路径" : "请先准备定位");
    }
    toast("已返回检查，未重新使能运动。");
  };
  $("#pick-goal").onclick = () => {
    const notice = $("#pick-notice-text");
    if (notice) notice.textContent = "轻点地图，选择目的地";
    if (state.stopped || state.busy) return toast("请先完成当前操作。");
    if (state.running) return toast("请先停止导航。");
    state.pathReady = false;
    state.phase = "idle";
    renderNav();
    setPicking(true);
  };
  $("#cancel-pick").onclick = () => {
    setPicking(false);
    const finish = $("#finish-pick");
    if (finish) finish.hidden = true;
  };

  const finishPick = $("#finish-pick");
  if (finishPick) {
    finishPick.onclick = () => {
      if (state.pickTarget === "start-pose" && !pickedStartPose) {
        return toast("还没有指定位置");
      }
      state.pickTarget = "";
      setPicking(false);
      finishPick.hidden = true;
      if (pickedStartPose) {
        const yawDeg = (pickedStartPose.yawRad || 0) * 180 / Math.PI;
        toast(`已确定位置 (${pickedStartPose.x.toFixed(2)}, ` +
              `${pickedStartPose.y.toFixed(2)})，朝向 ${yawDeg.toFixed(0)}°`);
      }
    };
  }
  // 视角控制交给 3D 视图（OrbitControls）
  $("#zoom-in").onclick = () => view3d && view3d.zoom(1);
  $("#zoom-out").onclick = () => view3d && view3d.zoom(-1);
  $("#reset-view").onclick = () => view3d && view3d.resetView();



  // ── 定位卡片 ──────────────────────────────────────────
  // 匹配度与 RMSE 来自后端 localization_status；点位列表来自 /api/poses。
  // 定位未通过时，目的地整块禁用，避免「没定位就规划」。
  const locUI = {
    fitness: $("#loc-fitness"),
    rmse: $("#loc-rmse"),
    badge: $("#loc-badge"),
    startBtn: $("#start-localization"),
    stopBtn: $("#stop-localization"),
    poseList: $("#pose-list"),
    poseAdd: $("#pose-add"),
    poseHint: $("#pose-hint"),
    gated: $("#nav-gated"),
  };
  let poseCache = [];
  let poseStale = false;

  function setBadge(text, kind) {
    locUI.badge.textContent = text;
    locUI.badge.className = "loc-badge" + (kind ? " " + kind : "");
  }

  /** 目的地列表：由点位生成，点位即目的地。 */
  function renderGoalList() {
    const host = $("#places");
    if (!host) return;
    const pickButton = $("#pick-goal");
    // 清掉旧的点位按钮，保留「在地图上选点」
    [...host.querySelectorAll("[data-goal]")].forEach((b) => b.remove());
    const empty = $("#places-empty");

    if (!poseCache.length) {
      if (empty) empty.hidden = false;
    } else {
      if (empty) empty.hidden = true;
      poseCache.forEach((pose) => {
        goals[pose.id] = { name: pose.name, x: pose.x, y: pose.y, z: pose.z || 0 };
        const button = document.createElement("button");
        button.className = "place";
        button.dataset.goal = pose.id;
        button.setAttribute("aria-pressed", String(state.goal === pose.id));

        const content = document.createElement("span");
        content.className = "row-content";
        const strong = document.createElement("strong");
        strong.textContent = pose.name;
        const small = document.createElement("small");
        small.textContent =
          `x ${Number(pose.x).toFixed(2)}  y ${Number(pose.y).toFixed(2)}`;
        content.append(strong, small);

        const check = document.createElement("span");
        check.className = "selection-check";
        check.textContent = "✓";

        button.append(content, check);
        button.onclick = () => selectGoal(pose.id, button);
        host.insertBefore(button, pickButton);
      });
    }

    // 「地图选点」本身也是一个可选目的地
    if (state.goal === "picked" && state.goalPoint) {
      goals.picked = { name: "地图选点", ...state.goalPoint };
    }
  }

  function renderPoseList() {
    if (!poseCache.length) {
      locUI.poseList.innerHTML =
        '<p class="empty-hint">还没有点位。定位合格后可把当前位置存为点位。</p>';
      return;
    }
    locUI.poseList.innerHTML = "";
    poseCache.forEach((pose) => {
      const row = document.createElement("div");
      row.className = "pose-row";

      const main = document.createElement("div");
      main.className = "pose-main";
      const name = document.createElement("span");
      name.className = "pose-name";
      name.textContent = pose.name;

      if (pose.source === "refined") {
        const tag = document.createElement("span");
        tag.className = "pose-tag refined";
        tag.textContent = "精确";
        name.appendChild(tag);
      } else {
        const tag = document.createElement("span");
        tag.className = "pose-tag manual";
        tag.textContent = "待精化";
        name.appendChild(tag);
      }
      if (poseStale) {
        const tag = document.createElement("span");
        tag.className = "pose-tag stale";
        tag.textContent = "地图已更换";
        name.appendChild(tag);
      }

      const meta = document.createElement("span");
      meta.className = "pose-meta";
      const z = pose.z === null || pose.z === undefined
        ? "z 待定"
        : "z " + Number(pose.z).toFixed(2);
      meta.textContent =
        `x ${Number(pose.x).toFixed(2)}  y ${Number(pose.y).toFixed(2)}  ${z}`;

      main.append(name, meta);
      row.appendChild(main);

      const btns = document.createElement("div");
      btns.className = "pose-btns";

      // 精化：只有定位已确认时才有意义
      const refine = document.createElement("button");
      refine.className = "pose-icon-button";
      refine.title = "用当前定位结果精化该点位";
      refine.innerHTML = '<svg class="icon"><use href="#cross"/></svg>';
      refine.disabled = !state.localized || poseStale;
      refine.onclick = (event) => {
        event.stopPropagation();
        refinePose(pose);
      };
      btns.appendChild(refine);

      const remove = document.createElement("button");
      remove.className = "pose-icon-button danger";
      remove.title = "删除该点位";
      remove.innerHTML = '<svg class="icon"><use href="#trash"/></svg>';
      remove.onclick = (event) => {
        event.stopPropagation();
        removePose(pose);
      };
      btns.appendChild(remove);

      row.appendChild(btns);
      locUI.poseList.appendChild(row);
    });
  }

  async function loadPoses() {
    if (!api || !state.projectName) {
      poseCache = [];
      poseStale = false;
      renderPoseList();
      fillStartPoseOptions();
      renderGoalList();
      return;
    }
    try {
      const project = await currentProject();
      const data = await api.poses(project);
      poseCache = data.poses || [];
      poseStale = Boolean(data.stale);
    } catch (error) {
      poseCache = [];
      poseStale = false;
      locUI.poseHint.textContent = error.message;
      locUI.poseHint.className = "pose-hint warn";
    }
    renderPoseList();
    fillStartPoseOptions();
    renderGoalList();
  }

  async function addPose() {
    if (!api) return toast("后端未连接，无法保存点位");
    if (!state.localized) return toast("定位合格后才能存点位");
    const name = window.prompt("给这个点位起个名字", "门厅");
    if (!name || !name.trim()) return;

    // 位姿必须取后端定位结果：T_map_odom × Odometry 已经复合好，
    // 直接用 state.robot 是地图坐标系下的真实位置。
    const project = await currentProject();
    const pose = {
      name: name.trim(),
      x: Number(state.robot.x.toFixed(3)),
      y: Number(state.robot.y.toFixed(3)),
      z: Number((state.robot.z || 0).toFixed(3)),
      yaw: Number(state.robot.yaw || 0),
    };
    try {
      const saved = await api.addPose(project, pose);
      // 直接用刚收敛的位姿创建，直接标为精确，无需再精化
      if (saved.ok && saved.pose) {
        try {
          await api.refinePose(project, saved.pose.id);
        } catch {
          /* 精化失败不阻塞，点位仍是手标状态 */
        }
      }
      toast(`已保存点位「${name.trim()}」`);
      await loadPoses();
      await loadStaticMap();
    } catch (error) {
      toast(error.message);
    }
  }

  async function refinePose(pose) {
    if (!api) return toast("后端未连接，无法精化");
    try {
      const project = await currentProject();
      const result = await api.refinePose(project, pose.id);
      const height = result.radar_height;
      toast(
        "点位已精化" +
          (height ? `，雷达高度记录为 ${Number(height).toFixed(2)} m` : ""),
      );
      await loadPoses();
    } catch (error) {
      toast(error.message);
    }
  }

  async function removePose(pose) {
    if (!api) return toast("后端未连接，无法删除");
    if (!window.confirm(`删除点位「${pose.name}」？`)) return;
    try {
      const project = await currentProject();
      await api.removePose(project, pose.id);
      await loadPoses();
    } catch (error) {
      toast(error.message);
    }
  }

  /** 根据定位状态刷新卡片、门控与点位可用性。 */
  function renderLocalizationCard() {
    const confirmed = state.localized;
    const running = state.localized && !state.busy;

    if (confirmed) {
      setBadge("已确认", "ok");
    } else if (state.localized) {
      setBadge("匹配中", "warn");
    } else if (state.busy && state.operation === "nav") {
      setBadge("启动中", "warn");
    } else {
      setBadge("未启动", "");
    }

    locUI.startBtn.hidden = state.localized;
    locUI.stopBtn.hidden = !state.localized;
    locUI.startBtn.disabled = state.busy;

    locUI.gated.setAttribute("aria-disabled", confirmed ? "false" : "true");
    locUI.poseAdd.disabled = !confirmed || state.busy;


  }

  /** 用后端返回的定位状态更新匹配度与 RMSE。 */
  function applyLiveLocalization(localization) {
    if (!localization) return;
    const fitness = Number(localization.fitness || 0);
    const rmse = Number(localization.rmse || 0);
    locUI.fitness.textContent = fitness ? fitness.toFixed(2) : "—";
    locUI.fitness.className =
      "loc-metric strong" + (fitness >= 0.8 ? " good" : fitness > 0 ? " bad" : "");
    locUI.rmse.textContent = rmse ? rmse.toFixed(2) + " m" : "—";
  }

  // ── 启动方式 ──────────────────────────────────────────
  const startMode = $("#start-mode");
  const startPoseSelect = $("#start-pose-select");
  const posePickRow = $(".loc-pose-pick");

  //: 地图指定的初始位姿（3D 里点出来的）
  let pickedStartPose = null;

  function syncStartMode() {
    const mode = startMode.value;
    if (posePickRow) posePickRow.hidden = mode !== "pose";
    const manualBox = $("#loc-manual-pick");
    if (manualBox) manualBox.hidden = mode !== "manual";
    if (mode === "pose") {
      fillStartPoseOptions();
      if (view3d) view3d.clearStartPoseMarker();
    } else if (mode === "manual") {
      drawStartPoseMarker();
    }
  }

  function updatePickedStartPose() {
    const label = $("#start-pose-picked");
    if (!label) return;
    if (!pickedStartPose) {
      label.textContent = "还没有指定位置，点上方按钮后在地图上点一下。";
      label.className = "pose-hint";
      return;
    }
    const yawDeg = (pickedStartPose.yawRad || 0) * 180 / Math.PI;
    label.textContent =
      `已指定：x ${pickedStartPose.x.toFixed(2)}  y ${pickedStartPose.y.toFixed(2)}  ` +
      `朝向 ${yawDeg.toFixed(0)}°`;
    label.className = "pose-hint";
  }

  /** 把当前指定的位置与朝向画到 3D 里。 */
  function drawStartPoseMarker() {
    if (!view3d) return;
    if (!pickedStartPose) {
      view3d.clearStartPoseMarker();
      return;
    }
    view3d.setStartPoseMarker(
      pickedStartPose.x, pickedStartPose.y, 0,
      Number(pickedStartPose.yawRad || 0));
  }

  $("#pick-start-pose").onclick = () => {
    if (!state.projectName) return toast("请先加载地图");
    if (view3d) {
      state.pickTarget = "start-pose";
      setPicking(true);
      const notice = $("#pick-notice-text");
      if (notice) {
        notice.textContent = "按住定位置，拖动定朝向，拖好后点「完成」";
      }
      const finish = $("#finish-pick");
      if (finish) finish.hidden = false;
    }
  };

  function fillStartPoseOptions() {
    const current = startPoseSelect.value;
    startPoseSelect.innerHTML = "";
    const usable = poseCache.filter((p) => !p.__disabled);
    if (!usable.length) {
      startPoseSelect.append(new Option("还没有可用点位", ""));
      return;
    }
    usable.forEach((pose) => {
      const label =
        pose.source === "refined"
          ? pose.name
          : pose.name + "（待精化，z 将自动推算）";
      startPoseSelect.append(new Option(label, pose.id));
    });
    if (current && usable.some((p) => p.id === current)) {
      startPoseSelect.value = current;
    }
  }

  startMode.onchange = syncStartMode;
  syncStartMode();

  locUI.startBtn.onclick = () => prepareLocalization();
  locUI.stopBtn.onclick = async () => {
    if (api) {
      try {
        await api.stopLocalization();
      } catch (error) {
        toast(error.message);
      }
    }
    clearPreparation();
    setStatus("定位已停止");
  };
  locUI.poseAdd.onclick = addPose;
  $("#pose-refresh").onclick = loadPoses;

  // ── 状态轮询 ──────────────────────────────────────────
  // 每秒拉一次 /api/status：更新匹配度、点位可用性、路径就绪。
  let pollTimer = null;
  async function pollStatus() {
    if (!api) return;
    try {
      const snapshot = await api.status();
      applyLiveLocalization(snapshot.localization);

      // 定位算法给出 accepted 即视为通过，直接解锁后续步骤
      const accepted = Boolean(snapshot.localization && snapshot.localization.accepted);
      if (accepted && !state.localized && !state.busy) {
        state.localized = true;
        renderNav();
        setStatus("定位已通过，可以开始导航");
      } else if (!accepted && state.localized && snapshot.mode === "localizing") {
        // 定位重新失效：收回确认，避免在错误位姿上继续
        state.localized = false;
        renderNav();
        setStatus("定位已失效，请重新定位");
      }
      syncStageFromMode(snapshot);
      // 实时位姿与轨迹：直接用后端 /Odometry 累积的结果
      applyLivePoseAndTrail(snapshot);
      renderLiveBar(snapshot);
      // 实时按钮的绿点跟随点云新鲜度，停掉建图后自动变灰
      const liveButton = $('[data-view="live"]');
      if (liveButton) {
        const cloud = snapshot.cloud || {};
        liveButton.classList.toggle("has-data", Boolean(cloud.fresh && cloud.count));
      }
      renderServiceStatus(snapshot);

      const readiness = snapshot.readiness || {};
      if (!readiness.ready && state.pathReady) {
        // 后端说路径不再有效（过期或停止），本地同步收回
        state.pathReady = false;
        renderNav();
      }
      if (accepted !== state.localized && !state.busy) {
        state.localized = accepted;
        renderNav();
      }
    } catch (error) {
      setStatus("后端未响应：" + error.message);
    }
  }
  function startPolling() {
    if (pollTimer) return;
    pollTimer = setInterval(pollStatus, 1000);
    pollStatus();
  }

  /** 未加载地图时显示占位提示。 */
  function setMapEmpty(empty) {
    const panel = $("#map-empty");
    if (panel) panel.hidden = !empty;
  }

  // ── 用后端 mode 校准本地阶段 ──────────────────────────
  /**
   * 刷新页面后本地状态全丢，但后端可能还在建图或定位。
   * 原工作台就是靠 `s.mode !== 'idle'` 控制按钮可用性，这里照做：
   *
   *   idle       → 可以点「开始建图」
   *   mapping    → 只能点「结束建图」
   *   localizing → 只能点「停止定位」
   *
   * 同时把本地 stage 拉回与后端一致，避免界面显示「启动建图」
   * 而实际后端正在建图、点了报「任务已在进行中」。
   */
  function syncStageFromMode(snapshot) {
    const mode = snapshot.mode || "idle";
    state.backendMode = mode;

    const mappingBusy = mode === "mapping";
    const localizing = mode === "localizing";

    // 建图：进入 mapping 就把阶段拨到「录制中」，离开则回 idle
    if (mappingBusy && state.stage !== 1) {
      state.stage = 1;
      state.mappingBusy = true;
      // 刷新后如果后端还在建图，自动切到建图场景，用户不用自己找
      if (state.scene !== "map") setScene("map", { force: true });
      updateMapping();
    } else if (!mappingBusy && state.mappingBusy) {
      // 后端已停止建图（用户点了结束或在别处停掉）
      state.mappingBusy = false;
      if (state.stage === 1) state.stage = 0;
      updateMapping();
    }

    // 定位：后端在定位就标记已启动；后端完全不忙时清掉这个标记
    if (localizing) {
      state.locStarted = true;
    } else if (mode === "idle" && state.locStarted && !state.localized) {
      state.locStarted = false;
    }
  }

  // ── 常驻实时状态栏 ────────────────────────────────────
  /** 把 /api/status 的关键指标塞进底部状态条，每秒刷新。 */
  function renderLiveBar(snapshot) {
    const loc = snapshot.localization || {};
    const cloud = snapshot.cloud || {};
    const pose = snapshot.odometry || {};

    // 定位
    const locItem = $("#lb-loc");
    if (locItem) {
      const dot = locItem.querySelector(".lb-dot");
      const value = locItem.querySelector(".lb-v");
      const accepted = Boolean(loc.accepted);
      const fitness = Number(loc.fitness || 0);
      let text = "未启动";
      let kind = "";
      if (accepted) {
        text = `已接受 ${fitness.toFixed(2)}`;
        kind = "ok";
      } else if (fitness > 0) {
        text = `未通过 ${fitness.toFixed(2)}`;
        kind = fitness > 0.5 ? "warn" : "bad";
      } else if (snapshot.mode === "localizing") {
        text = "等待匹配";
        kind = "warn";
      }
      value.textContent = text;
      value.className = "lb-v" + (kind ? " " + kind : "");
      if (dot) dot.className = "lb-dot" + (kind ? " " + kind : "");
    }

    // 雷达点云
    const cloudItem = $("#lb-cloud");
    if (cloudItem) {
      const dot = cloudItem.querySelector(".lb-dot");
      const value = cloudItem.querySelector(".lb-v");
      const fresh = Boolean(cloud.fresh);
      value.textContent = cloud.count
        ? `${cloud.count.toLocaleString()} 点`
        : "无数据";
      value.className = "lb-v" + (fresh ? " ok" : cloud.count ? " warn" : "");
      if (dot) dot.className = "lb-dot" + (fresh ? " ok" : cloud.count ? " warn" : "");
    }

    // 频率
    const rate = $("#lb-rate .lb-v");
    if (rate) {
      const hz = Number(cloud.hz || 0);
      rate.textContent = hz ? `${hz.toFixed(1)} Hz` : "—";
      rate.className = "lb-v" + (hz >= 5 ? " ok" : hz > 0 ? " warn" : "");
    }

    // 位姿
    const poseValue = $("#lb-pose .lb-v");
    if (poseValue) {
      if (pose.x !== undefined && pose.x !== null) {
        poseValue.textContent =
          `${Number(pose.x).toFixed(1)}, ${Number(pose.y).toFixed(1)}`;
        poseValue.className = "lb-v mono" + (pose.fresh ? " ok" : " warn");
      } else {
        poseValue.textContent = "—";
        poseValue.className = "lb-v mono";
      }
    }
  }

  // ── 服务监测与遥测 ────────────────────────────────────
  function renderServiceStatus(snapshot) {
    const locChip = $("#svc-loc");
    if (locChip) {
      const loc = snapshot.localization || {};
      const accepted = Boolean(loc.accepted);
      const fitness = Number(loc.fitness || 0);
      locChip.textContent = accepted
        ? `定位 ${fitness.toFixed(2)}`
        : loc.fitness
          ? `定位 ✗ ${fitness.toFixed(2)}`
          : "定位未启动";
      locChip.className = "svc-chip " + (accepted ? "up" : loc.fitness ? "down" : "");
    }

    // 进程与端口分开看：雷达/LIO 由后端进程表反映，其余看端口
    const processes = snapshot.processes || {};
    for (const [chipId, name, label] of [
      ["livox", "livox", "雷达"],
      ["lio", "fastlio", "LIO"],
    ]) {
      const chip = $("#svc-" + chipId);
      if (!chip) continue;
      const info = processes[name];
      const running = Boolean(info && info.returncode === null);
      chip.textContent = `${label} ${running ? "✓" : "✗"}`;
      chip.className = "svc-chip " + (running ? "up" : "down");
    }

    const services = snapshot.services || {};
    const map = {
      navweb: "nav_web",
      workbench: "workbench",
      rosbridge: "rosbridge",
      kpanel: "kpanel",
    };
    Object.entries(map).forEach(([chipId, name]) => {
      const chip = $("#svc-" + chipId);
      if (!chip) return;
      const state = String(services[name] || "");
      const listening = state.startsWith("listening");
      chip.textContent = `${name} ${listening ? "✓" : "✗"}`;
      chip.className = "svc-chip " + (listening ? "up" : "down");
    });
  }

  function renderLogs(snapshot) {
    const box = $("#log-box");
    if (!box) return;
    const logs = snapshot.logs || {};
    const names = Object.keys(logs);
    if (!names.length) {
      box.textContent = "暂无日志";
      return;
    }
    box.textContent = names
      .map((name) => `--- ${name} ---\n${logs[name]}`)
      .join("\n\n");
  }

  // ── 地图全屏预览 ──────────────────────────────────────
  // 桌面优先用原生 Fullscreen API；iOS Safari 不支持元素级全屏，
  // 退回到页面内放大的 body.map-fullscreen。两条路视觉一致。
  const viewport = $("#viewport");
  const fsButton = $("#toggle-fullscreen");

  function nativeFullscreenActive() {
    return document.fullscreenElement === viewport;
  }
  function inFullscreen() {
    return nativeFullscreenActive() || document.body.classList.contains("map-fullscreen");
  }
  function syncFullscreenButton() {
    const active = inFullscreen();
    fsButton.setAttribute("aria-pressed", active ? "true" : "false");
    fsButton.title = active ? "退出全屏预览（Esc）" : "全屏预览地图（F）";
    fsButton.setAttribute("aria-label", fsButton.title);
    const use = fsButton.querySelector("use");
    if (use) use.setAttribute("href", active ? "#collapse" : "#expand");
  }
  async function enterFullscreen() {
    if (viewport.requestFullscreen) {
      try {
        await viewport.requestFullscreen();
        syncFullscreenButton();
        return;
      } catch {
        /* 用户手势或策略拒绝时退回页面内放大 */
      }
    }
    document.body.classList.add("map-fullscreen");
    syncFullscreenButton();
  }
  async function exitFullscreen() {
    if (nativeFullscreenActive()) {
      try {
        await document.exitFullscreen();
      } catch {
        /* 忽略：下面统一清理页面内状态 */
      }
    }
    document.body.classList.remove("map-fullscreen");
    syncFullscreenButton();
  }
  function toggleFullscreen() {
    return inFullscreen() ? exitFullscreen() : enterFullscreen();
  }

  fsButton.onclick = toggleFullscreen;
  document.addEventListener("fullscreenchange", syncFullscreenButton);
  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && document.body.classList.contains("map-fullscreen")) {
      exitFullscreen();
      return;
    }
    // F 键切换全屏，但不要在输入框里触发
    const tag = (event.target.tagName || "").toLowerCase();
    if (event.key.toLowerCase() === "f" && !event.metaKey && !event.ctrlKey
        && tag !== "input" && tag !== "textarea") {
      event.preventDefault();
      toggleFullscreen();
    }
  });
  syncFullscreenButton();
  /**
   * 视图按场景区分，互不干扰：
   *   建图 → 只有「实时」（看雷达扫到了什么）
   *   导航 → 只有「点云」「栅格」（看地图与规划层）
   *   不把三种堆在一起，避免操作时选错。
   */
  function updateView() {
    if (!view3d) return;
    const mode = state.view || "map";

    view3d.setGroupVisible("map", mode === "map");
    view3d.setGroupVisible("scan", mode === "live");
    view3d.setGroupVisible("compare", mode === "map");

    if (mode === "grid") {
      applyLayers();
      view3d.setGroupVisible("grid", true);
    } else {
      view3d.setGroupVisible("grid", false);
    }

    // 切到实时但还没数据时，说明原因而不是留一片空白
    if (mode === "live" && !state.lastScan) {
      setStatus(
        state.stage >= 1 || state.locStarted
          ? "等待雷达数据…"
          : "实时视图需要先启动建图或定位",
      );
    }
  }

  /** 按场景显示对应的视图按钮。 */
  function syncViewButtons() {
    const scene = state.scene;
    $$("[data-view]").forEach((button) => {
      const owner = button.dataset.for || "nav";
      button.hidden = owner !== scene;
    });

    // 图层选择只对静态地图有意义，建图场景（只有实时扫描）用不到
    const layersButton = $("#layers-button");
    if (layersButton) layersButton.hidden = scene !== "nav";
    if (scene !== "nav") {
      const popover = $("#layers-popover");
      if (popover) popover.hidden = true;
      if (layersButton) layersButton.setAttribute("aria-expanded", "false");
    }

    // 「还没有加载地图」只属于导航场景；建图看的是实时点云
    if (scene === "map") setMapEmpty(false);
    else if (!state.projectName) setMapEmpty(true);
    // 建图场景没有「当前视图」的概念，固定实时
    if (scene === "map" && state.view !== "live") {
      state.view = "live";
    } else if (scene === "nav" && state.view === "live") {
      state.view = "map";
    }
    $$("[data-view]").forEach((b) => {
      const on = b.dataset.view === state.view;
      b.classList.toggle("selected", on);
      b.setAttribute("aria-pressed", String(on));
    });
  }

  /** 程序化切换视图（建图开始时自动切到实时用）。 */
  function setView(mode) {
    state.view = mode;
    // 实时视图不需要「未加载地图」遮罩
    if (mode === "live") setMapEmpty(false);
    $$("[data-view]").forEach((b) => {
      const on = b.dataset.view === mode;
      b.classList.toggle("selected", on);
      b.setAttribute("aria-pressed", String(on));
    });
    updateView();
  }
  $$("[data-view]").forEach(
    (b) =>
      (b.onclick = () => {
        state.view = b.dataset.view;
        $$("[data-view]").forEach((t) => {
          t.classList.toggle("selected", t === b);
          t.setAttribute("aria-pressed", String(t === b));
        });
        updateView();
      }),
  );
  $("#show-scan").onchange = () => {
    if (view3d) view3d.setGroupVisible("scan", $("#show-scan").checked);
  };
  $("#show-trail").onchange = () => {
    if (view3d) view3d.setGroupVisible("path", $("#show-trail").checked);
  };
  function closeLayers() {
    visible("#layers-popover", false);
    $("#layers-button").setAttribute("aria-expanded", "false");
  }
  $("#layers-button").onclick = () => {
    const on = $("#layers-popover").hidden;
    visible("#layers-popover", on);
    $("#layers-button").setAttribute("aria-expanded", String(on));
  };
  $("#layers-close").onclick = closeLayers;
  function updateLocal() {
    visible(
      "#local-view",
        inputChecked("#show-local", true) &&
        inputChecked("#avoidance", true) &&
        state.scene === "nav",
    );
  }
  $("#show-local").onchange = updateLocal;
  $("#avoidance").onchange = () => {
    if (state.localized || state.busy) {
      $("#avoidance").checked = state.controllerMode === "unified_scan";
      toast("请先结束定位，再切换避障模式。");
      return;
    }
    updateLocal();
  };
  $("#local-close").onclick = () => {
    $("#show-local").checked = false;
    updateLocal();
  };
  const expandLiveBar = async () => {
    $("#settings-dialog").showModal();
    if (!api) return;
    try {
      const snapshot = await api.status();
      renderServiceStatus(snapshot);
      renderLogs(snapshot);
    } catch (error) {
      console.info("[workbench] 详情读取失败", error);
    }
  };
  const expandButton = $("#lb-expand");
  if (expandButton) expandButton.onclick = expandLiveBar;

  $("#settings-button").onclick = async () => {
    $("#settings-dialog").showModal();
    // 打开时立刻刷一次，不用等下一个轮询周期
    if (!api) return;
    try {
      const snapshot = await api.status();
      renderServiceStatus(snapshot);
      renderLogs(snapshot);
    } catch (error) {
      console.info("[workbench] 日志读取失败", error);
    }
  };
  $("#speed").oninput = () => {
    $("#speed-value").textContent = Number($("#speed").value).toFixed(2);
    estimate();
    document.dispatchEvent(
      new CustomEvent("prototype:request", {
        detail: {
          transport: "ROS",
          topic: "/nav_speed_limit",
          type: "std_msgs/msg/Float32MultiArray",
          data: [Number($("#speed").value), 0.6],
        },
      }),
    );
  };
  $("#goal-yaw").onchange = () => {
    if (state.running || state.busy) {
      toast("停止导航后重新规划，终点朝向才会生效。");
      return;
    }
    state.pathReady = false;
    state.phase = "idle";
    renderNav();
    if (state.prepared) void planGoal();
  };
  $("#localization-backend").onchange = () => {
    if (state.localized || state.busy) {
      $("#localization-backend").value = state.backend;
      toast("请先结束定位。");
      return;
    }
    state.backend = $("#localization-backend").value;
  };
  $("#map-picker").onclick = () => {
    if (state.running || state.busy || state.stopped)
      return toast("请先结束当前操作。");
    // 打开时把当前选中项也标出来
    pendingProject = state.projectName;
    refreshProjects().then(async () => {
      renderProjectList();
      $("#project-load").disabled = !pendingProject;
    });
    $("#project-dialog").showModal();
  };

  $("#project-cancel").onclick = () => {
    pendingProject = state.projectName;
    $("#project-dialog").close();
  };

  $("#project-load").onclick = async () => {
    if (!pendingProject) return;
    const project = projectCache.find((p) => p.name === pendingProject);
    if (!project || !project.nav_ready) {
      return toast("该地图还没有完成打包");
    }
    clearPreparation();
    resetScanAccumulation();
    state.projectName = project.name;
    state.mapName = project.name;
    $("#current-map").textContent = project.name;
    $("#project-dialog").close();
    renderNav();
    setStatus("正在加载地图…");

    // 加载地图 + 点位 + 规划层
    await loadStaticMap();
    await loadPoses();
    setStatus(`已加载 ${project.name}，需重新定位`);
    toast(`已加载 ${project.name}`);
  };
  $("#save-pose").onclick = () => {
    if (!state.localized || state.stopped)
      return toast("请先确认有效定位，再暂存位置。");
    $("#settings-dialog").close();
    $("#name-input").value = "";
    visible("#name-error", false);
    $("#name-dialog").showModal();
  };
  $("#name-form").onsubmit = (event) => {
    event.preventDefault();
    const name = $("#name-input").value.trim();
    if (!name || /[\\/:*?"<>|]/.test(name) || name === "." || name === "..") {
      visible("#name-error", true);
      $("#name-input").focus();
      return;
    }
    const id = "saved-" + Date.now();
    goals[id] = { name, x: state.robot.x, y: state.robot.y };
    $("#start-pose").add(new Option(name, id));
    const button = document.createElement("button");
    button.className = "place";
    button.dataset.goal = id;
    button.setAttribute("aria-pressed", "false");
    const label = document.createElement("span");
    label.className = "row-content";
    const strong = document.createElement("strong");
    strong.textContent = name;
    const small = document.createElement("small");
    small.textContent = "仅本次会话";
    label.append(strong, small);
    const check = document.createElement("span");
    check.className = "selection-check";
    check.textContent = "✓";
    button.append(label, check);
    button.onclick = () => selectGoal(id, button);
    $("#places").insertBefore(button, $("#pick-goal"));
    $("#name-dialog").close();
    toast("已暂存到本次会话，刷新后清除。");
  };
  const mappingCopy = [
    ["先记录周围的空间", "开始后遥控机器人缓慢经过建图区域。", "开始建图"],
    ["正在记录空间", "结束后等待点云写入，再决定保留或放弃。", "结束建图"],
    [
      "检查本次点云",
      "保留前请确认地图完整，未处理的点云还不能导航。",
      "保留地图",
    ],
    ["整理已保留的点云", "预处理会生成新文件，并保留原始点云。", "处理点云"],
    ["先识别地面候选", "从本次处理的点云中提取候选平面。", "识别地面"],
    [
      "确认候选是地面",
      "候选可能是桌面或天花板，请对照地图目视确认。",
      "确认地面并找平",
    ],
    [
      "生成配套导航地图",
      "使用找平后的文件生成定位图、规划层及清单。",
      "生成导航地图",
    ],
    [
      "地图包已完成",
      "演示流程完成；实际结果仍需预览和完整性校验。",
      "新建另一张地图",
    ],
  ];
  function updateMapping() {
    const copy = mappingCopy[state.stage];
    $("#mapping-title").textContent = copy[0];
    $("#mapping-description").textContent = copy[1];
    $("#mapping-action").textContent = state.busy ? "处理中…" : copy[2];
    // 建图中（stage 1）只能点「结束建图」，其余阶段按各自条件
    $("#mapping-action").disabled =
      state.stopped ||
      state.busy ||
      (state.stage === 5 && !$("#ground-confirm").checked) ||
      (state.backendMode === "localizing");
    const active = state.stage <= 2 ? 0 : state.stage <= 6 ? 1 : 2;
    $$(".mapping-steps li").forEach((li, i) => {
      li.classList.toggle("current", i === active);
      li.classList.toggle("done", i < active);
    });
    // stage 2 = 录制完成待确认：主按钮让位给「保存地图 / 舍弃地图」
    const pending = state.stage === 2 && !state.busy;
    visible("#pending-actions", pending);
    const mainButton = $("#mapping-action");
    if (mainButton) mainButton.hidden = pending;
    visible("#ground-choice", state.stage === 5);
    $("#viewport").classList.toggle(
      "checking-ground",
      state.stage === 5 && state.scene === "map",
    );
    // 找平阶段自动显示栅格，便于对照地面
    if (view3d && state.scene === "map" && state.stage >= 5) {
      view3d.setGroupVisible("grid", true);
    }
    if (!state.stopped)
      setStatus(
        state.stage === 1
          ? "正在录制"
          : state.stage === 2
            ? "待保留地图"
            : state.stage === 7
              ? "地图包已生成"
              : "建图预览",
      );
  }
  async function mappingStep(
    action,
    data,
    message,
    next,
    method = "POST",
    path = "/api/action",
  ) {
    state.busy = true;
    state.operation = "map";
    updateMapping();
    let failed = "";
    try {
      const result = await call(action, data, message, method, path);
      // 以后端返回的实际结果推进，不靠本地设定
      applyMappingResult(action, result);
    } catch (error) {
      failed = error.message;
      toast(failed);
    } finally {
      state.busy = false;
      state.operation = "";
      updateMapping();
      // updateMapping 会写通用状态，成功时要把更具体的提示补回去
      if (failed) {
        setStatus("操作未完成，请重试");
      } else if (action === "start") {
        setStatus("建图中，等待雷达点云…");
      }
    }
  }

  /** 把后端返回值映射到本地的阶段与文件，失败时抛错中止流程。 */
  function applyMappingResult(action, result) {
    switch (action) {
      case "start":
        state.stage = 1;
        // 新一轮建图：清掉上一轮的累积点，避免新旧混在一起
        resetScanAccumulation();
        setView("live");
        // 视角调到能看清实时点云的位置，一次性
        if (view3d) view3d.resetView();
        setStatus("建图中，实时视图等待雷达数据…");
        break;
      case "finish":
        // 切回能看到全貌的视角
        if (view3d) view3d.resetView();
        // 后端已把点云归档到项目目录。这里**不直接进入预处理**，
        // 先让用户决定保存还是舍弃 —— 录坏了的图不该顺理成章往下走。
        if (result && result.project) {
          state.mappingName = result.project;
          state.mappingFile = result.file || "";
          state.projectName = result.project;
          const label = $("#mapping-name");
          if (label) label.textContent = result.project;
        }
        state.stage = 2;   // 待保留
        break;
      case "process":
        if (result && result.file) state.mappingFile = result.file;
        state.stage = 4;
        break;
      case "ground_propose": {
        const candidates = (result && result.candidates) || [];
        groundCandidates = candidates;
        fillGroundCandidates(candidates);
        state.candidateReady = candidates.length > 0;
        state.stage = 5;
        $("#ground-confirm").checked = false;
        showGroundCandidate();
        break;
      }
      case "level":
        if (result && result.file) state.mappingFile = result.file;
        state.candidateReady = false;
        state.stage = 6;
        break;
      case "package":
        state.stage = 7;
        break;
      default:
        break;
    }
  }

  /** 用后端返回的候选平面填充下拉框。 */
  function fillGroundCandidates(candidates) {
    const select = $("#ground-candidate");
    if (!select) return;
    select.innerHTML = "";
    if (!candidates.length) {
      select.append(new Option("没有找到候选平面", ""));
      return;
    }
    candidates.forEach((item, index) => {
      const tilt = Number(item.tilt).toFixed(1);
      const height = Number(item.height).toFixed(2);
      const count = Number(item.count).toLocaleString();
      select.append(
        new Option(
          `候选 ${index + 1} · 高度 ${height} m · 倾角 ${tilt}° · ${count} 点`,
          String(item.index),
        ),
      );
    });
  }
  $("#ground-confirm").onchange = updateMapping;
  $("#discard-map").onclick = async () => {
    if (state.busy || state.stopped || !api) return;
    if (!window.confirm("放弃会删除本次录制的地图，确认？")) return;
    try {
      await api.action("discard", { project: state.projectName });
      state.stage = 0;
      state.projectName = "";
      $("#mapping-name").textContent = "本次建图";
      clearMappingTraces();
      updateMapping();
      toast("已放弃，录制的点云已删除");
    } catch (error) {
      toast(error.message);
    }
  };

  /**
   * 清除上一轮建图的所有痕迹。
   *
   * 保存或丢弃后，实时点云、轨迹、机器人标记都该消失，3D 视图回到
   * 空状态 —— 否则用户会以为还在建图，或者把上一轮的残影当成新数据。
   */
  function clearMappingTraces() {
    resetScanAccumulation();
    if (!view3d) return;
    view3d.setTrajectory([]);
    view3d.clearRobotPose();
    view3d.clearStartPoseMarker();
    view3d.resetView();
    setMapEmpty(state.scene !== "map");
  }
  $("#mapping-action").onclick = async () => {
    if (state.stopped || state.busy) return;
    if (state.stage === 0) {
      clearPreparation();
      await mappingStep("start", {}, "启动建图服务…", 1);
      return;
    }
    if (state.stage === 1) {
      // 结束建图只是停止录制并把点云暂存，不在这里命名。
      // 命名放到「保存地图」时做，用户先看数据对不对再决定要不要。
      await mappingStep("finish", { name: STATE_TEMP_PROJECT_NAME },
                        "停止录制，暂存点云…", 2);
      return;
    }
    if (state.stage === 3) {
      await mappingStep(
        "process",
        { voxel: inputNumber("#sample", 0.05) },
        "处理点云，等待新文件…",
        4,
      );
      state.candidateReady = false;
      return;
    }
    if (state.stage === 4) {
      await mappingStep("ground_propose", {}, "识别地面候选…", 5);
      return;
    }
    if (state.stage === 5) {
      if (!state.candidateReady || !$("#ground-confirm").checked) return;
      await mappingStep(
        "level",
        {
          candidate: Number($("#ground-candidate").value),

        },
        "等待找平文件…",
        6,
      );
      state.candidateReady = false;
      return;
    }
    if (state.stage === 6) {
      await mappingStep(
        "package",
        {
          resolution: inputNumber("#resolution", 0.3),
          robot_radius: inputNumber("#robot-radius", 0.25),

        },
        "等待地图包生成与校验…",
        7,
      );
      return;
    }
    state.stage = 0;
    state.candidateReady = false;
    state.mappingFile = "";
    $("#ground-confirm").checked = false;
    updateMapping();
  };
  $$("[data-close]").forEach(
    (b) => (b.onclick = () => $("#" + b.dataset.close).close()),
  );
  $$("dialog").forEach((d) =>
    d.addEventListener("click", (event) => {
      if (event.target !== d) return;
      const r = d.getBoundingClientRect();
      if (
        event.clientX < r.left ||
        event.clientX > r.right ||
        event.clientY < r.top ||
        event.clientY > r.bottom
      )
        d.close();
    }),
  );
  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape") {
      setPicking(false);
      closeLayers();
    }
    if (
      event.code === "Space" &&
      state.running &&
      !/^(INPUT|TEXTAREA|SELECT|BUTTON)$/.test(event.target.tagName) &&
      !event.target.isContentEditable &&
      !$("dialog[open]")
    ) {
      event.preventDefault();
      stopNavigation();
    }
  });
  // 兜底：任何未捕获的异常都在状态栏提示，而不是静默失效。
  window.addEventListener("error", (event) => {
    console.error("[workbench] 未捕获异常", event.error || event.message);
    setStatus("界面出错：" + (event.message || "未知错误") + "，请刷新页面");
  });
  window.addEventListener("unhandledrejection", (event) => {
    console.error("[workbench] 未处理的 Promise 拒绝", event.reason);
    const message = event.reason && event.reason.message
      ? event.reason.message
      : String(event.reason);
    setStatus("操作失败：" + message);
  });

  // ── 启动 ──────────────────────────────────────────────
  initView3D();
  syncViewButtons();
  renderNav();
  refreshProjects().then(() => {
    renderProjectList();
    // 不自动加载地图：进去是空的，等用户选并点「加载地图」
  });
  $("#current-map").textContent = "未选择";
  // 空状态按当前场景决定：导航场景才提示「还没有加载地图」
  setMapEmpty(state.scene !== "map");
  startPolling();
  startCloudPolling();
  // 立刻拉一次，避免刷新后头一秒按钮状态是错的
  pollStatus();
  setStatus("正在连接后端与 rosbridge…");
})();
