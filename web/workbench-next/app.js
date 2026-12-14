/* Go2-W 工作台前端。
 *
 * 数据来源全部是真实后端与 ROS：
 * - 业务流程走 /api/action（api.js）
 * - 3D 渲染走 map3d.js，数据来自 /cloud_registered 与项目 PCD
 * - 位姿与路径走 rosbridge（rosbridge.js）
 */
import { MapView3D } from "./map3d.js?v=6";
import workbenchApi from "./api.js";
import { reconcileSession } from "./session.js?v=2";
import { canShowScanGrid, scanGridPositions, trackingLookahead } from "./local-preview.js?v=5";
import { RosBridge } from "./rosbridge.js";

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
    synchronizing: true,
    backendUnknown: false,
    shuttingDown: false,
    shutdownFailed: false,
    sessionHasServices: false,
    sessionLocksProject: false,
    sessionFailed: false,
    serverTransition: "",
    runtimeSession: null,
    goal: "",
    goalDraft: false,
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
    view: "map",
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
  let lastDiskCatalog = [];

  const projectFolder = (project) => project.folder || project.name;
  const findProject = (items, key) => items.find((p) => projectFolder(p) === key) ||
    items.find((p) => p.name === key);

  function followDiskProject(previous, key) {
    const old = findProject(previous, key);
    if (old?.directory_id) {
      return projectCache.find((p) => p.directory_id === old.directory_id);
    }
    return findProject(projectCache, key);
  }

  function diskPreviewKey(project, stage) {
    const file = project?.preview_files?.[stage];
    return JSON.stringify([project?.folder, stage, file?.file, file?.revision]);
  }

  function syncDiskProjects(projects, mappingCatalog = lastDiskCatalog) {
    if (!Array.isArray(projects) || state.busy || abortingMapping) return;
    const previous = lastDiskCatalog;
    const changed = JSON.stringify(projects) !== JSON.stringify(previous);
    projectCache = projects;
    lastDiskCatalog = projects;
    if (changed) {
      const select = $("#mapping-project");
      const picked = select?.value && followDiskProject(previous, select.value);
      if (pendingProject) {
        const pending = followDiskProject(previous, pendingProject);
        pendingProject = pending?.nav_ready ? projectFolder(pending) : "";
      }
      renderProjectList();
      if (select && picked) select.value = projectFolder(picked);
    }

    if (state.scene === "map" && mappingMode === "continue" && state.projectName &&
        !state.mappingBusy && ![1, 2].includes(state.stage)) {
      const old = findProject(mappingCatalog, state.projectName);
      const next = followDiskProject(mappingCatalog, state.projectName);
      if (!next || next.stage === "empty") {
        resetMappingSelection();
        $("#mapping-name").textContent = next ? "该项目没有可用点云" : "地图目录已删除或移走";
        updateMapping();
      } else {
        const currentStage = ({ 3: "raw", 4: "prepared", 5: "prepared", 6: "leveled", 7: "bundle" })[state.stage];
        if (next.stage !== currentStage || projectFolder(next) !== state.projectName ||
            (old && diskPreviewKey(old, currentStage) !== diskPreviewKey(next, next.stage))) {
          void adoptProjectStage(projectFolder(next));
        } else {
          $("#mapping-name").textContent = next.name;
        }
      }
    }

    const navLocked = state.sessionLocksProject || state.locStarted || state.prepared || state.running;
    const navKey = state.scene === "nav" ? state.projectName : navigationProjectName;
    if (navKey && !navLocked) {
      const old = findProject(previous, navKey);
      const next = followDiskProject(previous, navKey);
      navigationProjectName = next?.nav_ready ? projectFolder(next) : "";
      state.mapName = next?.nav_ready ? next.name : "";
      $("#current-map").textContent = state.mapName || "请选择地图";
      if (state.scene === "nav" && (!next?.nav_ready || navigationProjectName !== navKey ||
          (old && diskPreviewKey(old, "bundle") !== diskPreviewKey(next, "bundle")))) {
        state.projectName = navigationProjectName;
        clearPreparation();
        clearMappingTraces();
        void loadPoses();
        renderNav();
        if (state.projectName) {
          void loadStaticMap();
        } else {
          setStatus("所选地图已移走或导航包不完整，请重新选择地图");
        }
      }
    }
  }

  async function refreshProjects() {
    if (!api) return projectCache;
    try {
      const data = await api.projects();
      projectCache = data.projects || [];
    } catch (error) {
      toast("读取地图列表失败：" + error.message);
    }
    return projectCache;
  }

  /** 当前选中的项目。必须由用户显式选择，不做字符串猜测。 */
  async function currentProject() {
    
    if (!projectCache.length) await refreshProjects();
    if (!projectCache.length) throw new Error("没有可用的地图项目");
    const byName = findProject(projectCache, state.projectName);
    if (byName) {
      if (!byName.nav_ready && state.scene === "nav") {
        throw new Error(`「${byName.name}」还没有完成打包，不能用于导航`);
      }
      return byName.folder || byName.name;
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
    $("#project-load").disabled = !findProject(projectCache, pendingProject)?.nav_ready;
    if (!projectCache.length) {
      const empty = document.createElement("p");
      empty.className = "empty-hint";
      empty.textContent = "还没有地图项目，请先在「建图」里创建。";
      host.appendChild(empty);
      return;
    }
    projectCache.forEach((project) => {
      const button = document.createElement("button");
      button.dataset.project = projectFolder(project);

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
      check.hidden = projectFolder(project) !== (pendingProject || state.projectName);
      button.classList.toggle("selected", !check.hidden);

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
        pendingProject = projectFolder(project);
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
    const epoch = state.epoch;
    while (Date.now() < deadline) {
      if (epoch !== state.epoch) throw new Error("当前操作已取消");
      const snapshot = await requireApi().status();
      if (epoch !== state.epoch) throw new Error("当前操作已取消");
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
        return client.navExecute(data);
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
      if (!api || state.scene !== "map" || state.stage !== 1 || abortingMapping) return;
      try {
        const data = await api.request("/api/cloud");
        // 传感器停了之后后端仍会留着最后一帧，若照画会让人以为还在建图。
        // 建图/定位都没在跑时，收到数据也只清不画。
        const active = state.scene === "map"
          ? state.stage === 1 && !abortingMapping
          : state.locStarted || state.backendMode === "mapping";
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
    state.lastScan = { positions, count: points.length, frame, receivedAt: performance.now() };

    // 轨迹与当前位置一律用后端的里程计数据，不用点云中心。
    // 点云中心会被场景形状带偏（雷达扫到墙就偏），看起来就是乱飘。
    // 原工作台正是用 /Odometry 累积轨迹，位移超过 0.05m 记一点。

    // 建图开始后第一帧到了，把视角调到位（一次性），之后由用户自己控制
    if (firstFrame && state.scene === "map") {
      view3d.resetView();
    }

    renderScan();
    // 点云新鲜度由遥测区显示，不修改 ROS 节点状态。
  }

  /**
   * 用后端的里程计数据驱动 3D 里的机体位置与轨迹。
   *
   * 照原工作台：trajectory 是后端从 /Odometry 累积的米制坐标，
   * pose 是当前位姿。前端不做任何插值或加工，直接画。
   */
  function applyLivePoseAndTrail(snapshot) {
    if (!view3d) return;
    if ((state.scene === "map" && (state.stage !== 1 || abortingMapping)) ||
        (state.scene === "nav" && !state.localized)) {
      view3d.clearRobotPose();
      view3d.setTrajectory([]);
      return;
    }

    const odom = state.scene === "nav" ? snapshot.map_pose : snapshot.odometry;
    const active = state.backendMode === "mapping"
      || state.backendMode === "localizing";

    if (odom && odom.fresh) {
      state.livePose = { x: odom.x, y: odom.y, z: odom.z, yaw: odom.yaw };
      showRobot(odom.x, odom.y, odom.z, odom.yaw);
    } else if (!active || state.scene === "nav") {
      // 建图/定位都结束了，机器人标记该跟着一起消失
      state.livePose = null;
      view3d.clearRobotPose();
    }

    const trail = (state.scene === "nav" ? snapshot.map_trajectory : snapshot.trajectory) || [];
    if (trail.length) view3d.setTrajectory(trail);
    else if (!active || state.scene === "nav") view3d.setTrajectory([]);
  }

  /**
   * 显示实时扫描：累积显示，照原工作台的做法。
   * 单帧只有几百点，直接覆盖画看起来像空的；累积起来才能看出走过的区域。
   */
  function renderScan(append = true) {
    if (!view3d || !state.lastScan || state.scene !== "map") return;
    const { positions } = state.lastScan;

    // 累积原始 camera_init 点，显示时统一应用最新定位变换。
    // 否则每帧用不同变换累积，会出现无法消除的错层/倾斜残影。
    const acc = state.accumulatedScan;
    if (append) acc.push(new Float32Array(positions));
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
    view3d.setGroupVisible("scan", state.view === "live");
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
  let previewGeneration = 0;
  let previewController = null;
  let previewStage = "raw";
  let mappingGeneration = 0;
  let abortingMapping = false;
  let activeMappingRequest = null;
  let activeMappingAction = "";

  async function loadPreview(stage = previewStage) {
    if (!api || !view3d) return;
    previewStage = stage;
    const generation = ++previewGeneration;
    if (previewController) previewController.abort();
    const controller = new AbortController();
    previewController = controller;
    const timeout = setTimeout(() => controller.abort(), 45000);
    const project = state.projectName;
    const info = $("#preview-info");
    $("#preview-retry").hidden = true;
    info.className = "preview-info";
    info.textContent = "加载中…";

    try {
      // 手机只接收抽稀预览，不下载原始 PCD；原图不变。
      const files = {
        raw: "01_raw/scans.pcd", prepared: "02_prepared/prepared.pcd",
        leveled: "03_leveled/localization.pcd", bundle: "04_bundle/localization.pcd",
      };
      const entry = findProject(projectCache, project);
      const file = entry?.preview_files?.[stage]?.file || files[stage];
      if (!file) throw new Error("未知预览阶段");
      const data = await api.request(
        `/api/preview?file=${encodeURIComponent(project + "/" + file)}`,
        { signal: controller.signal },
      );
      const points = data.points || [];
      const positions = new Float32Array(points.length * 3);
      points.forEach((point, index) => positions.set(point, index * 3));
      const parsed = { positions, count: points.length };
      if (generation !== previewGeneration || project !== state.projectName) return;
      view3d.setStaticCloud(parsed);
      view3d.clearCompareCloud();
      setView("map");
      setMapEmpty(false);
      view3d.resetView();

      const text = `${entry?.name || project.replace(/^\d{4}-\d{2}-\d{2}[_ -]+(?=\S)/, "")} · ${stage} · 预览 ${parsed.count.toLocaleString()} / 全图 ${Number(data.count).toLocaleString()} 点`;

      info.textContent = text;
      if (stage === "bundle") await loadLayers();
      updateView();
    } catch (error) {
      if (generation !== previewGeneration) return;
      info.className = "preview-info warn";
      info.textContent = "文件已保留，预览加载失败：" +
        (error.name === "AbortError" ? "加载超时，请重试" : error.message);
      $("#preview-retry").hidden = false;
    } finally {
      clearTimeout(timeout);
      if (previewController === controller) previewController = null;
    }
  }

  // ── 建图入口：新建 / 处理已有 ─────────────────────────
  let mappingMode = "new";
  let mappingProjectName = "";
  let detachedMappingCatalog = [];
  let navigationProjectName = "";

  function renderMappingProjects() {
    const select = $("#mapping-project");
    if (!select) return;
    const current = select.value;
    select.innerHTML = "";
    // 能继续处理的项目：新格式且未到 bundle 阶段，或已完成但想重做
    const usable = projectCache.filter((p) => !p.legacy && p.stage !== "empty");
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
      select.append(new Option(`${project.name} · ${stageText}`, project.folder || project.name));
    });
    if (current && usable.some((p) => (p.folder || p.name) === current)) select.value = current;
  }

  function setMappingMode(mode) {
    if (state.busy || state.stage === 1 || state.stage === 2) return;
    clearMappingTraces();
    mappingMode = mode;
    $$("[data-mapmode]").forEach((b) => {
      b.classList.toggle("selected", b.dataset.mapmode === mode);
    });
    const row = $("#mapping-project-row");
    if (row) row.hidden = mode !== "continue";

    resetMappingSelection();
    if (mode === "continue") renderMappingProjects();
    updateMapping();
  }

  /** 按项目已有阶段跳到对应步骤，避免重复处理。 */
  async function adoptProjectStage(name) {
    const project = projectCache.find((p) => (p.folder || p.name) === name);
    if (!project || project.stage === "empty") return;
    resetMappingSelection();
    state.projectName = project.folder || project.name;
    $("#mapping-name").textContent = project.name;
    // raw=0 已录制待预处理 → 3；prepared=4；leveled=6；bundle=7
    state.stage = { raw: 3, prepared: 4, leveled: 6, bundle: 7 }[project.stage] ?? 0;
    state.mappingFile = project.pcd || "";
    updateMapping();
    void loadPreview(project.stage);
  }

  function resetMappingSelection() {
    clearMappingTraces();
    state.stage = 0;
    state.projectName = "";
    mappingProjectName = "";
    state.mappingFile = "";
    state.candidateReady = false;
    groundCandidates = [];
    $("#ground-confirm").checked = false;
    $("#mapping-name").textContent = mappingMode === "continue" ? "尚未加载项目" : "新建地图";
  }

  $$("[data-mapmode]").forEach((button) => {
    button.onclick = () => setMappingMode(button.dataset.mapmode);
  });
  $("#mapping-project").onchange = () => {
    if (state.busy || abortingMapping) return;
    resetMappingSelection();
    updateMapping();
  };
  $("#mapping-project-load").onclick = async () => {
    if (state.busy || abortingMapping || mappingMode !== "continue") return;
    const name = $("#mapping-project").value;
    if (!name) return toast("请先选择项目");
    state.busy = true;
    ++mappingGeneration;
    resetMappingSelection();
    updateMapping();
    try {
      await refreshProjects();
      if (!projectCache.some((p) => (p.folder || p.name) === name)) {
        throw new Error("项目不存在，请重新选择");
      }
      await adoptProjectStage(name);
    } catch (error) {
      toast(error.message);
    } finally {
      state.busy = false;
      updateMapping();
    }
  };

  // ── 地面候选高亮 ──────────────────────────────────────
  let groundCandidates = [];

  /** 把选中的候选平面画成绿色，便于目视确认是不是地面。 */
  function showGroundCandidate() {
    if (!view3d) return;
    const index = Number($("#ground-candidate").value);
    const candidate = groundCandidates.find((item) => Number(item.index) === index);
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

  $("#ground-candidate").onchange = () => {
    $("#ground-confirm").checked = false;
    showGroundCandidate();
    updateMapping();
  };

  // ── keep / discard ────────────────────────────────────
  $("#keep-map").onclick = async () => {
    if (!api || state.busy || abortingMapping || state.stage !== 2) return;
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
      void loadPreview("raw");
      await refreshProjects();
      toast(`已保存为「${name.trim()}」`);
      setStatus("点云已保存，下一步：预处理");
    } catch (error) {
      toast(error.message);
    } finally {
      state.busy = false;
      updateMapping();
    }
  };

  $("#preview-retry").onclick = () => loadPreview();

  // ── 规划层 ────────────────────────────────────────────
  const LAYER_IDS = ["traversable", "preblocked", "risk", "occupied"];
  let layersCache = null;
  let layersResolution = 0.3;

  /** 读取项目规划层。打包后才存在，失败不报错，只是没有可叠加的层。 */
  async function loadLayers() {
    if (!api || !view3d) return;
    const generation = previewGeneration;
    try {
      const project = await currentProject();
      const data = await api.layers(project);
      if (generation !== previewGeneration) return;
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
    view3d.setGroupVisible("grid", state.view === "grid" && LAYER_IDS.some((n) => {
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
    const generation = ++previewGeneration;
    const selected = state.projectName;
    const scene = state.scene;
    try {
      const project = await currentProject();
      const parsed = await RosBridge.fetchPcd(
        `/api/map.pcd?project=${encodeURIComponent(project)}`,
      );
      if (generation !== previewGeneration || selected !== state.projectName || scene !== state.scene) return;
      view3d.setStaticCloud(parsed);
      view3d.resetView();
      setMapEmpty(false);
      await loadLayers();
      toast(`已加载地图：${parsed.count.toLocaleString()} 点`);
    } catch (error) {
      if (generation === previewGeneration) toast("加载地图失败：" + error.message);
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

    const yaw = point.yaw ?? state.robot.yaw;
    const goal = { x: point.x, y: point.y, z: point.z ?? 0, yaw };
    if (point.dragging) {
      view3d?.setGoalMarker(goal);
      return;
    }
    state.goalPoint = goal;
    state.goal = "picked";
    state.goalDraft = true;
    state.pathReady = false;
    state.phase = "idle";
    goals.picked = { name: "地图选点", ...state.goalPoint };
    renderNav();
    setStatus(`已选目的地 (${point.x.toFixed(2)}, ${point.y.toFixed(2)})，朝向 ${headingDegrees(yaw)}，请点击规划路径`);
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
      yaw: p.yaw,
    };
  }

  function headingDegrees(yaw) {
    return `${Math.round(Number(yaw) * 180 / Math.PI)}°`;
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
    state.mapToOdom = null;
    resetScanAccumulation();
    state.prepared = false;
    state.pathReady = false;
    state.goal = "";
    state.goalDraft = false;
    state.goalPoint = null;
    delete goals.picked;
    state.busy = false;
    state.operation = "";
    state.phase = "idle";
    setPicking(false);
    renderNav();
  }
  async function prepareLocalization() {
    const epoch = state.epoch;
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
          // 点击的是地面，IMU/body 高度由后端按地面 + 安装高度补齐。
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
      if (epoch !== state.epoch) return;
      state.locStarted = true;
      renderNav();
      // 必须等后端报告定位有效，不能只看请求成功
      await waitFor(
        (s) => (s.localization && s.localization.accepted) || s.mode === "idle",
        { timeout: 30000 },
      );
      if (epoch !== state.epoch) return;
      // 定位算法给出 accepted 就算通过，不再要求人工勾选核对
      const finalStatus = await api.status();
      if (epoch !== state.epoch) return;
      state.localized = Boolean(
        finalStatus.localization && finalStatus.localization.accepted,
      );
      if (state.localized) {
        setStatus("定位已通过，可以开始导航");
      } else {
        setStatus("定位尚未通过，请检查初值或换个位置");
      }
    } catch (error) {
      if (epoch !== state.epoch) return;
      state.localized = false;
      toast(error.message);
      setStatus(state.locStarted ? "定位仍在运行但尚未通过，请查看原因或关闭定位" : "定位启动未完成，请重试");
    } finally {
      if (epoch !== state.epoch) return;
      state.busy = false;
      state.operation = "";
      renderNav();
    }
  }
  function selectedGoalPayload() {
    if (!state.goal) throw new Error("请先选择目的地点位，或在地图上选点");
    if (state.goal === "picked") {
      const point = state.goalPoint;
      if (!point || !Number.isFinite(point.x) || !Number.isFinite(point.y)) {
        throw new Error("地图目标点无效，请重新选点");
      }
      const goal = mapPose(point);
      if (![goal.x, goal.y, goal.z, goal.yaw].every(Number.isFinite)) {
        throw new Error("目标坐标无效，请重新选点");
      }
      return goal;
    }
    if (!poseCache.some((pose) => pose.id === state.goal)) {
      throw new Error("目的地点位不属于当前地图，请重新选择");
    }
    return { pose_id: state.goal };
  }

  function hasSelectedGoal() {
    try { selectedGoalPayload(); return true; }
    catch { return false; }
  }

  function plannedRoute(snapshot) {
    const path = snapshot.path;
    const goal = snapshot.session?.navigation?.goal;
    if (!goal || path?.frame_id !== "map" || !Array.isArray(path.points) || path.points.length < 2) return [];
    if (!path.points.every((p) => Array.isArray(p) && p.length >= 3 && p.slice(0, 3).every(Number.isFinite))) return [];
    const end = path.points[path.points.length - 1];
    if (Math.hypot(end[0] - goal.x, end[1] - goal.y) > 0.5) return [];
    if (Number.isFinite(path.last_yaw) && Number.isFinite(goal.yaw)) {
      const delta = path.last_yaw - goal.yaw;
      if (Math.abs(Math.atan2(Math.sin(delta), Math.cos(delta))) > Math.PI / 36) return [];
    }
    return path.points;
  }

  async function planGoal() {
    if (!state.prepared || state.stopped || state.busy) return;
    let goal;
    try { goal = selectedGoalPayload(); }
    catch (error) {
      state.pathReady = false;
      renderNav();
      toast(error.message);
      setStatus(error.message);
      return;
    }
    const epoch = state.epoch;
    state.goalDraft = true;
    state.pathReady = false;
    state.busy = true;
    state.operation = "plan";
    state.phase = "idle";
    renderNav();
    let reasons = [];
    try {
      const submitted = await call("nav_goal", goal, "正在规划路径…");
      if (epoch !== state.epoch) return;
      if (!submitted?.run_id || !Number.isInteger(submitted.goal_revision)) {
        throw new Error("当前工作台后端仍是旧版，结束导航并重启后端后再试");
      }
      const snapshot = await waitFor((s) => {
        const nav = s.session?.navigation;
        if (!nav?.plan) throw new Error("后端未提供规划状态，请重启工作台后端");
        if (nav.run_id !== submitted.run_id || nav.goal_revision > submitted.goal_revision) {
          throw new Error("导航会话或目标已在另一客户端变更");
        }
        if (nav.goal_revision !== submitted.goal_revision) return false;
        if (nav.plan.state === "failed" || nav.plan.state === "cancelled") {
          throw new Error(nav.plan.reason);
        }
        reasons = nav.readiness?.reasons || [];
        return nav.plan.preview && plannedRoute(s).length >= 2;
      }, { timeout: 16000 });
      if (epoch !== state.epoch) return;
      state.goalDraft = false;
      applyRuntimeSnapshot(snapshot);
      state.progress = 0;
      setStatus(state.pathReady
        ? "路径已显示在预览中，可开始行走或重新选点"
        : isScanPreview() ? "已显示全局路径；右下角查看 SCAN 局部轨迹（不行走）"
          : "路径已显示在预览中；暂不可执行，请查看导航状态");
    } catch (error) {
      if (epoch !== state.epoch) return;
      state.pathReady = false;
      const detail = error.message.startsWith("等待超时") && reasons.length ? reasons.join("；") : error.message;
      setStatus("未取得路径：" + detail + "。可重新选点或重试规划。");
      toast(detail);
    } finally {
      if (epoch !== state.epoch) return;
      state.busy = false;
      state.operation = "";
      renderNav();
    }
  }
  async function startNavigation() {
    $("#confirm-dialog").close();
    if (state.stopped || state.busy || !state.localized || !state.pathReady)
      return;
    const epoch = state.epoch;
    state.busy = true;
    state.operation = "nav";
    renderNav();
    try {
      await call("nav_execute", state.executionToken || {}, "执行请求已提交，等待控制器…");
      const snapshot = await call(null, {}, "等待控制器反馈运行状态…", "GET", "/api/status");
      if (epoch !== state.epoch) return;
      applyRuntimeSnapshot(snapshot);
      setStatus("执行请求已提交，运行状态以后端控制反馈为准");
    } catch (error) {
      if (epoch !== state.epoch) return;
      state.pathReady = false;
      toast(error.message);
      setStatus("执行未确认，请重新规划");
    } finally {
      if (epoch !== state.epoch) return;
      state.busy = false;
      state.operation = "";
      renderNav();
    }
  }
  async function stopNavigation(reached = false) {
    if (!reached) {
      try { await requireApi().navStop(); }
      catch (error) { toast("停车请求失败：" + error.message); return; }
    }
    stopAnimation();
    state.pathReady = false;
    state.phase = reached ? "arrived" : "idle";
    setStatus(reached ? "已到达" : "停车请求已发送，等待反馈；需重新规划");
    renderNav();
    await pollStatus();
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
    const distance = state.goalDraft ? 0 : state.distance || routeLength(state.route);
    const trip = $("#trip-distance");
    const time = $("#trip-time");
    if (!trip) return;
    if (!distance) {
      trip.textContent = "尚未规划";
      if (time) time.textContent = "";
      return;
    }
    trip.textContent = `${distance.toFixed(1)} m`;
    if (time) time.textContent = !state.pathReady && !state.running
      ? state.runtimeSession?.navigation?.motion_test?.scan_drive ? "全局参考路线已保留" : "路线仅供预览"
      : `约 ${Math.max(1, Math.round(distance / speed))} 秒`;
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
          : state.pathReady || (state.route.length >= 2 && !state.goalDraft)
            ? "已规划"
            : "无";
    }
  }

  /** 界面状态总入口。任何状态变化最后都调它，保证显示一致。 */
  function renderNav() {
    const localized = state.localized;
    const gated = $("#nav-gated");
    if (gated) gated.setAttribute("aria-disabled", localized ? "false" : "true");

    const navState = state.runtimeSession?.navigation;
    const waitingForScan = navState?.motion_test?.scan_drive && !navState.motion_test.direct_drive &&
      navState.plan?.state === "ready" &&
      navState.execution_state !== "test_ended" && !state.goalDraft && !state.pathReady && !state.running;
    const navigate = $("#navigate");
    if (navigate) {
      // 按流程给出当前该做什么，避免用户不知道下一步点哪
      navigate.textContent = state.synchronizing ? "正在同步后端…"
        : state.shuttingDown ? "正在结束导航…"
        : state.backendUnknown ? "后端状态未知"
        : state.sessionFailed ? "服务异常，请结束后重试"
        : state.running
        ? "停止导航"
        : state.phase === "arrived"
          ? "已到达"
          : !localized
            ? "准备定位"
            : !state.prepared
              ? "开始导航"
              : !hasSelectedGoal()
                ? "请先选择目的地"
                : state.operation === "plan"
                ? "正在规划…"
                : isScanPreview() && state.runtimeSession?.navigation?.plan?.preview && !state.goalDraft
                  ? "重新规划预览"
                  : waitingForScan
                    ? "等待行走就绪"
                    : !state.pathReady
                      ? "规划路径"
                    : state.runtimeSession?.navigation?.motion_test?.configured &&
                      !state.runtimeSession.navigation.motion_test.scan_drive ? "开始低速联调" : "开始行走";
      navigate.disabled = Boolean(waitingForScan) || state.stopped || state.busy || state.synchronizing || state.backendUnknown ||
        state.shuttingDown || state.shutdownFailed || state.sessionFailed || Boolean(state.serverTransition) || state.phase === "arrived" ||
        (state.localized && state.prepared && !state.running && (!hasSelectedGoal() || state.picking));
    }

    // 目的地只在导航栈起来后才可选；规划出路径后要先能重选
    const goalBlocked = !state.prepared || state.busy || state.running || state.synchronizing || state.backendUnknown ||
      state.shuttingDown || state.shutdownFailed;
    const pickGoal = $("#pick-goal");
    const goal = state.goal === "picked" ? state.goalPoint : goals[state.goal];
    if (pickGoal) {
      pickGoal.disabled = goalBlocked;
      pickGoal.lastElementChild.textContent = goal ? "重新选点" : "在地图上选点";
    }
    const continuousScan = state.runtimeSession?.navigation?.motion_test?.scan_drive;
    $("#scan-preview-option").hidden = Boolean(continuousScan);
    $("#avoidance-option").hidden = !continuousScan;
    const avoidance = $("#avoidance-enabled");
    avoidance.disabled = !continuousScan || state.prepared || state.busy;
    if (state.prepared) {
      avoidance.checked = !navState?.motion_test?.direct_drive;
    } else if (avoidance.dataset.activeSession === "true") {
      avoidance.checked = true;
    }
    avoidance.dataset.activeSession = String(state.prepared);
    $("#avoidance-hint").textContent = (avoidance.checked
      ? "使用 SCAN 局部避障" : "直跟全局路线，不会绕开新障碍") +
      (state.prepared ? " · 结束导航后可切换" : "");
    $("#scan-preview-mode").disabled = state.prepared || state.busy || Boolean(continuousScan);
    if (continuousScan) $("#scan-preview-mode").checked = false;
    else if (state.prepared) $("#scan-preview-mode").checked = isScanPreview();
    updateScanGrid();
    if (view3d) {
      const showGoal = state.scene === "nav" && state.prepared && goal &&
        [goal.x, goal.y, goal.z, goal.yaw].every(Number.isFinite);
      view3d.setGoalMarker(showGoal ? goal : null);
      view3d.setPath(showGoal && !state.goalDraft ? state.route : []);
    }

    const endButton = $("#end-navigation");
    if (endButton) {
      endButton.hidden = !(state.sessionHasServices || state.prepared || state.locStarted ||
        state.shuttingDown || state.shutdownFailed || state.backendUnknown);
      endButton.disabled = state.shuttingDown;
      endButton.textContent = state.shuttingDown ? "正在结束导航…" :
        state.shutdownFailed ? "重试结束导航" : "结束导航 · 关闭托管服务";
    }

    const sessionNote = $("#navigation-session-status");
    if (sessionNote) {
      const shutdown = state.runtimeSession?.shutdown;
      const nav = state.runtimeSession?.navigation;
      const plan = nav?.plan;
      const radiusNote = state.prepared && Number.isFinite(nav?.robot_radius)
        ? `（规划半径 ${nav.robot_radius} m）` : "";
      sessionNote.textContent = state.backendUnknown ? "后端状态未知，禁止执行；结束请求失败不代表机器人已停车。"
        : state.synchronizing ? "正在恢复后台会话，不会自动重发目标或执行指令。"
        : state.shuttingDown ? "正在关闭：" + (shutdown?.step || "请求处理中")
        : state.shutdownFailed ? "关停未完成：" + [...(shutdown?.remaining || []), ...(shutdown?.errors || [])].join("；")
        : shutdown?.state === "completed" ? "托管服务已关闭。" + (shutdown.warnings || []).join("；")
        : state.sessionFailed ? "任务进程已异常退出，请结束导航清理残留后重试。"
        : state.serverTransition ? "后台正在执行：" + state.serverTransition
        : state.runtimeSession?.navigation?.execution_state === "unknown" ? "控制器状态未知，执行已禁用；可请求停止或结束导航。"
        : state.prepared && !plan ? "工作台后端版本过旧，结束会话后请重启后端。"
        : nav?.execution_state === "test_ended" ? nav.motion_test?.reason || "联调已结束，请重新规划"
        : state.prepared && !state.goalDraft && plan?.preview && !state.pathReady && !isScanPreview()
          ? (nav.readiness?.reasons || []).join("；") || plan.reason + radiusNote
        : state.prepared && !state.goalDraft && plan?.state !== "idle" ? plan.reason + radiusNote
        : state.prepared ? "目的地和规划路径在点云、栅格预览中共用" + radiusNote + "。" : "";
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

  $("#avoidance-enabled").onchange = renderNav;
  $("#navigate").onclick = async () => {
    if (state.stopped || state.busy || state.synchronizing || state.backendUnknown || state.shuttingDown) return;
    if (state.running) {
      stopNavigation();
      return;
    }
    if (!state.localized) {
      await prepareLocalization();
      return;
    }
    if (!state.prepared) {
      // 这里只启动规划服务，后端保持运动输出禁用；行走仍须单独确认。
      await startNavigationService();
      return;
    }
    if (isScanPreview() || !state.pathReady) {
      await planGoal();
      return;
    }
    if (state.distance < 0.15) return toast("已在目标附近，请选择其他目的地。");
    $("#confirm-goal").textContent = goals[state.goal].name;
    const motion = state.runtimeSession?.navigation?.motion_test;
    $("#confirm-motion-note").textContent = motion?.direct_drive
      ? "机器人将直接跟踪全局路线，不会绕开新障碍。请确认测试区域净空。"
      : motion?.scan_drive
      ? "机器人将连续跟踪 SCAN 局部轨迹，请确认场地安全并保持实体急停可用。"
      : motion?.configured ? "机器人将低速移动最多 1.5 秒，请确认周围净空并保持实体急停可用。"
        : "机器人将沿规划路径行走，请保持实体急停可用。";
    state.executionToken = {
      server_id: state.runtimeSession?.server_id,
      run_id: state.runtimeSession?.navigation?.run_id,
      goal_revision: state.runtimeSession?.navigation?.goal_revision,
    };
    $("#confirm-dialog").showModal();
  };
  $("#confirm-start").onclick = startNavigation;
  $("#end-navigation").onclick = async () => {
    if (state.shuttingDown) return;
    if (!window.confirm("结束导航？将先请求停车，再关闭本工作台托管的导航、定位、LIO、雷达和 rosbridge。\n保留地图、Web 后端和 ROS 监测节点，不关闭外部手动节点。")) return;
    ++state.epoch;
    state.busy = false;
    state.pathReady = false;
    state.shuttingDown = true;
    renderNav();
    try {
      await requireApi().shutdownNavigation();
      await pollStatus();
    } catch (error) {
      state.shuttingDown = false;
      state.shutdownFailed = true;
      toast("结束请求未确认：" + error.message);
      setStatus("不能确认节点已关闭，请重试或检查后端，必要时使用实体急停");
      renderNav();
    }
  };
  async function startNavigationService() {
    if (state.stopped || state.busy || state.shuttingDown || state.backendUnknown) return;
    const epoch = state.epoch;
    state.localized = true;
    state.busy = true;
    state.operation = "nav";
    renderNav();
    try {
      const continuous = state.runtimeSession?.navigation?.motion_test?.scan_drive;
      state.controllerMode = continuous && !inputChecked("#avoidance-enabled", true) ? "unified_direct" :
        continuous || inputChecked("#scan-preview-mode", false) ? "unified_scan" : "unified";
      await call(
        "start_nav",
        { controller_mode: state.controllerMode },
        "启动导航服务，保持指令桥禁用…",
      );
      if (epoch !== state.epoch) return;
      state.prepared = true;
    } catch (error) {
      if (epoch !== state.epoch) return;
      state.prepared = false;
      toast(error.message);
      setStatus("导航服务未启动：" + error.message);
    } finally {
      if (epoch !== state.epoch) return;
      state.busy = false;
      state.operation = "";
      renderNav();
    }
    if (state.prepared && hasSelectedGoal()) await planGoal();
    else if (state.prepared) setStatus("导航栈已启动，请选择目的地点位或在地图上选点");
  };
  function selectGoal(id, button) {
    if (state.stopped || state.busy || state.shuttingDown || state.backendUnknown) return toast("请先完成当前操作。");
    if (state.running) return toast("请先停止导航。");
    state.goal = id;
    state.goalDraft = true;
    state.pathReady = false;
    state.phase = "idle";
    setPicking(false);
    $$(".place").forEach((b) => {
      b.classList.toggle("selected", b === button);
      b.setAttribute("aria-pressed", String(b === button));
    });
    renderNav();
    setStatus(state.prepared ? "已选目的地，请点击规划路径" : "请先准备定位");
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
      if (scene === "map" && state.sessionLocksProject) return toast("请先结束导航/定位会话，再进入建图操作");
      if (state.stopped || state.busy) return toast("请先完成当前操作。");
      if (state.running) return toast("请先停止导航。");
      if ([1, 2].includes(state.stage))
        return toast("请先结束建图并保留或放弃点云。");
    }
    if (!force) clearPreparation();
    // 两页共用渲染器，但不共用项目选择与异步加载生命周期。
    if (state.scene === "map") {
      mappingProjectName = state.projectName;
      detachedMappingCatalog = projectCache;
    } else navigationProjectName = state.projectName;
    clearMappingTraces();
    state.projectName = scene === "map" ? mappingProjectName : navigationProjectName;
    state.scene = scene;
    if (scene === "nav") state.view = "map";
    $$("[data-scene]").forEach((b) => {
      b.classList.toggle("selected", b.dataset.scene === scene);
      b.setAttribute("aria-pressed", String(b.dataset.scene === scene));
    });
    $$("[data-panel]").forEach((p) => (p.hidden = p.dataset.panel !== scene));
    syncViewButtons();
    updateView();
    if (scene === "map") {
      updateMapping();
      const generation = previewGeneration;
      if (mappingMode === "continue") syncDiskProjects(projectCache, detachedMappingCatalog);
      if (generation === previewGeneration && state.projectName && state.stage > 1) {
        loadPreview(state.stage <= 3 ? "raw" : state.stage <= 5 ? "prepared" : state.stage === 6 ? "leveled" : "bundle");
      }
    } else {
      renderNav();
      if (state.projectName) loadStaticMap();
      setStatus("请先准备定位");
    }
  }
  $$("[data-scene]").forEach(
    (b) => (b.onclick = () => setScene(b.dataset.scene)),
  );
  $("#emergency").onclick = () => {
    if (state.stopped) return;
    intent("nav_stop");
    if (api) void api.action("stop_motion").catch((error) => toast("停车请求失败：" + error.message));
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
    if (notice) notice.textContent = "按下定目的地，拖动定机头朝向；轻点沿用当前机头朝向";
    if (state.stopped || state.busy) return toast("请先完成当前操作。");
    if (state.running) return toast("请先停止导航。");
    state.pickTarget = "goal";
    const finish = $("#finish-pick");
    if (finish) finish.hidden = true;
    setPicking(true);
    renderNav();
  };
  $("#cancel-pick").onclick = () => {
    state.pickTarget = "";
    setPicking(false);
    renderNav();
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
    reason: $("#loc-reason"),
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
        goals[pose.id] = { name: pose.name, x: pose.x, y: pose.y, z: pose.z || 0, yaw: pose.yaw ?? 0 };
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
          `x ${Number(pose.x).toFixed(2)}  y ${Number(pose.y).toFixed(2)}  朝向 ${headingDegrees(pose.yaw ?? 0)}`;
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
        `x ${Number(pose.x).toFixed(2)}  y ${Number(pose.y).toFixed(2)}  ${z}  朝向 ${headingDegrees(pose.yaw ?? 0)}`;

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
    const selected = state.projectName;
    const scene = state.scene;
    try {
      const project = await currentProject();
      const data = await api.poses(project);
      if (selected !== state.projectName || scene !== state.scene) return;
      poseCache = data.poses || [];
      poseStale = Boolean(data.stale);
    } catch (error) {
      if (selected !== state.projectName || scene !== state.scene) return;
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
    const confirmed = state.localized && !state.shuttingDown && !state.backendUnknown;

    if (confirmed) {
      setBadge("定位通过", "ok");
    } else if (state.locStarted) {
      setBadge("匹配中", "warn");
    } else if (state.busy && state.operation === "nav") {
      setBadge("启动中", "warn");
    } else {
      setBadge("未启动", "");
    }

    locUI.startBtn.hidden = state.locStarted || state.localized;
    locUI.stopBtn.hidden = !state.locStarted && !state.localized;
    locUI.startBtn.disabled = state.busy || state.synchronizing || state.backendUnknown || state.shuttingDown || state.shutdownFailed;
    locUI.stopBtn.disabled = state.shuttingDown;

    locUI.gated.setAttribute("aria-disabled", confirmed ? "false" : "true");
    locUI.poseAdd.disabled = !confirmed || state.busy;


  }

  /** 用后端返回的定位状态更新匹配度与 RMSE。 */
  function applyLiveLocalization(localization) {
    const transform = localization?.accepted ? localization.transform : localization?.preview_transform;
    state.scanTransformConfirmed = Boolean(localization?.accepted);
    if (Array.isArray(transform) && transform.length === 4 &&
        transform.every((row) => Array.isArray(row) && row.length === 4 && row.every(Number.isFinite))) {
      state.mapToOdom = new Float64Array(16);
      for (let row = 0; row < 4; row++) {
        for (let col = 0; col < 4; col++) state.mapToOdom[col * 4 + row] = transform[row][col];
      }
      renderScan(false);
    } else {
      state.mapToOdom = null;
      if (view3d && state.scene === "nav") {
        if (state.view === "live") renderScan(false);
        else view3d.setScanCloud(null);
      }
    }
    if (locUI.reason) {
      const reason = localization?.reason || "等待定位状态";
      const timing = Number.isFinite(localization?.compute_ms)
        ? ` · 计算 ${Math.round(localization.compute_ms)} ms` : "";
      const scan = state.scene === "nav" && state.view === "live" ? "当前为 camera_init 原始扫描，未做地图变换"
        : state.scanTransformConfirmed ? "扫描已对齐" : state.mapToOdom
        ? "黄色扫描仅供预览，未确认" : "可切换「原始扫描」查看雷达数据";
      locUI.reason.textContent = `${localization?.accepted ? "已通过" : "未通过"}：${reason}${timing} · ${scan}`;
    }
    if (!localization) {
      locUI.fitness.textContent = "—";
      locUI.rmse.textContent = "—";
      return;
    }
    const fitness = Number(localization.fitness || 0);
    const rmse = Number(localization.rmse || 0);
    locUI.fitness.textContent = fitness ? fitness.toFixed(2) : "—";
    locUI.fitness.className =
      "loc-metric strong" + (localization.accepted ? " good" : "");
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
    if (state.prepared) { $("#end-navigation").click(); return; }
    if (api) {
      try {
        await api.stopLocalization();
      } catch (error) {
        toast("关闭定位失败，节点可能仍在运行：" + error.message);
        return;
      }
    }
    clearPreparation();
    setStatus("定位已停止");
  };
  locUI.poseAdd.onclick = addPose;
  $("#pose-refresh").onclick = loadPoses;

  // ── 状态轮询 ──────────────────────────────────────────
  // 每秒拉一次 /api/status：更新匹配度、点位可用性、路径就绪。
  let sessionMemo = {};
  let restoringProjectKey = "";
  let completedShutdown = "";

  function applyRuntimeSnapshot(snapshot) {
    const recovered = reconcileSession(sessionMemo, snapshot);
    if (!recovered) return false;
    if (!recovered.supported) {
      state.synchronizing = false;
      state.backendUnknown = true;
      state.localized = false;
      state.pathReady = false;
      state.backendMode = snapshot.mode || "unknown";
      renderNav();
      renderServiceStatus(snapshot);
      setStatus("后端尚不支持会话恢复，请先结束任务并重启后端；不能把初始界面当成节点已停止");
      return false;
    }
    sessionMemo = { serverId: recovered.serverId, sequence: recovered.sequence, goalKey: recovered.goalKey };
    state.runtimeSession = recovered.session;
    state.serverTransition = recovered.session.transition || "";
    state.sessionFailed = recovered.session.navigation?.state === "failed" || recovered.session.localization?.state === "failed";
    state.synchronizing = false;
    state.backendUnknown = false;
    state.shuttingDown = recovered.ending;
    state.shutdownFailed = recovered.failed;
    state.sessionHasServices = recovered.hasServices;
    state.sessionLocksProject = Boolean(recovered.session.localization?.started || recovered.session.navigation?.started || recovered.ending);
    state.localized = recovered.localized;
    state.locStarted = recovered.locStarted;
    state.prepared = recovered.prepared;
    state.running = recovered.running;
    state.pathReady = recovered.pathReady;
    state.phase = recovered.phase;
    if (recovered.project && (recovered.locStarted || recovered.prepared || recovered.ending)) {
      const project = recovered.project;
      const folder = project.folder || project.name;
      if (state.scene !== "nav") setScene("nav", { force: true });
      state.projectName = folder;
      navigationProjectName = folder;
      state.mapName = project.name;
      $("#current-map").textContent = project.name;
      const key = recovered.serverId + ":" + folder;
      if (restoringProjectKey !== key) {
        restoringProjectKey = key;
        clearMappingTraces();
        void (async () => {
          await refreshProjects();
          if (restoringProjectKey !== key) return;
          await loadStaticMap();
          if (restoringProjectKey !== key) return;
          await loadPoses();
          if (restoringProjectKey !== key) return;
          const activeGoal = state.runtimeSession?.navigation?.goal;
          if (!state.goalDraft && activeGoal?.pose_id && poseCache.some((pose) => pose.id === activeGoal.pose_id)) {
            state.goal = activeGoal.pose_id;
            renderGoalList();
          }
          renderNav();
        })().catch((error) => toast("恢复地图显示失败：" + error.message));
      }
    }
    if (recovered.restoreGoal) {
      state.goalDraft = false;
      const goal = recovered.goal;
      state.goal = goal ? (goal.pose_id && poseCache.some((pose) => pose.id === goal.pose_id) ? goal.pose_id : "picked") : "";
      state.goalPoint = goal ? { x: goal.x, y: goal.y, z: goal.z, yaw: goal.yaw ?? 0 } : null;
      if (goal) goals.picked = { name: "当前会话目标", ...state.goalPoint };
      else delete goals.picked;
    }
    if (state.goalDraft) state.phase = "idle";
    const plan = recovered.session.navigation?.plan;
    state.route = recovered.prepared && !state.goalDraft && plan?.preview ? plannedRoute(snapshot) : [];
    state.pathReady = recovered.pathReady && !isScanPreview() && plan?.state === "ready" && state.route.length >= 2;
    state.distance = routeLength(state.route);
    const operation = recovered.shutdown;
    if (operation.state === "completed" && completedShutdown !== operation.operation_id) {
      completedShutdown = operation.operation_id;
      restoringProjectKey = "";
      ++state.epoch;
      state.busy = false;
      state.operation = "";
      state.mapToOdom = null;
      state.goal = "";
      state.goalDraft = false;
      state.goalPoint = null;
      state.route = [];
      state.distance = 0;
      resetScanAccumulation();
      if (view3d) { view3d.clearRobotPose(); view3d.setPath([]); }
    }
    renderNav();
    return true;
  }

  let pollTimer = null;
  let statusPending = false;
  async function pollStatus() {
    if (!api || statusPending) return;
    statusPending = true;
    const generation = mappingGeneration;
    const wasBusy = state.busy;
    try {
      const snapshot = await api.status();
      if (generation !== mappingGeneration || wasBusy !== state.busy || abortingMapping || state.operation === "plan") return;
      if (!applyRuntimeSnapshot(snapshot)) return;
      applyLiveLocalization(state.runtimeSession?.localization?.process_running ? snapshot.localization : null);
      syncStageFromMode(snapshot);
      syncDiskProjects(snapshot.projects);
      // 实时位姿与轨迹：直接用后端 /Odometry 累积的结果
      applyLivePoseAndTrail(snapshot);
      renderLiveBar(snapshot);
      updateScanGrid(snapshot);
      // 实时按钮的绿点跟随点云新鲜度，停掉建图后自动变灰
      const liveButton = $('[data-view="live"]');
      if (liveButton) {
        const cloud = snapshot.cloud || {};
        liveButton.classList.toggle("has-data", Boolean(cloud.fresh && cloud.count));
      }
      renderServiceStatus(snapshot);

      // 执行许可只由会话快照中的 readiness 恢复，不由本地点数推断。
    } catch (error) {
      state.pathReady = false;
      state.localized = false;
      state.backendUnknown = true;
      state.synchronizing = false;
      renderNav();
      renderServiceStatus({ ros_graph_error: "后端未响应" });
      setStatus("后端未响应，已禁用执行（不代表机器人已停止）：" + error.message);
    } finally {
      statusPending = false;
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
    if (!state.busy && !abortingMapping && mappingBusy && state.stage !== 1) {
      state.stage = 1;
      state.mappingBusy = true;
      // 刷新后如果后端还在建图，自动切到建图场景，用户不用自己找
      if (state.scene !== "map") setScene("map", { force: true });
      updateMapping();
    } else if (!state.busy && !abortingMapping && !mappingBusy && state.mappingBusy) {
      // 后端已停止建图（用户点了结束或在别处停掉）
      state.mappingBusy = false;
      if (state.stage === 1) state.stage = 0;
      updateMapping();
    }

    // 定位运行与匹配通过分开；刷新页面后也要恢复关闭按钮。
    const wasLocStarted = state.locStarted;
    if (localizing) {
      state.locStarted = true;
    } else if (mode === "idle" && state.locStarted && !state.localized) {
      state.locStarted = false;
    }
    if (wasLocStarted !== state.locStarted) renderLocalizationCard();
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
    const bar = $("#service-bar");
    if (!bar) return;
    bar.replaceChildren();
    if ("ros_running" in snapshot && !("ros_nodes" in snapshot)) {
      const notice = document.createElement("span");
      notice.className = "svc-chip down";
      notice.textContent = "节点接口未更新：请结束当前任务后重启后端";
      bar.appendChild(notice);
      return;
    }
    const known = Array.isArray(snapshot.ros_nodes);
    const counts = new Map();
    if (known) snapshot.ros_nodes.forEach((name) => counts.set(name, (counts.get(name) || 0) + 1));
    const expected = [
      "/livox_lidar_publisher", "/laser_mapping", "/open3d_loc",
      "/jie_path_node", "/trajectory_adapter", "/trajectory_controller",
      "/workbench_ros_bridge", "/rosbridge_websocket", "/rosapi",
    ];
    const names = [...new Set([...expected, ...counts.keys()])];
    names.forEach((name) => {
      const count = counts.get(name) || 0;
      const chip = document.createElement("span");
      chip.className = "svc-chip" + (known && count === 1 ? " up" : known && count > 1 ? " down" : "");
      chip.textContent = `${name} ${!known ? "?" : count > 1 ? `重复 ×${count}` : count === 1 ? "✓" : "—"}`;
      chip.title = !known
        ? "ROS 图未知：" + (snapshot.ros_graph_error || "后端未连接、ROS 未启用或需要重启后端")
        : count > 1 ? "发现重名节点，请检查重复启动"
        : count ? "ROS 图中存在此节点；不代表数据就绪或可以运动"
        : "ROS 图中未发现此节点，可能尚未启动";
      bar.appendChild(chip);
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
    if (state.lastScan) renderScan(false);

    view3d.setGroupVisible("map", mode === "map");
    view3d.setGroupVisible("scan", state.scene === "map" && mode === "live");
    updateScanGrid();
    view3d.setGroupVisible("compare", mode === "map");
    view3d.setGroupVisible("reference", true);
    view3d.setGroupVisible("ground", state.scene === "map" && state.stage === 5 && mode === "map");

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
      button.hidden = scene === "map"
        ? (state.stage === 1 ? button.dataset.view !== "live" : button.dataset.view === "live")
        : owner !== scene;
      button.disabled = scene === "map" && button.dataset.view === "grid" && state.stage !== 7;
    });

    // 图层选择只对静态地图有意义，建图场景（只有实时扫描）用不到
    const layersButton = $("#layers-button");
    if (layersButton) layersButton.hidden = scene !== "nav" && !(scene === "map" && state.stage === 7);
    if (scene !== "nav") {
      const popover = $("#layers-popover");
      if (popover) popover.hidden = true;
      if (layersButton) layersButton.setAttribute("aria-expanded", "false");
    }

    // 「还没有加载地图」只属于导航场景；建图看的是实时点云
    if (scene === "map") setMapEmpty(false);
    else if (!state.projectName) setMapEmpty(true);
    // 建图场景没有「当前视图」的概念，固定实时
    if (scene === "map" && state.stage === 1 && state.view !== "live") {
      state.view = "live";
    } else if (scene === "map" && state.stage !== 1 && state.view === "live") {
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
  function isScanPreview() {
    const nav = state.runtimeSession?.navigation;
    return nav?.controller_mode === "unified_scan" && !nav.motion_test?.scan_drive;
  }
  const scanLayers = {
    scan: ["#show-scan", "scanInput", 0xc0cad5, 0.04, 0.8],
    occupied: ["#show-scan-occupied", "scanOccupied", 0xffa500, 0.07, 0.9],
    inflated: ["#show-scan-inflated", "scanInflated", 0xff5265, 0.07, 0.4],
  };
  let scanGridSnapshot = null;
  let scanGridData = {};
  let scanGridRun = "";
  let scanGridPending = false;
  let scanGridGeneration = 0;
  let scanPathKey = "";
  const scanLayerStamps = {};

  function updateScanGrid(snapshot = scanGridSnapshot) {
    scanGridSnapshot = snapshot;
    const open = canShowScanGrid(state);
    visible("#scan-grid-controls", open);
    const run = open ? state.runtimeSession.navigation.run_id : "";
    if (scanGridRun !== run) {
      scanGridRun = run;
      scanGridData = {};
      ++scanGridGeneration;
    }
    if (!view3d) return;
    for (const [key, [selector, group, color, size, opacity]] of Object.entries(scanLayers)) {
      const layer = open && inputChecked(selector, false) ? scanGridData[key] : null;
      if (!layer) delete scanGridData[key];
      const stamp = layer?.stamp ?? null;
      if (scanLayerStamps[key] !== stamp) {
        scanLayerStamps[key] = stamp;
        view3d.setScanGridPoints(group, layer ? scanGridPositions(layer) : null, color, size, opacity);
      }
    }
    const nav = state.runtimeSession?.navigation;
    const local = snapshot?.local_trajectory;
    const sameGoal = nav?.goal_revision === snapshot?.session?.navigation?.goal_revision &&
      snapshot?.session?.navigation?.run_id === run;
    const showPath = open && sameGoal && nav?.plan?.preview && !state.goalDraft && local?.fresh &&
      inputChecked("#show-scan-path", false);
    const pathKey = showPath ? `${run}:${nav.goal_revision}:${local.id}` : "";
    if (scanPathKey !== pathKey) {
      scanPathKey = pathKey;
      view3d.setScanPath(showPath ? local.points : null);
    }
    view3d.setLocalTarget(showPath ? trackingLookahead(snapshot) : null);
    if (open) {
      const haveInputs = Object.keys(scanGridData).length > 0;
      $("#scan-grid-note").textContent = (haveInputs ? "占据为可视切片，不代表完整可通行范围" :
        "等待所选实时图层数据") + (showPath ? " · 局部轨迹已显示" : "");
    }
  }

  async function pollScanGrid() {
    if (scanGridPending || !scanGridRun || !canShowScanGrid(state)) return;
    const wanted = Object.keys(scanLayers).filter(key => inputChecked(scanLayers[key][0], false));
    if (!wanted.length) return;
    const generation = scanGridGeneration;
    scanGridPending = true;
    try {
      const data = await api.request(`/api/scan-grid?run_id=${encodeURIComponent(scanGridRun)}&layers=${wanted.join(",")}`);
      if (generation !== scanGridGeneration) return;
      scanGridData = data.run_id === scanGridRun ? data.layers || {} : {};
      updateScanGrid();
    } catch {
      if (generation === scanGridGeneration) {
        scanGridData = {};
        updateScanGrid();
      }
    } finally {
      scanGridPending = false;
    }
  }
  for (const [selector] of Object.values(scanLayers)) {
    $(selector).onchange = () => { updateScanGrid(); void pollScanGrid(); };
  }
  $("#show-scan-path").onchange = () => updateScanGrid();
  setInterval(pollScanGrid, 500);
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
  $("#map-picker").onclick = () => {
    if (state.sessionLocksProject || state.locStarted || state.prepared)
      return toast("请先结束当前导航/定位会话，再切换地图");
    if (state.running || state.busy || state.stopped)
      return toast("请先结束当前操作。");
    // 打开时把当前选中项也标出来
    pendingProject = state.projectName;
    refreshProjects().then(renderProjectList);
    $("#project-dialog").showModal();
  };

  $("#project-cancel").onclick = () => {
    pendingProject = state.projectName;
    $("#project-dialog").close();
  };

  $("#project-load").onclick = async () => {
    if (state.sessionLocksProject || state.locStarted || state.prepared) return toast("请先结束当前会话再切换地图");
    if (!pendingProject) return;
    const project = findProject(projectCache, pendingProject);
    if (!project || !project.nav_ready) {
      return toast("该地图还没有完成打包");
    }
    clearPreparation();
    resetScanAccumulation();
    state.projectName = projectFolder(project);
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
  const mappingCopy = [
    ["先记录周围的空间", "开始后遥控机器人缓慢经过建图区域。", "开始建图"],
    ["正在记录空间", "结束后等待点云写入，再决定保留或放弃。", "结束建图"],
    [
      "检查本次完整地图",
      "录制已结束。请查看全图，选择保存或丢弃；未处理的点云还不能导航。",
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
      "地图包已生成，可以直接切换点云 / 栅格查看最终结果。",
      "新建另一张地图",
    ],
  ];
  function updateMapping() {
    const awaitingProject = mappingMode === "continue" && !state.projectName;
    const copy = awaitingProject
      ? ["加载已有地图", "选择项目后点击加载地图，将显示该项目最后完成阶段的结果。", "请先加载地图"]
      : mappingCopy[state.stage];
    syncViewButtons();
    $("#mapping-project-load").hidden = mappingMode !== "continue";
    $("#mapping-project-load").disabled = state.busy || abortingMapping || !$("#mapping-project").value;
    $("#mapping-project-load").textContent = state.busy ? "处理中…" : "加载地图";
    $("#abort-mapping").disabled = abortingMapping || (state.stage === 0 && !state.busy)
      || (state.busy && state.operation !== "map");
    $("#abort-mapping").textContent = abortingMapping ? "正在中止…" : "中止本次流程";
    $$("[data-mapmode]").forEach((button) => { button.disabled = state.busy || state.stage === 1 || state.stage === 2; });
    $("#mapping-project").disabled = state.busy || abortingMapping;
    visible("#mapping-voxel-row", state.stage === 3 && !awaitingProject);
    $("#mapping-voxel").disabled = state.busy || abortingMapping;
    $("#ground-candidate").disabled = state.busy || abortingMapping;
    $("#ground-confirm").disabled = state.busy || abortingMapping;
    $("#keep-map").disabled = state.busy;
    $("#discard-map").disabled = state.busy;
    $("#mapping-title").textContent = copy[0];
    $("#mapping-description").textContent = copy[1];
    $("#mapping-action").textContent = state.busy ? "处理中…" : copy[2];
    // 建图中（stage 1）只能点「结束建图」，其余阶段按各自条件
    $("#mapping-action").disabled =
      state.stopped ||
      state.busy ||
      abortingMapping ||
      awaitingProject ||
      (state.stage === 5 && (!state.candidateReady || !$("#ground-confirm").checked)) ||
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
    updateView();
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
    const generation = ++mappingGeneration;
    state.busy = true;
    state.operation = "map";
    updateMapping();
    let failed = "";
    try {
      activeMappingAction = action;
      activeMappingRequest = call(action, data, message, method, path);
      const result = await activeMappingRequest;
      // 以后端返回的实际结果推进，不靠本地设定
      if (generation !== mappingGeneration) return;
      applyMappingResult(action, result);
      if (action === "finish") void loadPreview("raw");
      if (action === "process") void loadPreview("prepared");
      if (action === "level") void loadPreview("leveled");
      if (action === "package") void loadPreview("bundle");
      if (action !== "start" && action !== "ground_propose") await refreshProjects();
    } catch (error) {
      if (generation !== mappingGeneration) return;
      failed = error.message;
      toast(failed);
    } finally {
      activeMappingRequest = null;
      activeMappingAction = "";
      if (generation !== mappingGeneration) return;
      state.busy = false;
      state.operation = "";
      updateMapping();
      // updateMapping 会写通用状态，成功时要把更具体的提示补回去
      if (failed) {
        setStatus("操作未完成：" + failed);
      } else if (action === "start") {
        setStatus("建图中，等待雷达点云…");
      }
    }
  }

  /** 把后端返回值映射到本地的阶段与文件，失败时抛错中止流程。 */
  function applyMappingResult(action, result) {
    switch (action) {
      case "start":
        clearMappingTraces();
        state.projectName = "";
        state.stage = 1;
        // 新一轮建图：清掉上一轮的累积点，避免新旧混在一起
        resetScanAccumulation();
        setView("live");
        // 视角调到能看清实时点云的位置，一次性
        if (view3d) view3d.resetView();
        setStatus("建图中，实时视图等待雷达数据…");
        break;
      case "finish":
        clearMappingTraces();
        state.mappingBusy = false;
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
        if (view3d) view3d.setGroundCandidate(null);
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
    if (state.busy || state.stopped || abortingMapping || !api) return;
    if (!window.confirm("放弃会删除本次录制的地图，确认？")) return;
    try {
      state.busy = true;
      updateMapping();
      await api.action("discard", { project: state.projectName });
      state.stage = 0;
      state.projectName = "";
      $("#mapping-name").textContent = "本次建图";
      clearMappingTraces();
      updateMapping();
      await refreshProjects();
      toast("已放弃，录制的点云已删除");
    } catch (error) {
      toast(error.message);
    } finally {
      state.busy = false;
      updateMapping();
    }
  };

  /**
   * 清除上一轮建图的所有痕迹。
   *
   * 保存或丢弃后，实时点云、轨迹、机器人标记都该消失，3D 视图回到
   * 空状态 —— 否则用户会以为还在建图，或者把上一轮的残影当成新数据。
   */
  function clearMappingTraces() {
    ++previewGeneration;
    if (previewController) previewController.abort();
    previewController = null;
    resetScanAccumulation();
    layersCache = null;
    $("#preview-info").textContent = "尚未加载";
    $("#preview-retry").hidden = true;
    if (!view3d) return;
    view3d.setStaticCloud(null);
    view3d.clearCompareCloud();
    view3d.setGroundCandidate(null);
    LAYER_IDS.forEach((name) => view3d.setLayerPoints(name, null));
    view3d.setTrajectory([]);
    view3d.clearRobotPose();
    view3d.clearStartPoseMarker();
    view3d.resetView();
    setMapEmpty(state.scene !== "map");
  }
  $("#abort-mapping").onclick = async () => {
    if (abortingMapping || !api) return;
    if (!window.confirm("中止本次流程？正在进行的处理将终止，已完成阶段保留，不会丢弃地图。")) return;
    const wasRecording = state.stage === 1;
    const pending = activeMappingRequest;
    const pendingAction = activeMappingAction;
    abortingMapping = true;
    ++mappingGeneration;
    ++previewGeneration;
    updateMapping();
    try {
      await api.action("abort_processing");
      // 启动/落盘必须先收敛，不能一边启动一边声称已经中止。
      if (pending && ["start", "finish"].includes(pendingAction)) await pending;
      if ((wasRecording && pendingAction !== "finish") || pendingAction === "start") {
        await api.action("finish", { name: STATE_TEMP_PROJECT_NAME });
      }
      clearMappingTraces();
      state.stage = 0;
      state.mappingBusy = false;
      state.projectName = "";
      state.mappingFile = "";
      state.candidateReady = false;
      groundCandidates = [];
      $("#ground-confirm").checked = false;
      $("#mapping-name").textContent = "本次建图";
      await refreshProjects();
      toast("已中止；已完成阶段保留，可从处理已有地图继续");
    } catch (error) {
      toast("中止未完成：" + error.message);
    } finally {
      abortingMapping = false;
      state.busy = false;
      state.operation = "";
      updateMapping();
    }
  };
  $("#mapping-action").onclick = async () => {
    if (state.stopped || state.busy || abortingMapping) return;
    if (mappingMode === "continue" && !state.projectName) return;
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
        { voxel: inputNumber("#mapping-voxel", 0.05) },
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
        {}, // 导航地图使用默认分辨率 0.3 m、车体半径 0.25 m
        "等待地图包生成与校验…",
        7,
      );
      return;
    }
    clearMappingTraces();
    state.stage = 0;
    state.projectName = "";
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
