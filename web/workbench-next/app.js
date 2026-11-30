/* Interface-contract prototype. Requests are simulated and never sent to ROS. */
(() => {
  "use strict";
  const $ = (s) => document.querySelector(s),
    $$ = (s) => [...document.querySelectorAll(s)];
  const visible = (s, on) => $(s).toggleAttribute("hidden", !on);
  const goals = {
    meeting: { name: "会议室", x: 310, y: 307 },
    desk: { name: "工位 A", x: 530, y: 443 },
    entrance: { name: "门厅入口", x: 737, y: 450 },
  };
  const state = {
    scene: "nav",
    goal: "meeting",
    robot: { x: 680, y: 395 },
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
    zoom: 1,
    pan: { x: 0, y: 0 },
    frame: 0,
    last: 0,
    view: "cloud",
    stage: 0,
    nameMode: "pose",
    mapName: "一层门厅",
    mappingFile: "fastlio_demo/scans.pcd",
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
  async function simulate(
    action,
    data = {},
    message = "处理中…",
    method = "POST",
    path = "/api/action",
  ) {
    const epoch = state.epoch;
    intent(action, data, method, path);
    setStatus(message);
    await new Promise((resolve) => setTimeout(resolve, 330));
    if (epoch !== state.epoch) throw new Error("操作已中止，请重新准备");
    const fault = new URLSearchParams(location.search).get("demo_fault");
    if (fault && fault === (action || path))
      throw new Error("模拟接口失败：" + (action || path));
  }
  // ── 真实后端调用 ──────────────────────────────────────
  // 通过 ?live=1 启用；默认仍走模拟，方便没有后端时预览界面。
  // 两者共用同一套流程约束（等状态、不许跳步），只是数据来源不同。
  const LIVE = new URLSearchParams(location.search).get("live") === "1";
  const api = window.WorkbenchApi;

  function requireApi() {
    if (!api) throw new Error("api.js 未加载，无法连接后端");
    return api;
  }

  /** 取当前选中的项目名（后端只认目录名）。 */
  async function currentProject() {
    const response = await requireApi().projects();
    const list = response.projects || [];
    const wanted = state.mappingFile || "";
    const hit = list.find((p) => wanted.includes(p.name)) || list[0];
    if (!hit) throw new Error("没有可用的地图项目");
    return hit.name;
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
   * 统一的调用入口：live 模式走真实后端，否则走模拟。
   * 真实模式下失败会抛出带中文说明的 Error。
   */
  async function call(action, data, message, method, path) {
    if (!LIVE) return simulate(action, data, message, method, path);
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
      case "nav_goal":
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

  // These demo pixel coordinates are never suitable for real robot commands.
  function mapPose(p) {
    return {
      x: Number(((p.x - 572) / 34.5).toFixed(3)),
      y: Number(((348 - p.y) / 34.5).toFixed(3)),
      z: 0,
      yaw: Number($("#goal-yaw").value),
    };
  }
  function selectedFile() {
    return (
      "bundle_demo_" +
      (state.mapName === "三层走廊"
        ? "corridor"
        : state.mapName === "实验室"
          ? "lab"
          : "hall") +
      "/localization.pcd"
    );
  }
  function stopAnimation() {
    cancelAnimationFrame(state.frame);
    state.running = false;
    state.last = 0;
  }
  function showRobot(x, y) {
    state.robot = { x, y };
    $("#robot-marker").setAttribute(
      "transform",
      "translate(" + x + " " + y + ")",
    );
  }
  function setPicking(on) {
    state.picking = on;
    $("#viewport").classList.toggle("picking", on);
    visible("#pick-notice", on);
  }
  function transform() {
    $("#map-transform").setAttribute(
      "transform",
      "translate(" +
        (500 + state.pan.x) +
        " " +
        (370 + state.pan.y) +
        ") scale(" +
        state.zoom * 1.12 +
        ") translate(-465 -385)",
    );
    $(".scale i").style.width = 52 * state.zoom + "px";
  }
  function zoom(delta) {
    state.zoom = Math.min(3, Math.max(0.55, state.zoom + delta));
    transform();
  }
  function length(points) {
    return points
      .slice(1)
      .reduce(
        (s, p, i) => s + Math.hypot(p[0] - points[i][0], p[1] - points[i][1]),
        0,
      );
  }
  function buildRoute() {
    const p = state.robot,
      g = goals[state.goal];
    return Math.hypot(p.x - g.x, p.y - g.y) < 0.1
      ? [
          [p.x, p.y],
          [g.x, g.y],
        ]
      : [
          [p.x, p.y],
          [p.x, 395],
          [g.x, 395],
          [g.x, g.y],
        ];
  }
  function pointAt(ratio) {
    let remaining = length(state.route) * ratio;
    for (let i = 1; i < state.route.length; i++) {
      const a = state.route[i - 1],
        b = state.route[i],
        d = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (d > 0 && remaining <= d)
        return {
          x: a[0] + ((b[0] - a[0]) * remaining) / d,
          y: a[1] + ((b[1] - a[1]) * remaining) / d,
        };
      remaining -= d;
    }
    const p = state.route.at(-1);
    return { x: p[0], y: p[1] };
  }
  function estimate() {
    if (!state.pathReady) {
      $("#trip-distance").textContent = "尚未规划";
      $("#trip-time").textContent = "";
      return;
    }
    const seconds = Math.ceil(state.distance / Number($("#speed").value));
    $("#trip-distance").textContent = state.distance.toFixed(1) + " 米";
    $("#trip-time").textContent =
      seconds >= 60
        ? "约 " + Math.floor(seconds / 60) + " 分 " + (seconds % 60) + " 秒"
        : "约 " + seconds + " 秒";
  }
  function renderNav() {
    $("#avoidance").disabled = state.localized || state.busy;
    $("#localization-backend").disabled = state.localized || state.busy;
    $("#start-pose").disabled =
      state.backend !== "python" || state.localized || state.busy;
    $("#start-yaw").disabled =
      state.backend !== "python" || state.localized || state.busy;
    $("#goal-yaw").disabled = state.running || state.busy;
    $("#save-pose").disabled = !state.confirmed || state.busy;
    $("#navigate").textContent = state.busy
      ? "请稍候…"
      : state.running
        ? "停止导航"
        : state.phase === "arrived"
          ? "已到达"
          : !state.localized
            ? "准备定位"
            : !state.prepared
              ? "确认定位"
              : !state.pathReady
                ? "规划路径"
                : "开始导航";
    $("#navigate").disabled =
      state.stopped || state.busy || state.phase === "arrived";
    visible(
      "#end-navigation",
      state.localized && !state.running && !state.busy,
    );
    $("#end-navigation").textContent = "结束定位";
    $("#location-status").textContent = state.confirmed
      ? "定位已确认（模拟）"
      : state.localized
        ? "待确认定位"
        : "尚未定位";
    visible(
      "#route-layer",
      state.pathReady && state.scene === "nav" && !state.stopped,
    );
    syncFullscreenHud();
    estimate();
  }

  // 全屏浮层：不额外请求，复用当前状态
  function syncFullscreenHud() {
    const localization = $("#hud-localization");
    const path = $("#hud-path");
    if (localization) {
      localization.textContent = state.confirmed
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
  function clearPreparation() {
    state.epoch++;
    stopAnimation();
    if (state.localized) intent("stop_localization");
    state.localized = false;
    state.confirmed = false;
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
      state.backend = $("#localization-backend").value;
      await call(
        "localize",
        { backend: state.backend },
        "启动定位…",
      );
      state.localized = true;
      if (LIVE) {
        // 真实模式必须等后端报告定位有效，不能只看请求成功
        await waitFor(
          (s) => (s.localization && s.localization.accepted) || s.mode === "idle",
          { timeout: 30000 },
        );
      } else {
        await call(null, {}, "等待实时里程计和匹配结果…", "GET", "/api/status");
      }
      if (state.backend === "python") {
        const p = goals[$("#start-pose").value] || { x: 680, y: 395 };
        await simulate(
          "initialpose",
          { ...mapPose(p), yaw: Number($("#start-yaw").value) },
          "提交初值，等待重新匹配…",
        );
        showRobot(p.x, p.y);
      }
      $("#alignment-confirm").checked = false;
      $("#alignment-start").disabled = true;
      $("#alignment-dialog").showModal();
      setStatus("请核对位置与朝向");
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
    if (!$("#goal-yaw").checkValidity()) return toast("请检查终点朝向。");
    state.pathReady = false;
    state.busy = true;
    state.operation = "nav";
    state.phase = "idle";
    renderNav();
    try {
      await call("nav_goal", mapPose(goals[state.goal]), "正在规划路径…");
      if (LIVE) {
        // 路径就绪由后端判断：定位有效 + 路径新鲜
        await waitFor((s) => s.readiness && s.readiness.path_points >= 2,
                      { timeout: 30000 });
      } else {
        await call(null, {}, "等待规划器返回路径…", "GET", "/api/status");
      }
      state.route = buildRoute();
      state.distance = length(state.route) / 34.5;
      state.progress = 0;
      const d = state.route
        .map((p, i) => (i ? "L" : "M") + p.join(" "))
        .join(" ");
      $("#route-path").setAttribute("d", d);
      $("#route-halo").setAttribute("d", d);
      const g = goals[state.goal];
      $("#goal-marker").setAttribute(
        "transform",
        "translate(" + g.x + " " + g.y + ")",
      );
      $("#goal-marker-label").textContent = g.name;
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
    if (state.stopped || state.busy || !state.confirmed || !state.pathReady)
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
      setStatus("导航中（模拟）");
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
    setStatus(reached ? "已到达（模拟）" : "已请求停止，需重新规划");
    renderNav();
  }
  function tick(time) {
    if (!state.running) return;
    const dt = state.last ? Math.min((time - state.last) / 1000, 0.1) : 0;
    state.last = time;
    state.progress = Math.min(
      1,
      state.progress +
        (dt * Number($("#speed").value)) / Math.max(0.01, state.distance),
    );
    const p = pointAt(state.progress);
    showRobot(p.x, p.y);
    if (state.progress >= 1) {
      stopNavigation(true);
      return;
    }
    state.frame = requestAnimationFrame(tick);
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
      $("#alignment-dialog").showModal();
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
    setStatus("定位与导航已结束（模拟）");
  };
  $("#alignment-confirm").onchange = () =>
    ($("#alignment-start").disabled = !$("#alignment-confirm").checked);
  $("#alignment-start").onclick = async () => {
    if (!$("#alignment-confirm").checked || state.stopped || state.busy) return;
    $("#alignment-dialog").close();
    state.confirmed = true;
    state.busy = true;
    state.operation = "nav";
    renderNav();
    try {
      state.controllerMode = $("#avoidance").checked
        ? "unified_scan"
        : "unified";
      await simulate(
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
  function setScene(scene) {
    if (scene === state.scene) return;
    if (state.stopped || state.busy) return toast("请先完成当前操作。");
    if (state.running) return toast("请先停止导航。");
    if ([1, 2].includes(state.stage))
      return toast("请先结束建图并保留或放弃点云。");
    clearPreparation();
    state.scene = scene;
    $$("[data-scene]").forEach((b) => {
      b.classList.toggle("selected", b.dataset.scene === scene);
      b.setAttribute("aria-pressed", String(b.dataset.scene === scene));
    });
    $$("[data-panel]").forEach((p) => (p.hidden = p.dataset.panel !== scene));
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
    setStatus("已请求停止运动（模拟）");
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
    if (state.stopped || state.busy) return toast("请先完成当前操作。");
    if (state.running) return toast("请先停止导航。");
    state.pathReady = false;
    state.phase = "idle";
    renderNav();
    setPicking(true);
  };
  $("#cancel-pick").onclick = () => setPicking(false);
  function svgPoint(event) {
    return new DOMPoint(event.clientX, event.clientY).matrixTransform(
      $("#map-svg").getScreenCTM().inverse(),
    );
  }
  $("#map-svg").addEventListener("pointerdown", (event) => {
    if (event.button !== 0 || state.stopped) return;
    if (state.picking) {
      const p = new DOMPoint(event.clientX, event.clientY).matrixTransform(
        $("#map-transform").getScreenCTM().inverse(),
      );
      if (p.x < 140 || p.x > 790 || p.y < 185 || p.y > 590)
        return toast("请在地图范围内选点。");
      goals.manual = { name: "自选位置", x: p.x, y: p.y };
      selectGoal("manual", null);
      return;
    }
    pointer = {
      id: event.pointerId,
      start: svgPoint(event),
      pan: { ...state.pan },
    };
    $("#map-svg").setPointerCapture(event.pointerId);
    $("#viewport").classList.add("dragging");
  });
  $("#map-svg").addEventListener("pointermove", (event) => {
    if (!pointer || pointer.id !== event.pointerId) return;
    const p = svgPoint(event);
    state.pan = {
      x: pointer.pan.x + p.x - pointer.start.x,
      y: pointer.pan.y + p.y - pointer.start.y,
    };
    transform();
  });
  function endDrag() {
    pointer = null;
    $("#viewport").classList.remove("dragging");
  }
  $("#map-svg").addEventListener("pointerup", endDrag);
  $("#map-svg").addEventListener("pointercancel", endDrag);
  $("#map-svg").addEventListener(
    "wheel",
    (event) => {
      event.preventDefault();
      zoom(event.deltaY > 0 ? -0.08 : 0.08);
    },
    { passive: false },
  );
  $("#zoom-in").onclick = () => zoom(0.15);
  $("#zoom-out").onclick = () => zoom(-0.15);
  $("#reset-view").onclick = () => {
    state.zoom = 1;
    state.pan = { x: 0, y: 0 };
    transform();
  };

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
  function updateView() {
    visible("#cloud-layer", state.view === "cloud");
    visible("#grid-layer", state.view === "grid" || $("#overlay-grid").checked);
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
  $("#show-scan").onchange = () =>
    visible("#live-points", $("#show-scan").checked);
  $("#show-trail").onchange = () =>
    visible("#trail-layer", $("#show-trail").checked);
  $("#overlay-grid").onchange = updateView;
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
      $("#show-local").checked &&
        $("#avoidance").checked &&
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
  $("#settings-button").onclick = () => $("#settings-dialog").showModal();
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
    $("#start-pose").disabled = state.backend !== "python";
  };
  $("#start-pose").onchange = () => toast("初始点位将在下次手动定位时提交。");
  $("#map-picker").onclick = () => {
    if (state.running || state.busy || state.stopped)
      return toast("请先结束当前操作。");
    $("#project-dialog").showModal();
  };
  $$("[data-project]").forEach(
    (b) =>
      (b.onclick = () => {
        if (state.running || state.busy || [1, 2].includes(state.stage))
          return toast("请先结束当前任务。");
        clearPreparation();
        state.mapName = b.dataset.project;
        $("#current-map").textContent = state.mapName;
        $$("[data-project]").forEach(
          (p) => (p.querySelector(".project-check").hidden = p !== b),
        );
        showRobot(680, 395);
        $("#project-dialog").close();
        renderNav();
        setStatus("地图已切换，需重新定位");
      }),
  );
  $("#save-pose").onclick = () => {
    if (!state.confirmed || state.stopped)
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
    $("#mapping-action").disabled =
      state.stopped ||
      state.busy ||
      (state.stage === 5 && !$("#ground-confirm").checked);
    const active = state.stage <= 2 ? 0 : state.stage <= 6 ? 1 : 2;
    $$(".mapping-steps li").forEach((li, i) => {
      li.classList.toggle("current", i === active);
      li.classList.toggle("done", i < active);
    });
    visible("#discard-map", state.stage === 2 && !state.busy);
    visible("#ground-choice", state.stage === 5);
    $("#viewport").classList.toggle(
      "checking-ground",
      state.stage === 5 && state.scene === "map",
    );
    visible(
      "#grid-layer",
      (state.stage >= 5 && state.scene === "map") ||
        state.view === "grid" ||
        $("#overlay-grid").checked,
    );
    if (!state.stopped)
      setStatus(
        state.stage === 1
          ? "正在录制（模拟）"
          : state.stage === 2
            ? "待保留地图"
            : state.stage === 7
              ? "地图包已生成（模拟）"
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
      await simulate(action, data, message, method, path);
      if (["finish", "process", "level", "package"].includes(action))
        await simulate(
          null,
          {},
          "等待后台任务完成与结果状态…",
          "GET",
          "/api/status",
        );
      state.stage = next;
    } catch (error) {
      failed = error.message;
      toast(failed);
    } finally {
      state.busy = false;
      state.operation = "";
      updateMapping();
      if (failed) setStatus("操作未完成，请重试");
    }
  }
  $("#ground-confirm").onchange = updateMapping;
  $("#discard-map").onclick = async () => {
    if (state.busy || state.stopped) return;
    await mappingStep("discard", {}, "放弃待定地图…", 0);
  };
  $("#mapping-action").onclick = async () => {
    if (state.stopped || state.busy) return;
    if (state.stage === 0) {
      clearPreparation();
      await mappingStep("start", {}, "启动建图服务…", 1);
      return;
    }
    if (state.stage === 1) {
      await mappingStep("finish", {}, "等待点云写入完成…", 2);
      return;
    }
    if (state.stage === 2) {
      await mappingStep("keep", {}, "归档本次地图…", 3);
      return;
    }
    if (state.stage === 3) {
      if (!$("#sample").checkValidity())
        return toast("采样间距应为 0.01–1 米。");
      await mappingStep(
        "process",
        { file: state.mappingFile, voxel: Number($("#sample").value) },
        "处理点云，等待新文件…",
        4,
      );
      if (state.stage === 4) {
        state.mappingFile = "prepared_demo/localization.pcd";
        state.candidateReady = false;
      }
      return;
    }
    if (state.stage === 4) {
      await mappingStep(
        null,
        { file: state.mappingFile },
        "识别当前文件的地面候选…",
        5,
        "GET",
        "/api/ground",
      );
      state.candidateReady = state.stage === 5;
      $("#ground-confirm").checked = false;
      updateMapping();
      return;
    }
    if (state.stage === 5) {
      if (!state.candidateReady || !$("#ground-confirm").checked) return;
      await mappingStep(
        "level",
        {
          file: state.mappingFile,
          candidate: Number($("#ground-candidate").value),
        },
        "等待找平文件…",
        6,
      );
      if (state.stage === 6) {
        state.mappingFile = "leveled_demo/localization.pcd";
        state.candidateReady = false;
      }
      return;
    }
    if (state.stage === 6) {
      if (
        !$("#resolution").checkValidity() ||
        !$("#robot-radius").checkValidity()
      )
        return toast("请检查分辨率和车体半径范围。");
      await mappingStep(
        "package",
        {
          file: state.mappingFile,
          resolution: Number($("#resolution").value),
          radius: Number($("#robot-radius").value),
        },
        "等待地图包生成与校验…",
        7,
      );
      return;
    }
    state.stage = 0;
    state.candidateReady = false;
    state.mappingFile = "fastlio_demo/scans.pcd";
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
  // Stable sample points make the prototype reproducible and lightweight.
  function addPoints(host, segments, count, fill, opacity) {
    let html = "";
    for (let i = 0; i < count; i++) {
      const s = segments[Math.floor(random() * segments.length)],
        t = random();
      const x = s[0] + (s[2] - s[0]) * t + (random() - 0.5) * 7,
        y = s[1] + (s[3] - s[1]) * t + (random() - 0.5) * 7;
      html +=
        '<circle cx="' +
        x.toFixed(1) +
        '" cy="' +
        y.toFixed(1) +
        '" r="' +
        (0.4 + random() * 0.8).toFixed(1) +
        '"/>';
    }
    host.setAttribute("fill", fill);
    host.setAttribute("opacity", opacity);
    host.innerHTML = html;
  }
  addPoints(
    $("#static-points"),
    [
      [135, 180, 795, 180],
      [795, 180, 795, 595],
      [795, 595, 567, 595],
      [492, 595, 135, 595],
      [135, 595, 135, 180],
      [375, 180, 375, 325],
      [615, 180, 615, 325],
      [135, 375, 285, 375],
      [335, 375, 505, 375],
      [555, 375, 715, 375],
      [135, 415, 285, 415],
      [335, 415, 505, 415],
      [555, 415, 715, 415],
    ],
    1100,
    "#aab4c4",
    ".34",
  );
  addPoints(
    $("#live-points"),
    [
      [625, 375, 715, 375],
      [760, 375, 790, 375],
      [795, 240, 795, 550],
      [625, 415, 715, 415],
      [760, 415, 790, 415],
    ],
    220,
    "#007aff",
    ".4",
  );
  visible("#trail-layer", false);
  transform();
  renderNav();
  setStatus("请先准备定位");
})();
