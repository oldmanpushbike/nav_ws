/* 工作台后端 API 客户端。
 *
 * 只做「发请求 + 解析错误」，不含业务判断。任何失败都抛出 Error，
 * 调用方统一在 UI 层捕获并提示，避免各处重复写 try/catch。
 *
 * 对话式的 request() 便于排查：控制台能看到每次真实请求与响应。
 */
(() => {
  "use strict";

  const BASE = ""; // 同源部署，静态页面与 API 由同一个服务提供

  class ApiError extends Error {
    constructor(message, status, payload) {
      super(message);
      this.name = "ApiError";
      this.status = status;
      this.payload = payload || {};
    }
  }

  async function readJson(response) {
    const text = await response.text();
    if (!text) return {};
    try {
      return JSON.parse(text);
    } catch {
      throw new ApiError("服务返回了无法解析的内容", response.status, { raw: text });
    }
  }

  /** 发一个请求。payload 里的 ok=false 会被转成抛错。 */
  async function request(path, { method = "GET", body = null, signal } = {}) {
    const init = {
      method,
      cache: "no-store",
      headers: { Accept: "application/json" },
      signal,
    };
    if (body !== null) {
      init.headers["Content-Type"] = "application/json";
      init.body = JSON.stringify(body);
    }

    let response;
    try {
      response = await fetch(BASE + path, init);
    } catch (error) {
      if (error.name === "AbortError") throw error;
      throw new ApiError("连不上工作台后端，请确认服务已启动", 0, {});
    }

    const payload = await readJson(response);
    if (!response.ok || payload.ok === false) {
      const message = payload.error || payload.message || `请求失败（HTTP ${response.status}）`;
      throw new ApiError(message, response.status, payload);
    }
    return payload;
  }

  /** 统一的动作入口：所有写操作都走 /api/action。 */
  async function action(name, data = {}, options = {}) {
    return request("/api/action", {
      method: "POST",
      body: { action: name, ...data },
      ...options,
    });
  }

  const api = {
    ApiError,
    request,
    action,

    // ── 只读 ──────────────────────────────────────────────
    status: () => request("/api/status"),
    projects: () => request("/api/projects"),
    project: (name) => request(`/api/projects/${encodeURIComponent(name)}`),
    poses: (project) => request(`/api/poses?project=${encodeURIComponent(project)}`),
    layers: (project) => request(`/api/layers?project=${encodeURIComponent(project)}`),

    // ── 建图 ──────────────────────────────────────────────
    startMapping: () => action("start"),
    finishMapping: (name) => action("finish", { name }),

    // ── 预处理 ────────────────────────────────────────────
    process: (project, voxel, source) =>
      action("process", { project, voxel, ...(source ? { source } : {}) }),
    proposeGround: (project, source) =>
      action("ground_propose", { project, ...(source ? { source } : {}) }),
    level: (project, candidate, source) =>
      action("level", { project, candidate, confirmed: true, ...(source ? { source } : {}) }),
    package: (project, resolution, robotRadius) =>
      action("package", { project, resolution, robot_radius: robotRadius }),

    // ── 定位 ──────────────────────────────────────────────
    startLocalization: ({ project, backend, poseId, manualPose }) =>
      action("localize", {
        project,
        backend,
        ...(poseId ? { pose_id: poseId } : {}),
        ...(manualPose ? { manual_pose: manualPose } : {}),
      }),
    stopLocalization: () => action("stop_localization"),

    // ── 点位 ──────────────────────────────────────────────
    addPose: (project, pose) => action("pose_add", { project, ...pose }),
    updatePose: (project, id, fields) => action("pose_update", { project, id, ...fields }),
    removePose: (project, id) => action("pose_remove", { project, id }),
    refinePose: (project, id) => action("pose_refine", { project, id }),

    // ── 导航 ──────────────────────────────────────────────
    startNav: (project, controllerMode) =>
      action("start_nav", { project, controller_mode: controllerMode }),
    navGoal: (goal) => action("nav_goal", goal),
    navGoalPose: (project, poseId) => action("nav_goal", { project, pose_id: poseId }),
    navExecute: () => action("nav_execute"),
    navStop: () => action("nav_stop"),
    navClose: () => action("nav_close"),
    setSpeedLimit: (limit) => action("nav_speed_limit", { limit }),

    // ── 全局 ──────────────────────────────────────────────
    killAll: () => action("kill_all_services"),
  };

  window.WorkbenchApi = api;
})();
