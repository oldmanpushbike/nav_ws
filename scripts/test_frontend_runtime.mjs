#!/usr/bin/env node
/* 前端运行时冒烟测试。
 *
 * 不依赖浏览器：用最小 DOM 桩件加载模块，捕获初始化异常。
 * 静态检查抓不到「调用顺序错、运行时访问空对象」这类问题，这个能。
 */
import { readFileSync } from "node:fs";

const errors = [];

// ── 最小 DOM 桩件 ──────────────────────────────────────
class StubElement {
  constructor(tag = "div", id = "") {
    this.tagName = tag.toUpperCase();
    this.id = id;
    this.children = [];
    this.classList = { add() {}, remove() {}, toggle() {}, contains: () => false };
    this.style = {};
    this.dataset = {};
    this.attributes = {};
    this.hidden = false;
    this.disabled = false;
    this.checked = false;
    this.value = "";
    this.textContent = "";
    this.innerHTML = "";
    this.clientWidth = 800;
    this.clientHeight = 600;
  }
  setAttribute(k, v) { this.attributes[k] = v; }
  getAttribute(k) { return this.attributes[k]; }
  removeAttribute(k) { delete this.attributes[k]; }
  toggleAttribute(k, on) { if (on) this.attributes[k] = ""; else delete this.attributes[k]; }
  appendChild(child) { this.children.push(child); return child; }
  append(...nodes) { this.children.push(...nodes); }
  insertBefore(node) { this.children.unshift(node); return node; }
  remove() {}
  addEventListener() {}
  removeEventListener() {}
  querySelector() { return null; }
  querySelectorAll() { return []; }
  getBoundingClientRect() { return { left: 0, top: 0, width: 800, height: 600 }; }
  getContext() { return {}; }
  focus() {}
  click() {}
  closest() { return null; }
}

// 从 HTML 里提取所有 id，预建元素
const html = readFileSync("web/workbench-next/index.html", "utf8");
const ids = [...html.matchAll(/id="([\w-]+)"/g)].map((m) => m[1]);
const elements = new Map(ids.map((id) => [id, new StubElement("div", id)]));

// 类名 → 元素，供 $(".xxx") 使用
const classes = new Map();
for (const m of html.matchAll(/class="([^"]+)"[^>]*id="([\w-]+)"/g)) {
  for (const cls of m[1].split(/\s+/)) {
    if (cls) classes.set("." + cls, elements.get(m[2]));
  }
}

const document = {
  querySelector(sel) {
    if (sel.startsWith("#")) return elements.get(sel.slice(1)) || null;
    if (sel.startsWith(".")) return classes.get(sel) || new StubElement("div");
    return null;
  },
  querySelectorAll() { return []; },
  createElement(tag) { return new StubElement(tag); },
  createElementNS(_ns, tag) { return new StubElement(tag); },
  addEventListener() {},
  dispatchEvent() {},
  body: new StubElement("body"),
  documentElement: new StubElement("html"),
  fullscreenElement: null,
  hidden: false,
};

const window = {
  document,
  location: { search: "", hostname: "127.0.0.1", protocol: "http:" },
  navigator: { userAgent: "node" },
  devicePixelRatio: 1,
  innerWidth: 1400,
  innerHeight: 900,
  addEventListener() {},
  removeEventListener() {},
  requestAnimationFrame() { return 1; },
  cancelAnimationFrame() {},
  setTimeout, clearTimeout, setInterval, clearInterval,
  CustomEvent: class { constructor(type, init) { this.type = type; this.detail = init?.detail; } },
  Option: class {
    constructor(text = "", value = "") { this.text = text; this.value = value; }
    set textContent(v) { this.text = v; }
    get textContent() { return this.text; }
  },
  URLSearchParams,
  fetch: async (url) => {
    const path = String(url);
    if (path.includes("/api/projects")) {
      return {
        ok: true, status: 200,
        text: async () => JSON.stringify({
          ok: true,
          projects: [{ name: "实机测试", stage: "bundle", legacy: false, nav_ready: true }],
        }),
      };
    }
    if (path.includes("/api/status")) {
      return {
        ok: true, status: 200,
        text: async () => JSON.stringify({
          ok: true, mode: "idle",
          localization: { accepted: false, fitness: 0 },
          readiness: { ready: false, reasons: [] },
        }),
      };
    }
    return { ok: true, status: 200, text: async () => JSON.stringify({ ok: true }) };
  },
  console,
};
window.window = window;
window.globalThis = window;
window.self = window;

// ── 加载模块（去掉 import/export 语法，直接执行）──────
function loadModule(name) {
  let code = readFileSync(`web/workbench-next/${name}`, "utf8");
  // 去掉 import 语句，依赖已手动注入到作用域
  code = code.replace(/^import\s+.*?;$/gm, "");
  code = code.replace(/^export\s+default\s+/gm, "const __default__ = ");
  code = code.replace(/^export\s+/gm, "");
  // 提供模块间依赖
  const prelude = `
    const $ = (s) => document.querySelector(s);
    const $$ = () => [];
  `;
  return new Function("window", "document", "console", "MapView3D", "RosBridge",
                      "defaultRosbridgeUrl", "poseToMatrix", "multiplyMatrix",
                      "transformPoints", "decimate",
    prelude + code)(window, document, console,
    StubMapView, StubRosBridge, () => "ws://127.0.0.1:9090",
    () => new Array(16).fill(0), (a) => a, (p) => p, (p) => p);
}

class StubMapView {
  constructor(host, options) {
    this.host = host;
    this.options = options || {};
  }
  setStaticCloud() {} setCompareCloud() {} clearCompareCloud() {}
  setScanCloud() {} setLayerPoints() {} setRobotPose() {} setPath() {}
  setGroupVisible() {} setPicking() {} resetView() {} topView() {} zoom() {} dispose() {}
}
const StubApi = {
  status: async () => ({
    ok: true, mode: "idle",
    localization: { accepted: false, fitness: 0 },
    readiness: { ready: false, reasons: [] },
  }),
  projects: async () => ({ ok: true, projects: [] }),
  poses: async () => ({ ok: true, poses: [], stale: false }),
  layers: async () => ({ ok: true, layers: {} }),
  action: async () => ({ ok: true }),
};

class StubRosBridge {
  constructor() {}
  connect() {} disconnect() {} subscribe() {}
  static async fetchPcd() { return { positions: new Float32Array(0), count: 0 }; }
}

try {
  loadModule("geometry.js");
  loadModule("api.js");
} catch (e) {
  errors.push(`模块加载失败: ${e.message}`);
}

// ── 加载 app.js 主体 ───────────────────────────────────
try {
  let app = readFileSync("web/workbench-next/app.js", "utf8");
  app = app.replace(/^import\s+[\s\S]*?;$/gm, "");
  app = app.replace(/^export\s+/gm, "");
  new Function("window", "document", "console", "Option", "workbenchApi",
    "MapView3D", "RosBridge", "defaultRosbridgeUrl",
    "poseToMatrix", "multiplyMatrix", "transformPoints",
    app)(
    window, document, console, window.Option, StubApi,
    StubMapView, StubRosBridge, () => "ws://127.0.0.1:9090",
    () => new Array(16).fill(0), (a) => a, (p) => p,
  );
} catch (e) {
  errors.push(`app.js 执行失败: ${e.message}\n    ${(e.stack || "").split("\n")[1] || ""}`);
}

setTimeout(() => {
  if (errors.length) {
    console.log("❌ 运行时错误：");
    [...new Set(errors)].forEach((e) => console.log("  " + e));
    process.exit(1);
  }
  console.log("✔ 运行时冒烟测试通过");
  process.exit(0);
}, 300);
