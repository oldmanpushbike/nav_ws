#!/usr/bin/env node
/* 前端静态检查：抓出未定义函数、缺失 DOM 元素、导入导出不匹配。
 *
 * 这类问题运行时才暴露，而且会中断整个 renderNav，表现为「按钮点不动」。
 * 每次改前端前跑一遍，比在浏览器里试快得多。
 */
import { readFileSync, existsSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const ROOT = join(dirname(fileURLToPath(import.meta.url)), "..", "web/workbench-next");
const read = (name) => readFileSync(join(ROOT, name), "utf8");

const BUILTINS = new Set([
  "Boolean","Number","String","Array","Object","Math","JSON","Date","Error","Promise",
  "Map","Set","WeakMap","parseInt","parseFloat","isNaN","isFinite","encodeURIComponent",
  "decodeURIComponent","setTimeout","clearTimeout","setInterval","clearInterval",
  "requestAnimationFrame","cancelAnimationFrame","fetch","console","alert","confirm",
  "prompt","CustomEvent","Event","Uint8Array","Float32Array","TextDecoder","TextEncoder",
  "DataView","ArrayBuffer","Blob","File","FileReader","Option","URLSearchParams",
  "ResizeObserver","IntersectionObserver","atob","btoa","structuredClone","queueMicrotask",
  "import","require","Symbol","Proxy","Reflect","Intl","BigInt","WeakSet","Iterator",
]);

const KEYWORDS = new Set([
  "if","for","while","switch","catch","return","typeof","new","function","await","in","of",
  "async","throw","else","do","try","finally","delete","void","yield","case","break",
  "continue","instanceof","super","this","class","extends","const","let","var","export",
  "import","default","fallthrough","True","False",
]);

const issues = [];

/** 收集一个模块里定义的符号。 */
function collectDefs(src) {
  const defs = new Set();
  for (const m of src.matchAll(/function\s+([A-Za-z_$][\w$]*)/g)) defs.add(m[1]);
  for (const m of src.matchAll(/class\s+([A-Za-z_$][\w$]*)/g)) defs.add(m[1]);
  for (const m of src.matchAll(/(?:const|let|var)\s+([A-Za-z_$][\w$]*)/g)) defs.add(m[1]);
  for (const m of src.matchAll(/([A-Za-z_$][\w$]*)\s*=\s*(?:async\s*)?\(/g)) defs.add(m[1]);
  // 函数参数也算已定义，避免 predicate() 这类误报
  for (const m of src.matchAll(/(?:function\s+[\w$]+\s*|(?:async\s*)?)\(([^)]*)\)/g)) {
    for (const param of m[1].split(",")) {
      const name = param.trim().split(/[\s:=]/)[0];
      if (name) defs.add(name);
    }
  }
  // 解构形式的回调参数
  for (const m of src.matchAll(/\{\s*([\w$,\s]+)\s*\}\s*(?:=|=>)/g)) {
    for (const name of m[1].split(",")) defs.add(name.trim());
  }
  for (const m of src.matchAll(/\{([^}]+)\}\s*=/g)) {
    for (const name of m[1].split(",")) defs.add(name.split(":").pop().trim());
  }
  return defs;
}

/** 收集 import 进来的符号。 */
function collectImports(src) {
  const names = new Set();
  for (const m of src.matchAll(/import\s*\{([^}]+)\}\s*from\s*["']\.\/([\w.]+)["']/g)) {
    for (const part of m[1].split(",")) {
      names.add(part.trim().split(/\s+as\s+/).pop().trim());
    }
  }
  // 默认导入：import foo from "./bar.js"
  for (const m of src.matchAll(/import\s+([\w$]+)\s+from\s*["']\.\/([\w.]+)["']/g)) {
    names.add(m[1]);
  }
  return names;
}

/** 校验 import 的符号确实被目标模块导出。 */
function checkImports(file, src) {
  for (const m of src.matchAll(/import\s*\{([^}]+)\}\s*from\s*["']\.\/([\w.]+)["']/g)) {
    const target = join(ROOT, m[2]);
    if (!existsSync(target)) {
      issues.push(`${file}: 找不到模块 ${m[2]}`);
      continue;
    }
    const targetSrc = readFileSync(target, "utf8");
    for (const part of m[1].split(",")) {
      const name = part.trim().split(/\s+as\s+/)[0].trim();
      const exported =
        new RegExp(`export\\s+(?:async\\s+)?function\\s+${name}\\b`).test(targetSrc) ||
        new RegExp(`export\\s+class\\s+${name}\\b`).test(targetSrc) ||
        new RegExp(`export\\s+(?:const|let|var)\\s+${name}\\b`).test(targetSrc) ||
        new RegExp(`export\\s*\\{[^}]*\\b${name}\\b`).test(targetSrc);
      const hasDefault = /export\s+default\s+/.test(targetSrc);
      if (!exported && !(name === "__default__" || hasDefault)) {
        issues.push(`${file}: ${m[2]} 未导出 ${name}`);
      }
    }
  }
}

const html = read("index.html");
const htmlIds = new Set([...html.matchAll(/id="([\w-]+)"/g)].map((m) => m[1]));

// 检查 app.js
const app = read("app.js");
const appDefs = collectDefs(app);
const appImports = collectImports(app);

// 排除对象字面量里的方法简写（形如 `add() {}` 且前面是换行缩进 + 逗号结尾的）
// 对象字面量/类里的方法简写：name(...) { —— 带参数也算
for (const m of app.matchAll(/(?<![.\w])([A-Za-z_$][\w$]*)\s*\([^()]*\)\s*\{/g)) {
  appDefs.add(m[1]);
}
for (const m of app.matchAll(/(?<![.\w])([A-Za-z_$][\w$]*)\s*\(/g)) {
  const name = m[1];
  if (BUILTINS.has(name) || KEYWORDS.has(name)) continue;
  if (appDefs.has(name) || appImports.has(name)) continue;
  issues.push(`app.js: 未定义函数 ${name}()`);
}

// DOM 元素。
// $() 对缺失元素返回安全桩件（nullElement），所以缺少元素不再致命，
// 只在启用 --strict 时提示，避免噪声淹没真正的问题。
const dynamic = ["layer-"];
const strict = process.argv.includes("--strict");
if (strict) {
  for (const m of app.matchAll(/\$\("#([\w-]+)"\)/g)) {
    const id = m[1];
    if (htmlIds.has(id)) continue;
    if (dynamic.some((p) => id.startsWith(p))) continue;
    issues.push(`app.js: 缺失 DOM 元素 #${id}（已有安全兜底）`);
  }
}
for (const m of app.matchAll(/visible\("#([\w-]+)"/g)) {
  const id = m[1];
  if (!htmlIds.has(id) && !dynamic.some((p) => id.startsWith(p))) {
    issues.push(`app.js: visible() 引用不存在的 #${id}`);
  }
}

// 3D 视图的方法调用必须在 map3d.js 里真的有定义。
// 我删代码时不小心删掉过 setStartPoseMarker 等方法，静态检查没发现，
// 到运行时才报「箭头没了」。
const map3d = read("map3d.js");
const map3dMethods = new Set(
  [...map3d.matchAll(/^\s{2}([A-Za-z_$][\w$]*)\s*\(/gm)].map((m) => m[1]),
);
for (const m of app.matchAll(/view3d\.([A-Za-z_$][\w$]*)\s*\(/g)) {
  if (!map3dMethods.has(m[1])) {
    issues.push(`app.js: map3d.js 没有方法 ${m[1]}()`);
  }
}

checkImports("app.js", app);
for (const file of ["map3d.js", "rosbridge.js", "geometry.js", "api.js"]) {
  if (existsSync(join(ROOT, file))) checkImports(file, read(file));
}

if (issues.length) {
  console.log([...new Set(issues)].join("\n"));
  process.exit(1);
}
console.log("✔ 前端静态检查通过");
