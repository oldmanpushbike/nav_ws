/* 选点状态机测试。
 *
 * 只验证「按下 → 拖动 → 松手」的状态流转与上报内容。
 * 屏幕射线打地面的几何计算由 test_ray_ground.mjs 用真实 three.js 覆盖，
 * 两个文件分工明确，互不掺杂桩件。
 */
import { readFileSync } from "node:fs";
import * as THREE from "../web/workbench-next/vendor/three.module.js";

const src = readFileSync(
  new URL("../web/workbench-next/map3d.js", import.meta.url), "utf8");

/** 从源码里摘出某个方法（按花括号配对）。 */
function extract(name) {
  const i = src.indexOf(`  ${name}(`);
  if (i < 0) throw new Error("找不到 " + name);
  let depth = 0, started = false;
  for (let j = i; j < src.length; j++) {
    if (src[j] === "{") { depth++; started = true; }
    else if (src[j] === "}") { depth--; if (started && depth === 0) return src.slice(i, j + 1); }
  }
  throw new Error("方法未闭合: " + name);
}

// _groundPointAt 用桩件：按脚本预设依次返回地面点
const body = ["_onPointerDown", "_onPointerMove", "_onPointerUp"]
  .map(extract).join("\n");
const Impl = new Function("THREE", `return class { ${body} };`)(THREE);

const picked = [];
const view = {
  picking: false,
  controls: { enabled: true },
  renderer: {
    domElement: {
      setPointerCapture() {},
      releasePointerCapture() {},
    },
  },
  _dragOrigin: null,
  _lastDraggedYaw: null,
  onPick: (p) => picked.push(p),
  setPicking(enabled) {
    this.picking = enabled;
    this.controls.enabled = !enabled;
    if (!enabled) this._dragOrigin = null;
  },
};
// 桩件也要绑上，否则 this._groundPointAt 找不到
view._groundPointAt = () => {
  const hits = globalThis.__hits || [];
  return hits.length ? { ...hits.shift() } : null;
};
for (const name of ["_onPointerDown", "_onPointerMove", "_onPointerUp"]) {
  view[name] = Impl.prototype[name].bind(view);
}

let pass = 0, fail = 0;
const check = (n, ok, d = "") => {
  ok ? pass++ : fail++;
  console.log(`  ${ok ? "✔" : "✘"} ${n}${d ? "  " + d : ""}`);
};

console.log("选点状态机");
view.setPicking(true);
check("进入选点后禁用视角旋转", view.controls.enabled === false);

// 按下：取第一个地面点
globalThis.__hits = [{ x: 3, y: -1, z: 0 }];
view._onPointerDown({ button: 0, pointerId: 1 });
check("按下上报位置", picked.at(-1).x === 3 && picked.at(-1).y === -1,
      JSON.stringify({ x: picked.at(-1).x, y: picked.at(-1).y }));
check("按下标记 dragging", picked.at(-1).dragging === true);

// 右拖 2m → yaw ≈ 0
globalThis.__hits = [{ x: 5, y: -1, z: 0 }];
view._onPointerMove({ pointerId: 1 });
check("右拖算出 0°", Math.abs(picked.at(-1).yaw) < 0.01,
      `yaw=${(picked.at(-1).yaw * 180 / Math.PI).toFixed(0)}°`);
check("拖动中位置仍是按下点", picked.at(-1).x === 3 && picked.at(-1).y === -1);

// 上拖 2m → yaw ≈ +90°
globalThis.__hits = [{ x: 3, y: 1, z: 0 }];
view._onPointerMove({ pointerId: 1 });
check("上拖算出 90°", Math.abs(picked.at(-1).yaw - Math.PI / 2) < 0.05,
      `yaw=${(picked.at(-1).yaw * 180 / Math.PI).toFixed(0)}°`);

// 松手：只上报，不退出选点
view._onPointerUp({ pointerId: 1 });
check("松手上报 dragging=false", picked.at(-1).dragging === false);
check("松手保留位置", picked.at(-1).x === 3 && picked.at(-1).y === -1);
check("松手保留朝向", Math.abs(picked.at(-1).yaw - Math.PI / 2) < 0.05);
check("松手后仍在选点模式",
      view.picking === true && view.controls.enabled === false);
check("松手后可重新开始", view._dragOrigin === null);

// 二次拖动：可以改朝向
globalThis.__hits = [{ x: 6, y: 2, z: 0 }];
view._onPointerDown({ button: 0, pointerId: 2 });
globalThis.__hits = [{ x: 8, y: 2, z: 0 }];
view._onPointerMove({ pointerId: 2 });
check("重新拖动可改朝向", Math.abs(picked.at(-1).yaw) < 0.01,
      `yaw=${(picked.at(-1).yaw * 180 / Math.PI).toFixed(0)}°`);
view._onPointerUp({ pointerId: 2 });

// 点「完成」才真正退出
view.setPicking(false);
check("点完成后恢复视角", view.controls.enabled === true && view.picking === false);

// 位移太小不更新朝向
view.setPicking(true);
globalThis.__hits = [{ x: 0, y: 0, z: 0 }];
view._onPointerDown({ button: 0, pointerId: 3 });
const before = picked.length;
globalThis.__hits = [{ x: 0.02, y: 0.02, z: 0 }];
view._onPointerMove({ pointerId: 3 });
check("微小位移不更新朝向", picked.length === before);
view._onPointerUp({ pointerId: 3 });
check("轻点不强制把朝向改成 0", picked.at(-1).yaw === null);

console.log(`\n通过 ${pass}/${pass + fail}`);
process.exit(fail ? 1 : 0);
