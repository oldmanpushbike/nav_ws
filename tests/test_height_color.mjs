/* 验证彩虹映射：不同高度的点应得到不同色相。 */
import * as THREE from "../web/workbench-next/vendor/three.module.js";

function heightColor(z, minZ, maxZ) {
  const t = (z - minZ) / Math.max(maxZ - minZ, 1e-6);
  const clamped = Math.min(1, Math.max(0, t));
  return new THREE.Color().setHSL(0.66 * (1 - clamped), 0.85, 0.6);
}

let pass = 0, fail = 0;
const check = (n, ok, d = "") => { ok ? pass++ : fail++; console.log(`  ${ok ? "✔" : "✘"} ${n}${d ? "  " + d : ""}`); };

// 模拟地图高度范围 -0.2 ~ 3.8
const lo = -0.2, hi = 3.8;
const levels = [lo, 0, 1, 2, 3, hi];
console.log("高度 → 颜色");
for (const z of levels) {
  const c = heightColor(z, lo, hi);
  const hsl = c.getHSL({});
  console.log(`  z=${z.toFixed(1)}  H=${(hsl.h*360).toFixed(0)}° RGB=#${c.getHexString()}`);
}

const hues = levels.map((z) => heightColor(z, lo, hi).getHSL({}).h);
check("色相随高度单调变化", hues.every((h, i) => i === 0 || h <= hues[i - 1] + 1e-6),
      hues.map((h) => (h*360).toFixed(0)).join(" → "));
check("地面是冷色（蓝紫）", hues[0] > 0.5, `H=${(hues[0]*360).toFixed(0)}°`);
check("高处是暖色（红橙）", hues.at(-1) < 0.1, `H=${(hues.at(-1)*360).toFixed(0)}°`);
check("相邻层颜色可区分", new Set(levels.map((z) => heightColor(z, lo, hi).getHexString())).size === levels.length);

console.log(`\n通过 ${pass}/${pass + fail}`);
process.exit(fail ? 1 : 0);
