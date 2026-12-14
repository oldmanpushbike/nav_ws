/* 模拟「建图中刷新页面」：前端加载后应从后端 mode 恢复出正确阶段。 */
import { readFileSync } from "node:fs";

const src = readFileSync(
  new URL("../web/workbench-next/app.js", import.meta.url).pathname, "utf8");

// 摘出 syncStageFromMode 函数
const i = src.indexOf("function syncStageFromMode(");
let depth = 0, started = false, j = i;
for (; j < src.length; j++) {
  if (src[j] === "{") { depth++; started = true; }
  else if (src[j] === "}") { depth--; if (started && depth === 0) { j++; break; } }
}
const fnSrc = src.slice(i, j);

const calls = { scenes: [], updates: 0 };
const state = { stage: 0, mappingBusy: false, locStarted: false, localized: false, scene: "nav", backendMode: "" };
const ctx = {
  state,
  setScene: (s) => calls.scenes.push(s),
  updateMapping: () => calls.updates++,
};

const run = new Function("state", "setScene", "updateMapping",
  `const abortingMapping = false; const renderLocalizationCard = () => {};\n${fnSrc}\n return syncStageFromMode;`)(
  ctx.state, ctx.setScene, ctx.updateMapping);

let pass = 0, fail = 0;
const check = (n, ok, d = "") => { ok ? pass++ : fail++; console.log(`  ${ok ? "✔" : "✘"} ${n}${d ? "  " + d : ""}`); };

console.log("刷新后状态恢复");

// 场景 1：后端在建图，前端刚加载（stage 0）
run({ mode: "mapping" });
check("阶段拨到录制中", state.stage === 1, `stage=${state.stage}`);
check("自动切到建图场景", calls.scenes.includes("map"));
check("标记后端在建图", state.mappingBusy === true);

// 场景 2：同一状态再轮询一次，不应重复切场景
const before = calls.scenes.length;
run({ mode: "mapping" });
check("重复轮询不重复切场景", calls.scenes.length === before);

// 场景 3：后端结束建图
run({ mode: "idle" });
check("阶段回到 0", state.stage === 0, `stage=${state.stage}`);
check("清掉建图标记", state.mappingBusy === false);

// 场景 4：后端在定位
run({ mode: "localizing" });
check("标记定位已启动", state.locStarted === true);
check("不误切建图阶段", state.stage === 0);

// 场景 5：定位结束且未通过
run({ mode: "idle" });
check("清掉定位启动标记", state.locStarted === false);

console.log(`\n通过 ${pass}/${pass + fail}`);
process.exit(fail ? 1 : 0);
