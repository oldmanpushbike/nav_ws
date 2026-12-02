#!/usr/bin/env node
/* 连真实后端跑一遍前端依赖的接口，验证数据流。 */
const BASE = process.env.WORKBENCH_URL || "http://127.0.0.1:8091";
let pass = 0, fail = 0;
const check = (name, ok, detail = "") => {
  if (ok) pass++; else fail++;
  console.log(`  ${ok ? "✔" : "✘"} ${name}${detail ? "  " + detail : ""}`);
};

const html = await (await fetch(BASE + "/")).text();
check("页面", html.includes("Go2-W"));
for (const id of ["map3d", "map-empty", "project-list", "live-bar",
                  "service-bar", "svc-loc", "svc-rosbridge",
                  "keep-map", "ground-candidate"]) {
  check(`#${id}`, html.includes(`id="${id}"`));
}
for (const m of ["app.js", "api.js", "map3d.js", "rosbridge.js", "geometry.js"]) {
  const response = await fetch(`${BASE}/${m}`);
  const body = await response.text();
  check(m, response.ok && body.length > 100, `${body.length} 字节`);
}

const projects = await (await fetch(BASE + "/api/projects")).json();
const usable = (projects.projects || []).filter((p) => p.nav_ready);
check("项目列表", usable.length > 0, `${usable.length} 个可导航`);

const status = await (await fetch(BASE + "/api/status")).json();
for (const key of ["files", "processes", "services", "logs", "telemetry",
                   "navigation", "localization", "cloud"]) {
  check(`status.${key}`, key in status);
}

if (usable[0]?.pcd) {
  const rel = usable[0].pcd.split("/maps/")[1];
  const r = await (await fetch(`${BASE}/api/preview?file=${encodeURIComponent(rel)}`)).json();
  check("点云预览", r.ok, `${r.count} 点`);
}
if (usable[0]?.name) {
  const l = await (await fetch(
    `${BASE}/api/layers?project=${encodeURIComponent(usable[0].name)}`)).json();
  check("规划层", Object.keys(l.layers || {}).length > 0);
}

console.log(`\n通过 ${pass}/${pass + fail}`);
process.exit(fail ? 1 : 0);
