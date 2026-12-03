/* 验证 ROS 坐标 → 屏幕方向：Z 应该是「上」，地面应该水平。 */
import * as THREE from "../web/workbench-next/vendor/three.module.js";

let pass = 0, fail = 0;
const check = (n, ok, d = "") => { ok ? pass++ : fail++; console.log(`  ${ok ? "✔" : "✘"} ${n}${d ? "  " + d : ""}`); };

// 复现场景：root 不旋转，相机 up = Z
const scene = new THREE.Scene();
const root = new THREE.Group();
scene.add(root);

const camera = new THREE.PerspectiveCamera(55, 4 / 3, 0.1, 2000);
camera.up.set(0, 0, 1);
camera.position.set(12, -12, 10);
camera.lookAt(0, 0, 0);
scene.updateMatrixWorld(true);
camera.updateMatrixWorld(true);

console.log("坐标方向");
check("root 无旋转", root.rotation.x === 0 && root.rotation.y === 0 && root.rotation.z === 0);

// ROS 的 +Z 投到屏幕上，应在相机上方
const upPoint = new THREE.Vector3(0, 0, 5).project(camera);
const origin = new THREE.Vector3(0, 0, 0).project(camera);
check("+Z 在屏幕上偏上（ndc.y 更大）", upPoint.y > origin.y,
      `z=5 → ndc.y=${upPoint.y.toFixed(3)}, 原点 ndc.y=${origin.y.toFixed(3)}`);

// 地面点：z 相同、xy 不同 → 屏幕上应水平铺开而不是竖起来
const g1 = new THREE.Vector3(-5, 0, 0).project(camera);
const g2 = new THREE.Vector3(5, 0, 0).project(camera);
const g3 = new THREE.Vector3(0, -5, 0).project(camera);
check("地面点都在可见范围内", [g1, g2, g3].every(p => Math.abs(p.x) <= 1 && Math.abs(p.y) <= 1));

// 关键：z 增大时屏幕 y 单调增（说明 Z 是「高」而不是「深」）
const heights = [0, 1, 2, 3].map(z => new THREE.Vector3(0, 0, z).project(camera).y);
check("高度单调上升", heights.every((h, i) => i === 0 || h > heights[i - 1]),
      heights.map(h => h.toFixed(2)).join(" → "));

// 地面 z=0 的点，y 值应接近常数（说明地面是平的，不是斜的）
const groundYs = [[-4,0],[-2,0],[0,0],[2,0],[4,0]].map(([x,y]) =>
  new THREE.Vector3(x, y, 0).project(camera).y);
const spread = Math.max(...groundYs) - Math.min(...groundYs);
check("地面沿 X 方向不倾斜", spread < 0.35, `y 波动 ${spread.toFixed(3)}`);

console.log(`\n通过 ${pass}/${pass + fail}`);
process.exit(fail ? 1 : 0);
