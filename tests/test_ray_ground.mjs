/* 验证 _groundPointAt：root 旋转 -90° 后，屏幕射线能否正确打回 ROS 地面。 */
import * as THREE from '../web/workbench-next/vendor/three.module.js';

// 复现场景：root 绕 X 转 -90°
const root = new THREE.Group();
root.rotation.x = -Math.PI / 2;
root.updateMatrixWorld(true);

const camera = new THREE.PerspectiveCamera(55, 4 / 3, 0.1, 2000);
camera.up.set(0, 0, 1);
camera.position.set(10, -14, 12);
camera.lookAt(0, 0, 0);
camera.updateMatrixWorld(true);

const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();

/** 目标：屏幕上某点 → ROS 地面坐标。 */
function groundPointAt(ndcX, ndcY) {
  pointer.set(ndcX, ndcY);
  raycaster.setFromCamera(pointer, camera);

  const localRay = raycaster.ray
    .clone()
    .applyMatrix4(root.matrixWorld.clone().invert());

  const plane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
  const hit = new THREE.Vector3();
  if (!localRay.intersectPlane(plane, hit)) return null;
  return { x: hit.x, y: hit.y, z: 0 };
}

let pass = 0, fail = 0;
const check = (n, ok, d = "") => { ok ? pass++ : fail++; console.log(`  ${ok ? "✔" : "✘"} ${n}${d ? "  " + d : ""}`); };

console.log("射线打地面");
const screenCenter = groundPointAt(0, 0);
check("屏幕中心能打到地面", screenCenter !== null,
      screenCenter ? `(${screenCenter.x.toFixed(2)}, ${screenCenter.y.toFixed(2)})` : "null");

// 相机看向原点，屏幕中心应接近原点
check("中心点接近原点", screenCenter && Math.hypot(screenCenter.x, screenCenter.y) < 2,
      screenCenter ? `距离 ${Math.hypot(screenCenter.x, screenCenter.y).toFixed(2)}` : "");

// 左右采样，位置应单调变化
const left = groundPointAt(-0.5, 0);
const right = groundPointAt(0.5, 0);
check("左右都能打到地面", left && right);
if (left && right) {
  check("左右位置不同", Math.abs(left.x - right.x) > 0.5 || Math.abs(left.y - right.y) > 0.5,
        `左(${left.x.toFixed(1)},${left.y.toFixed(1)}) 右(${right.x.toFixed(1)},${right.y.toFixed(1)})`);
}

// 上下采样：屏幕上方应更远
const up = groundPointAt(0, 0.4);
const down = groundPointAt(0, -0.4);
check("上下都能打到地面", up && down);

// 关键：不同屏幕位置得到不同地面点，才能算出有意义的朝向
if (left && right) {
  const dx = right.x - left.x;
  const dy = right.y - left.y;
  const yaw = Math.atan2(dy, dx);
  check("可算出有效朝向", Number.isFinite(yaw) && Math.hypot(dx, dy) > 1,
        `yaw=${(yaw*180/Math.PI).toFixed(0)}°, 距离=${Math.hypot(dx,dy).toFixed(1)}m`);
}

// 多角度扫描，朝向应有变化（不是只 0/180）
const yaws = [];
// 绕中心一圈采样，验证朝向能覆盖各个方向
for (let deg = 0; deg < 360; deg += 30) {
  const rad = deg * Math.PI / 180;
  const e = groundPointAt(Math.cos(rad) * 0.5, Math.sin(rad) * 0.35);
  const c = groundPointAt(0, 0);
  if (c && e) yaws.push(Math.atan2(e.y - c.y, e.x - c.x));
}
const distinct = new Set(yaws.map(y => Math.round(y * 180 / Math.PI / 15)));
check("朝向有多个取值", distinct.size >= 4, `不同方向 ${distinct.size} 个`);

console.log(`\n通过 ${pass}/${pass + fail}`);
process.exit(fail ? 1 : 0);
