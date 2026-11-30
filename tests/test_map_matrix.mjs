import { poseToMatrix, multiplyMatrix, transformPoints, decimate } from '../web/workbench-next/geometry.js';

let pass = 0, fail = 0;
function check(name, cond, detail) {
  if (cond) { pass++; console.log(`  ✔ ${name}`); }
  else { fail++; console.log(`  ✘ ${name} ${detail || ''}`); }
}
const close = (a, b, eps = 1e-6) => Math.abs(a - b) < eps;

console.log('单位四元数 + 零平移 → 单位阵');
const I = poseToMatrix({x:0,y:0,z:0,w:1}, {x:0,y:0,z:0});
check('对角为 1', close(I[0],1) && close(I[5],1) && close(I[10],1) && close(I[15],1));
check('平移为 0', close(I[12],0) && close(I[13],0) && close(I[14],0));

console.log('绕 Z 轴 90° → 把 +X 转到 +Y');
const half = Math.PI / 4;
const R90 = poseToMatrix({x:0,y:0,z:Math.sin(half),w:Math.cos(half)}, {x:0,y:0,z:0});
const pts = new Float32Array([1, 0, 0]);
transformPoints(pts, R90);
check('x≈0', close(pts[0], 0, 1e-6), `得到 ${pts[0]}`);
check('y≈1', close(pts[1], 1, 1e-6), `得到 ${pts[1]}`);

console.log('纯平移');
const T = poseToMatrix({x:0,y:0,z:0,w:1}, {x:5,y:-2,z:0.5});
const p2 = new Float32Array([1, 1, 1]);
transformPoints(p2, T);
check('(1,1,1)+(5,-2,0.5) = (6,-1,1.5)',
  close(p2[0],6) && close(p2[1],-1) && close(p2[2],1.5),
  `得到 (${p2[0]},${p2[1]},${p2[2]})`);

console.log('矩阵乘法：先平移再旋转 vs 直接复合');
const A = poseToMatrix({x:0,y:0,z:0,w:1}, {x:2,y:0,z:0});          // 平移 2
const B = poseToMatrix({x:0,y:0,z:Math.sin(half),w:Math.cos(half)}, {x:0,y:0,z:0}); // 转 90°
const AB = multiplyMatrix(A, B);
const pA = new Float32Array([0,0,0]);
transformPoints(pA, AB);
// A*B 作用于原点：先 B（不变）再 A（平移2）→ (2,0,0)
check('A*B 作用于原点 = (2,0,0)', close(pA[0],2) && close(pA[1],0), `得到 (${pA[0]},${pA[1]})`);

console.log('世界系复合：camera_init 点 → map 系');
// map ← camera_init: 平移 (10, 5)
const mapToOdom = poseToMatrix({x:0,y:0,z:0,w:1}, {x:10, y:5, z:0});
// camera_init 下有个点在 (1, 0, 0)
const scanPts = new Float32Array([1, 0, 0]);
transformPoints(scanPts, mapToOdom);
check('扫描点移到 map 系 (11, 5)', close(scanPts[0],11) && close(scanPts[1],5),
  `得到 (${scanPts[0]},${scanPts[1]})`);

console.log('机体位姿复合：Odometry × map_to_odom');
const odom = poseToMatrix({x:0,y:0,z:0,w:1}, {x:-9, y:-5, z:0}); // 机体在 camera_init 的 (-9,-5)
const robotM = multiplyMatrix(mapToOdom, odom);
check('机体落在 map 系 (1, 0)', close(robotM[12],1) && close(robotM[13],0),
  `得到 (${robotM[12]},${robotM[13]})`);

console.log('点云抽稀');
{
  const n = 20000;
  const pos = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) { pos[i*3] = i; pos[i*3+1] = 0; pos[i*3+2] = 0; }

  const small = decimate(pos, n, 5000);
  check('超出上限时抽稀', small.count <= 5000, `得到 ${small.count}`);
  check('抽稀后仍是完整 xyz', small.positions.length === small.count * 3);
  check('保留首个点', small.positions[0] === 0);

  const fits = decimate(pos, n, 50000);
  check('未超上限时原样返回', fits.count === n && fits.positions === pos);

  const tiny = decimate(pos, 10, 100);
  check('少量点不丢', tiny.count === 10);

  // 抽稀点应单调递增（等间隔采样的特征）
  let monotonic = true;
  for (let i = 1; i < small.count; i++) {
    if (small.positions[i*3] <= small.positions[(i-1)*3]) { monotonic = false; break; }
  }
  check('顺序保持', monotonic);
}

console.log(`\n通过 ${pass}，失败 ${fail}`);
process.exit(fail ? 1 : 0);
