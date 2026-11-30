/* 位姿与点云的几何变换工具。
 *
 * 与渲染解耦，纯数学，便于在 Node 里单独测试。
 * 矩阵统一用列主序 4×4 数组（与 WebGL/three.js 的矩阵布局一致）。
 */

/**
 * 四元数 → 4×4 齐次矩阵（列主序，便于直接作用于点）。
 * @param {{x:number,y:number,z:number,w:number}} q
 * @param {{x:number,y:number,z:number}} t
 */
export function poseToMatrix(q, t) {
  const { x, y, z, w } = q;
  const n = Math.hypot(x, y, z, w) || 1;
  const qx = x / n, qy = y / n, qz = z / n, qw = w / n;

  const xx = qx * qx, yy = qy * qy, zz = qz * qz;
  const xy = qx * qy, xz = qx * qz, yz = qy * qz;
  const wx = qw * qx, wy = qw * qy, wz = qw * qz;

  // 行主序的旋转矩阵
  const r00 = 1 - 2 * (yy + zz), r01 = 2 * (xy - wz), r02 = 2 * (xz + wy);
  const r10 = 2 * (xy + wz), r11 = 1 - 2 * (xx + zz), r12 = 2 * (yz - wx);
  const r20 = 2 * (xz - wy), r21 = 2 * (yz + wx), r22 = 1 - 2 * (xx + yy);

  // 转成列主序：每一列连续排列
  return [
    r00, r10, r20, 0,
    r01, r11, r21, 0,
    r02, r12, r22, 0,
    t.x, t.y, t.z, 1,
  ];
}

/** 矩阵乘法（列主序 4×4）。返回 a * b。 */
export function multiplyMatrix(a, b) {
  const out = new Array(16).fill(0);
  for (let col = 0; col < 4; col++) {
    for (let row = 0; row < 4; row++) {
      let sum = 0;
      for (let k = 0; k < 4; k++) {
        sum += a[k * 4 + row] * b[col * 4 + k];
      }
      out[col * 4 + row] = sum;
    }
  }
  return out;
}

/**
 * 用 4×4 矩阵批量变换点云。
 * @param {Float32Array} positions 原地修改
 */
export function transformPoints(positions, matrix) {
  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i];
    const y = positions[i + 1];
    const z = positions[i + 2];
    positions[i] = matrix[0] * x + matrix[4] * y + matrix[8] * z + matrix[12];
    positions[i + 1] = matrix[1] * x + matrix[5] * y + matrix[9] * z + matrix[13];
    positions[i + 2] = matrix[2] * x + matrix[6] * y + matrix[10] * z + matrix[14];
  }
  return positions;
}

/**
 * 等间隔抽稀。比随机采样快，且保持空间分布均匀。
 * @param {Float32Array} positions 平的 xyz 数组
 * @param {number} count 点数
 * @param {number} maxPoints 上限
 */
export function decimate(positions, count, maxPoints) {
  if (count <= maxPoints) return { positions, count };
  const step = Math.ceil(count / maxPoints);
  const kept = Math.floor(count / step);
  const out = new Float32Array(kept * 3);
  let w = 0;
  for (let i = 0; i < count; i += step) {
    out[w * 3] = positions[i * 3];
    out[w * 3 + 1] = positions[i * 3 + 1];
    out[w * 3 + 2] = positions[i * 3 + 2];
    w++;
  }
  return { positions: out.subarray(0, w * 3), count: w };
}

