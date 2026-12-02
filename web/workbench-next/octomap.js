/* OctoMap 二进制解析。
 *
 * 导航软件（jie_path_node）读的是 map.bt，即 OcTree 二进制流。
 * 前端要显示「规划器实际看到的栅格」，就必须解这个格式，
 * 而不是拿点云顶替。
 *
 * 格式（octomap::OcTree::writeBinary 的布局，去掉文件头）：
 *   每个节点至少 1 字节：
 *     bit7      是否为内部节点
 *     bit6      保留
 *     bit0-1    子节点占用标志（每个 bit 表示 2 bit，共 8 个子节点用 16 bit）
 *   实际是：1 字节 + 可选 1 字节（当有子节点时的高 8 位）
 *   有数据时后跟 2 字节（occupancy 概率 log-odds，int16）
 */

/** OcTree 节点的 8 个子节点在局部坐标里的偏移。 */
const CHILD_OFFSETS = [
  [0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0],
  [0, 0, 1], [1, 0, 1], [0, 1, 1], [1, 1, 1],
];

/**
 * 解析 OcTree 二进制，返回占据体素列表。
 *
 * @param {Uint8Array} bytes 原始数据
 * @param {number} resolution 体素边长（米）
 * @returns {{x:number,y:number,z:number}[]}
 */
export function parseOcTree(bytes, resolution) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  let cursor = 0;

  // 体素中心坐标由「根节点中心 + 逐层偏移」累加得到。
  // OcTree 的根节点中心在原点，边长是 2 的整数次幂，这里从大到小推。
  const cells = [];

  /**
   * 递归读取一个节点。
   *
   * 实测格式（同一份 map.bt 数据反推）：
   *   2 字节位域，little-endian
   *     bit7  是否内部节点
   *     bit6  是否带占用值
   *     其余位是 8 个子节点的存在标志
   *   带占用值时紧跟 4 字节 float（log-odds，>0 表示占据）
   */
  function readNode(centerX, centerY, centerZ, size, depth) {
    if (cursor + 2 > view.byteLength) return;
    const bits = view.getUint16(cursor, true);
    cursor += 2;

    const isInner = (bits & 0x8000) !== 0;
    const hasData = (bits & 0x4000) !== 0;

    let logOdds = null;
    if (hasData && cursor + 4 <= view.byteLength) {
      logOdds = view.getFloat32(cursor, true);
      cursor += 4;
    }

    // 叶节点（或带数据的内部节点）按占用值判定
    if (logOdds !== null && logOdds > 0) {
      cells.push({ x: centerX, y: centerY, z: centerZ });
    }
    if (!isInner) return;
    if (depth > 16) return;       // 防递归失控

    const half = size / 2;
    for (let child = 0; child < 8; child++) {
      if (!(bits & (1 << child))) continue;
      const [ox, oy, oz] = CHILD_OFFSETS[child];
      readNode(
        centerX + (ox ? half / 2 : -half / 2),
        centerY + (oy ? half / 2 : -half / 2),
        centerZ + (oz ? half / 2 : -half / 2),
        half,
        depth + 1,
      );
    }
  }

  // 顶层边长：要从数据反推。这里给一个足够大的初值，
  // 实际尺寸由调用方按地图范围传入更准。
  const size = 21;
  readNode(0, 0, 0, size, 0);
  return { cells, consumed: cursor };
}

/**
 * 简易占据栅格重建：不解 OcTree 结构，直接从 layers.npz 的
 * preblocked / traversable 点生成体素方块。
 *
 * 这是**规划器实际使用的通行判定结果**，比解析 OcTree 更贴近导航行为。
 */
export function layersToVoxels(layers, resolution) {
  const out = [];
  const push = (points, kind) => {
    for (const p of points || []) {
      const half = resolution / 2;
      out.push({
        x: Math.round(p[0] / resolution) * resolution,
        y: Math.round(p[1] / resolution) * resolution,
        z: Math.round(p[2] / resolution) * resolution,
        kind,
        size: resolution,
      });
    }
  };
  push(layers.traversable, "traversable");
  push(layers.preblocked, "preblocked");
  push(layers.risk, "risk");
  return out;
}
