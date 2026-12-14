/* 3D 地图视图：点云、栅格层、路径、机器人位姿。
 *
 * 设计原则
 * - 只管「把 ROS 数据画出来」，不知道建图/导航的业务流程
 * - 用事件回调把「用户点了地图上某处」交给上层，自己不做业务判断
 * - 静态地图、实时扫描、规划层、路径各自独立成组，可单独开关
 *
 * 数据来源
 * - /cloud_registered          实时扫描（camera_init 系）
 * - /planned_path              规划路径（map 系）
 * - /map_to_odom + /Odometry   机器人位姿（map 系）
 * - 项目 PCD                   静态地图（通过 HTTP 取，不占 rosbridge 带宽）
 */
import * as THREE from "./vendor/three.module.js";
import { OrbitControls } from "./vendor/jsm/controls/OrbitControls.js";
import { decimate } from "./geometry.js";

/** 把 Rosbridge 的 PointCloud2 解成 {positions: Float32Array, count}。 */
function parsePointCloud2(msg) {
  if (!msg || !msg.data || !msg.fields) return null;

  const raw = Array.isArray(msg.data)
    ? new Uint8Array(msg.data)
    : Uint8Array.from(atob(msg.data), (c) => c.charCodeAt(0));

  const offsets = {};
  for (const field of msg.fields) {
    if (field.name === "x") offsets.x = field.offset;
    else if (field.name === "y") offsets.y = field.offset;
    else if (field.name === "z") offsets.z = field.offset;
  }
  if (offsets.x === undefined || offsets.y === undefined || offsets.z === undefined) {
    return null;
  }

  // 用 DataView 按 point_step 走，兼容非紧凑排布的点结构
  const count = Math.floor(raw.length / msg.point_step);
  const positions = new Float32Array(count * 3);
  const view = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
  let written = 0;
  for (let i = 0; i < count; i++) {
    const base = i * msg.point_step;
    const x = view.getFloat32(base + offsets.x, true);
    const y = view.getFloat32(base + offsets.y, true);
    const z = view.getFloat32(base + offsets.z, true);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    positions[written * 3] = x;
    positions[written * 3 + 1] = y;
    positions[written * 3 + 2] = z;
    written++;
  }
  return { positions: positions.subarray(0, written * 3), count: written };
}

/** 解析 PCD 文件（二进制或 ASCII），用于显示静态地图。 */
function parsePcd(buffer) {
  const head = new TextDecoder("utf-8").decode(buffer.slice(0, 4000));
  const lineEnd = head.indexOf("DATA ");
  if (lineEnd < 0) throw new Error("PCD 缺少 DATA 段");
  const headerText = head.slice(0, head.indexOf("\n", lineEnd) + 1);
  const lines = headerText.split("\n");

  const info = {};
  for (const line of lines) {
    const [key, ...rest] = line.trim().split(/\s+/);
    if (key) info[key.toUpperCase()] = rest;
  }
  const num = (v) => Number(v);
  const count = num(info.POINTS?.[0] || 0);
  const fields = (info.FIELDS || []).map(String);
  const sizes = (info.SIZE || []).map(num);
  const types = (info.TYPE || []).map(String);
  const counts = (info.COUNT || fields.map(() => "1")).map(num);
  const dataType = (info.DATA?.[0] || "ascii").toLowerCase();
  const headerBytes = headerText.length;

  const xi = fields.indexOf("x");
  const yi = fields.indexOf("y");
  const zi = fields.indexOf("z");
  if (xi < 0 || yi < 0 || zi < 0) throw new Error("PCD 缺少 x/y/z 字段");

  const positions = new Float32Array(count * 3);

  if (dataType === "ascii") {
    const body = new TextDecoder("utf-8").decode(buffer.slice(headerBytes));
    const rows = body.split("\n");
    let written = 0;
    for (const row of rows) {
      if (!row.trim()) continue;
      const cols = row.trim().split(/\s+/);
      const x = Number(cols[xi]);
      const y = Number(cols[yi]);
      const z = Number(cols[zi]);
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      positions[written * 3] = x;
      positions[written * 3 + 1] = y;
      positions[written * 3 + 2] = z;
      written++;
      if (written >= count) break;
    }
    return { positions: positions.subarray(0, written * 3), count: written };
  }

  // 二进制：按字段算偏移
  const offsetOf = {};
  let stride = 0;
  fields.forEach((name, index) => {
    offsetOf[name] = stride;
    stride += sizes[index] * counts[index];
  });
  const view = new DataView(buffer, headerBytes);
  const typeOf = {};
  fields.forEach((name, index) => (typeOf[name] = types[index]));

  const readerFor = (name) => {
    const off = offsetOf[name];
    const isDouble = typeOf[name] === "F" && sizes[fields.indexOf(name)] === 8;
    return (base) =>
      isDouble ? view.getFloat64(base + off, true) : view.getFloat32(base + off, true);
  };
  const rx = readerFor("x");
  const ry = readerFor("y");
  const rz = readerFor("z");

  let written = 0;
  for (let i = 0; i < count; i++) {
    const base = i * stride;
    if (base + stride > view.byteLength) break;
    const x = rx(base);
    const y = ry(base);
    const z = rz(base);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    positions[written * 3] = x;
    positions[written * 3 + 1] = y;
    positions[written * 3 + 2] = z;
    written++;
  }
  return { positions: positions.subarray(0, written * 3), count: written };
}

/**
 * 按高度着色，沿用原工作台的 HSL 彩虹映射：
 *
 *   hue = 0.66 * (1 - t)   t = (z - minZ) / range
 *
 * 低处蓝紫 → 中段绿 → 高处红，颜色连续变化，比固定色带更容易
 * 看出地面、墙面、天花板各在哪一层。
 */
function heightColor(z, minZ, maxZ) {
  const t = (z - minZ) / Math.max(maxZ - minZ, 1e-6);
  const clamped = Math.min(1, Math.max(0, t));

  // 深色背景下的热力图配色：蓝 → 青 → 绿 → 黄 → 红。
  // 高饱和 + 中高亮度，亮色点浮在暗背景上，密集区域也不会糊成一片。
  //   t=0   地面    蓝紫
  //   t=0.33        青绿
  //   t=0.66        黄
  //   t=1   天花板  红
  const hue = 0.6 * (1 - clamped);          // 0.60(蓝) → 0.00(红)
  const lightness = 0.55 + clamped * 0.15;  // 0.55 → 0.70
  return new THREE.Color().setHSL(hue, 0.95, lightness);
}

/** 由点云生成 THREE.Points。按高度着色，便于分辨地面与墙壁。 */
function buildPoints(positions, count, { size, colorLow, colorHigh, opacity, heightBands }) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));

  const colors = new Float32Array(count * 3);
  const low = new THREE.Color(colorLow);
  const high = new THREE.Color(colorHigh);
  const temp = new THREE.Color();

  // 先求高度范围，再按高度插值着色
  let minZ = Infinity;
  let maxZ = -Infinity;
  for (let i = 2; i < count * 3; i += 3) {
    const z = positions[i];
    if (z < minZ) minZ = z;
    if (z > maxZ) maxZ = z;
  }
  const span = Math.max(maxZ - minZ, 1e-6);
  for (let i = 0; i < count; i++) {
    const z = positions[i * 3 + 2];
    if (heightBands) {
      temp.copy(heightColor(z, minZ, maxZ));
    } else {
      const t = (z - minZ) / span;
      temp.copy(low).lerp(high, Math.min(1, Math.max(0, t)));
    }
    colors[i * 3] = temp.r;
    colors[i * 3 + 1] = temp.g;
    colors[i * 3 + 2] = temp.b;
  }
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));

  const material = new THREE.PointsMaterial({
    size,
    vertexColors: true,
    transparent: opacity < 1,
    opacity,
    sizeAttenuation: true,
  });
  return new THREE.Points(geometry, material);
}

export class MapView3D {
  /**
   * @param {HTMLElement} host 容器
   * @param {object} options
   *   onPick(mapPoint) 用户在地面点击时回调，参数为 {x, y, z}
   */
  constructor(host, options = {}) {
    this.host = host;
    this.onPick = options.onPick || (() => {});
    this.picking = false;

    // 实时扫描最多显示的点数。手机 GPU 更弱，可以调更小。
    this.maxScanPoints = options.maxScanPoints || (
      Math.min(innerWidth, innerHeight) < 700 ? 8000 : 20000
    );
    this.scanCapacity = 0;
    this.scanPoints = null;
    this.scanPointCount = 0;

    this.scene = new THREE.Scene();
    // 深色底：亮色点云浮在暗背景上，层次和细节比浅底更清楚
    this.scene.background = new THREE.Color(0x12161c);

    // ROS 用 Z 向上，Three.js 默认 Y 向上。
    //
    // 不能旋转 root：之前 root 绕 X 转了 -90°，相机又设 up=(0,0,1)，
    // 两者叠加等于转了两次，地图就立起来了。
    //
    // 正确做法是**数据保持 ROS 原始坐标**，只把相机的 up 设成 Z 轴，
    // 让视角以 Z 为上即可。所有点云、路径、机器人都用原始坐标，简单直白。
    this.root = new THREE.Group();   // 保留这层容器，方便统一增删
    this.scene.add(this.root);

    this.camera = new THREE.PerspectiveCamera(55, 1, 0.1, 2000);
    this.camera.up.set(0, 0, 1);              // 以 ROS 的 Z 轴为上
    this.camera.position.set(12, -12, 10);    // 斜俯视

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    host.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 1;
    this.controls.maxDistance = 200;

    this.scene.add(new THREE.AmbientLight(0xffffff, 2.0));
    const key = new THREE.DirectionalLight(0xffffff, 1.2);
    key.position.set(8, -6, 14);
    this.scene.add(key);

    // 分组：各自独立开关，互不影响
    this.groups = {
      map: new THREE.Group(),
      compare: new THREE.Group(),   // 处理前后的另一份点云，用于对比
      scan: new THREE.Group(),
      grid: new THREE.Group(),       // 导航规划栅格
      scanInput: new THREE.Group(),
      scanOccupied: new THREE.Group(),
      scanInflated: new THREE.Group(),
      scanPath: new THREE.Group(),
      reference: new THREE.Group(),  // z=0 水平参考网格
      ground: new THREE.Group(),     // 地面候选高亮
      path: new THREE.Group(),
      robot: new THREE.Group(),
      //: 建图/导航走过的轨迹（黄色线）
      trajectory: new THREE.Group(),
    };
    Object.values(this.groups).forEach((g) => this.root.add(g));

    this._buildGroundPicker();
    this._buildRobot();
    this._buildPathLine();
    this._buildTrajectory();
    this._buildGrid();

    this.raycaster = new THREE.Raycaster();
    this.pointer = new THREE.Vector2();
    this._dragOrigin = null;      // 按下时的地面点，拖动时用来算朝向

    this.renderer.domElement.addEventListener("pointerdown", (e) => this._onPointerDown(e));
    this.renderer.domElement.addEventListener("pointermove", (e) => this._onPointerMove(e));
    this.renderer.domElement.addEventListener("pointerup", (e) => this._onPointerUp(e));
    this.renderer.domElement.addEventListener("pointercancel", (e) => this._onPointerUp(e));

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(host);
    this.resize();

    this._animate = this._animate.bind(this);
    requestAnimationFrame(this._animate);
  }

  // ── 场景元素 ──────────────────────────────────────────
  /** 建图轨迹：一条黄色折线 + 当前位置的方块。 */
  _buildTrajectory() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3), 3));
    const material = new THREE.LineBasicMaterial({
      color: 0xffd85c,
      linewidth: 2,
    });
    this.trajectoryLine = new THREE.Line(geometry, material);
    this.trajectoryLine.visible = false;
    this.groups.trajectory.add(this.trajectoryLine);

    // 当前位置由机器人标记表示，轨迹只画线，不再额外加三轴坐标
  }

  /**
   * 更新建图轨迹。points 是 [[x, y, z], ...]，按 ROS 坐标。
   * 轨迹点少于 2 个时只显示当前位置标记。
   */
  setTrajectory(points) {
    if (!points || points.length < 2) {
      this.trajectoryLine.visible = false;
      return;
    }

    const positions = new Float32Array(points.length * 3);
    points.forEach((p, i) => {
      positions[i * 3] = p[0];
      positions[i * 3 + 1] = p[1];
      positions[i * 3 + 2] = p[2] || 0;
    });

    this.trajectoryLine.geometry.dispose();
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    this.trajectoryLine.geometry = geometry;
    this.trajectoryLine.visible = true;
  }

  _buildGrid() {
    const size = 100;
    const divisions = 100;
    // GridHelper 默认躺在 XZ 平面（Y 向上）。ROS 的地面是 XY 平面，
    // 所以绕 X 转 90° 让它躺到 XY 上，高度放在 z 略低于 0。
    // 深色底下的网格：主线略亮、次线更暗
    const grid = new THREE.GridHelper(size, divisions, 0x526079, 0x26344a);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -0.01;
    this.groups.reference.add(grid);
    this.groups.reference.visible = true;
  }

  _buildGroundPicker() {
    // 一个不可见的水平面，用于把屏幕点击反算成地图上的 (x, y)
    const geometry = new THREE.PlaneGeometry(2000, 2000);
    const material = new THREE.MeshBasicMaterial({ visible: false, side: THREE.DoubleSide });
    this.groundPlane = new THREE.Mesh(geometry, material);
    this.root.add(this.groundPlane);   // 就在 ROS 的 XY 平面上，无需额外旋转
  }

  /**
   * 机器人标记：一个带朝向的小圆点。
   *
   * 原来的黑方块 + 蓝色圆环尺寸接近真实车体，在俯视时占很大一块，
   * 反而挡住点云。这里缩小到 0.18 米半径，只保留「在哪、朝哪」两件事。
   */
  _buildRobot() {
    const radius = 0.18;

    // 底盘：浅色小圆
    const dot = new THREE.Mesh(
      new THREE.CircleGeometry(radius, 24),
      new THREE.MeshBasicMaterial({ color: 0x007aff, side: THREE.DoubleSide }),
    );
    dot.position.z = 0.02;

    // 描边：深色底上用青绿，和点云的热力色调区分开
    const outline = new THREE.Mesh(
      new THREE.RingGeometry(radius, radius * 1.3, 24),
      new THREE.MeshBasicMaterial({
        color: 0x00e5c0, side: THREE.DoubleSide, transparent: true, opacity: 0.95,
      }),
    );
    outline.position.z = 0.015;

    // 朝向：一个小三角，指向 +X
    const arrow = new THREE.Mesh(
      new THREE.ConeGeometry(radius * 0.45, radius * 0.9, 3),
      new THREE.MeshBasicMaterial({ color: 0xffffff }),
    );
    arrow.rotation.z = -Math.PI / 2;
    arrow.position.set(radius * 1.15, 0, 0.025);

    this.robot = new THREE.Group();
    this.robot.add(outline, dot, arrow);
    this.robot.visible = false;
    this.groups.robot.add(this.robot);
  }


  _buildPathLine() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3), 3));
    const material = new THREE.LineBasicMaterial({ color: 0xa855f7, depthTest: false, depthWrite: false });
    this.pathLine = new THREE.Line(geometry, material);
    this.pathLine.renderOrder = 9;
    this.pathLine.visible = false;
    this.groups.path.add(this.pathLine);

    const goalMaterial = new THREE.MeshBasicMaterial({ color: 0xff3b30, depthTest: false, depthWrite: false });
    const dot = new THREE.Mesh(new THREE.SphereGeometry(0.16, 16, 16), goalMaterial);
    const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.13, 0.48, 12), goalMaterial);
    arrow.rotation.z = -Math.PI / 2; // +X at yaw=0
    arrow.position.x = 0.38;
    dot.renderOrder = arrow.renderOrder = 10;
    this.goalMarker = new THREE.Group();
    this.goalMarker.add(dot, arrow);
    this.goalMarker.visible = false;
    this.root.add(this.goalMarker);
    this.localTarget = new THREE.Mesh(
      new THREE.SphereGeometry(0.12, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0x3b82f6, depthTest: false, depthWrite: false }),
    );
    this.localTarget.renderOrder = 11;
    this.localTarget.visible = false;
    this.root.add(this.localTarget);
  }

  // ── 数据写入 ──────────────────────────────────────────
  /** 静态地图（项目 PCD）。points 来自 HTTP 读取后解析。 */
  setStaticCloud(parsed) {
    this._replaceGroup(this.groups.map, () => {
      if (!parsed || !parsed.count) return [];
      const points = buildPoints(parsed.positions, parsed.count, {
        size: 0.05,
        colorLow: 0x7a8794,
        colorHigh: 0xa8b8c8,
        opacity: 1,
        heightBands: true,
      });
      return [points];
    });
    this.groups.map.visible = true;
  }

  /**
   * 实时扫描（/cloud_registered）。
   *
   * 每秒刷新十几次，不能每次重建 BufferGeometry：
   * - 首次创建后复用同一对象，只更新顶点数据
   * - 点数超过上限先抽稀，手机端才扛得住
   * - 预分配容量，避免频繁扩容
   */
  setScanCloud(parsed) {
    if (!parsed || !parsed.count) {
      this.groups.scan.visible = false;
      return;
    }

    const limited = decimate(parsed.positions, parsed.count, this.maxScanPoints);

    if (!this.scanPoints) {
      this.scanCapacity = Math.max(limited.count, 1000);
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute(
        "position",
        new THREE.BufferAttribute(new Float32Array(this.scanCapacity * 3), 3),
      );
      geometry.setAttribute(
        "color",
        new THREE.BufferAttribute(new Float32Array(this.scanCapacity * 3), 3),
      );
      geometry.setDrawRange(0, 0);
      const material = new THREE.PointsMaterial({
        size: 0.05,
        vertexColors: true,
        transparent: true,
        opacity: 0.85,
        sizeAttenuation: true,
      });
      this.scanPoints = new THREE.Points(geometry, material);
      this.scanPoints.frustumCulled = false; // 点云经常跨越视锥，关掉省判断
      this.groups.scan.add(this.scanPoints);
    }

    this.scanPoints.material.opacity = parsed.unconfirmed ? 0.45 : 0.85;
    const previewColor = parsed.unconfirmed ? new THREE.Color(0xffb020) : null;
    const geometry = this.scanPoints.geometry;
    // 点数超出预分配容量时扩容（数组翻倍，避免每帧重分配）
    if (limited.count > this.scanCapacity) {
      this.scanCapacity = limited.count * 2;
      geometry.setAttribute(
        "position",
        new THREE.BufferAttribute(new Float32Array(this.scanCapacity * 3), 3),
      );
      geometry.setAttribute(
        "color",
        new THREE.BufferAttribute(new Float32Array(this.scanCapacity * 3), 3),
      );
    }

    const positionAttr = geometry.getAttribute("position");
    const colorAttr = geometry.getAttribute("color");
    positionAttr.array.set(limited.positions, 0);
    positionAttr.needsUpdate = true;

    // 按高度着色，与静态地图同一套彩虹映射，便于对照建图效果
    let minZ = Infinity;
    let maxZ = -Infinity;
    for (let i = 2; i < limited.count * 3; i += 3) {
      const z = limited.positions[i];
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }
    for (let i = 0; i < limited.count; i++) {
      const color = previewColor || heightColor(limited.positions[i * 3 + 2], minZ, maxZ);
      colorAttr.array[i * 3] = color.r;
      colorAttr.array[i * 3 + 1] = color.g;
      colorAttr.array[i * 3 + 2] = color.b;
    }
    colorAttr.needsUpdate = true;

    geometry.setDrawRange(0, limited.count);
    this.groups.scan.visible = true;
    this.scanPointCount = limited.count;
  }

  /** 栅格层（可通行/禁行/风险），来自 HTTP /api/layers。 */
  /**
   * 显示栅格层。用**体素方块**而不是点 —— 这些是 OctoMap 的占据体素
   * 与规划层的通行判定结果，画成方块才能看出格子边界和实际尺寸。
   *
   * 体素数量可能上千，用 InstancedMesh 一次绘制，避免每格一个对象。
   */
  setLayerPoints(name, points, resolution = 0.3) {
    const key = "layer-" + name;
    const existing = this.groups.grid.getObjectByName(key);
    if (existing) {
      this.groups.grid.remove(existing);
      existing.geometry.dispose();
      existing.material.dispose();
    }
    if (!points || !points.length) return;

    const style = {
      traversable: { color: 0x34c759, opacity: 0.45 },
      preblocked: { color: 0xff3b30, opacity: 0.85 },
      risk: { color: 0xffcc00, opacity: 0.6 },
      occupied: { color: 0xff9500, opacity: 0.75 },
    }[name] || { color: 0x888888, opacity: 0.6 };

    // 体素方块，略小于分辨率，格子之间留缝隙看得更清
    const size = Math.max(0.04, resolution * 0.92);
    const geometry = new THREE.BoxGeometry(size, size, size);
    const material = new THREE.MeshLambertMaterial({
      color: style.color,
      transparent: style.opacity < 1,
      opacity: style.opacity,
    });

    const mesh = new THREE.InstancedMesh(geometry, material, points.length);
    const matrix = new THREE.Matrix4();
    points.forEach((p, i) => {
      matrix.makeTranslation(p[0], p[1], p[2]);
      mesh.setMatrixAt(i, matrix);
    });
    mesh.instanceMatrix.needsUpdate = true;
    mesh.name = key;
    mesh.frustumCulled = false;
    this.groups.grid.add(mesh);
    this.groups.grid.visible = true;
  }


  /**
   * 指定初始位姿的标记：蓝色圆点 + 朝向箭头。
   * 箭头方向跟着拖动实时变，比让人填角度数字直观。
   */
  setStartPoseMarker(x, y, z, yawRad) {
    if (this.startPoseMarker) {
      this.root.remove(this.startPoseMarker);
      this.startPoseMarker.traverse((child) => {
        if (child.geometry) child.geometry.dispose();
        if (child.material) child.material.dispose();
      });
      this.startPoseMarker = null;
    }
    if (x === null || x === undefined) return;

    const group = new THREE.Group();
    group.position.set(x, y, z + 0.05);

    const dot = new THREE.Mesh(
      new THREE.CircleGeometry(0.3, 24),
      new THREE.MeshBasicMaterial({
        color: 0x007aff, transparent: true, opacity: 0.6,
        side: THREE.DoubleSide,
      }),
    );
    group.add(dot);

    // 箭头沿 +X，绕 Z 转到 yaw
    const arrow = new THREE.Mesh(
      new THREE.ConeGeometry(0.14, 0.6, 12),
      new THREE.MeshBasicMaterial({ color: 0x007aff }),
    );
    arrow.rotation.z = -Math.PI / 2;
    const pivot = new THREE.Group();
    pivot.rotation.z = yawRad || 0;
    arrow.position.set(0.5, 0, 0);
    pivot.add(arrow);
    group.add(pivot);

    this.startPoseMarker = group;
    this.root.add(group);
  }

  clearStartPoseMarker() {
    this.setStartPoseMarker(null, null, 0, 0);
  }

  /** 高亮地面候选平面（绿色）。 */
  setGroundCandidate(points) {
    const existing = this.groups.ground.getObjectByName("ground-candidate");
    if (existing) {
      this.groups.ground.remove(existing);
      existing.geometry.dispose();
      existing.material.dispose();
    }
    if (!points || !points.length) return;

    const positions = new Float32Array(points.length * 3);
    points.forEach((p, i) => {
      positions[i * 3] = p[0];
      positions[i * 3 + 1] = p[1];
      positions[i * 3 + 2] = p[2] + 0.03;
    });
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    const material = new THREE.PointsMaterial({
      color: 0x34c759, size: 0.12, transparent: true, opacity: 0.9,
      sizeAttenuation: true,
    });
    const object = new THREE.Points(geometry, material);
    object.name = "ground-candidate";
    this.groups.ground.add(object);
    this.groups.ground.visible = true;
  }

  /** 对比点云：与静态地图叠加，看处理前后差异。 */
  setCompareCloud(parsed) {
    this._replaceGroup(this.groups.compare, () => {
      if (!parsed || !parsed.count) return [];
      return [buildPoints(parsed.positions, parsed.count, {
        size: 0.04,
        colorLow: 0x2f9e44,
        colorHigh: 0x8ce99a,
        opacity: 0.5,
      })];
    });
    this.groups.compare.visible = Boolean(parsed && parsed.count);
  }

  clearCompareCloud() {
    this._replaceGroup(this.groups.compare, () => []);
    this.groups.compare.visible = false;
  }

  /** 机器人位姿（map 系）。yaw 为弧度。 */
  /** 隐藏机器人标记（结束建图、换地图时用）。 */
  clearRobotPose() {
    if (this.robot) this.robot.visible = false;
  }

  setRobotPose(x, y, z, yaw) {
    // ROS 系：yaw 绕 Z。标记默认朝 +X，yaw=0 时方向一致。
    this.robot.position.set(x, y, Math.max(0, z));
    this.robot.rotation.z = yaw;
    this.robot.visible = true;
  }

  /** 目的地与规划路径独立显示：选点成功不表示已有路径。 */
  setGoalMarker(point) {
    this.goalMarker.visible = Boolean(point);
    if (point) {
      this.goalMarker.position.set(point.x, point.y, point.z + 0.2);
      this.goalMarker.rotation.z = point.yaw;
    }
  }

  setScanGridPoints(layer, positions, color, size, opacity) {
    this._replaceGroup(this.groups[layer], () => {
      if (!positions?.length) return [];
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
      return [new THREE.Points(geometry, new THREE.PointsMaterial({
        color, size, transparent: true, opacity, depthWrite: false,
      }))];
    });
  }

  setScanPath(points) {
    this._replaceGroup(this.groups.scanPath, () => {
      if (!points || points.length < 2) return [];
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.Float32BufferAttribute(points.flat(), 3));
      const line = new THREE.Line(geometry,
        new THREE.LineBasicMaterial({ color: 0x22d3ee, depthTest: false, depthWrite: false }));
      line.renderOrder = 10;
      return [line];
    });
  }

  setLocalTarget(point) {
    this.localTarget.visible = Boolean(point);
    if (point) this.localTarget.position.set(point.x, point.y, point.z);
  }

  /** 规划路径（map 系点列）。 */
  setPath(points) {
    if (!points || points.length < 2) {
      this.pathLine.visible = false;
      return;
    }
    const positions = new Float32Array(points.length * 3);
    points.forEach((p, i) => {
      positions[i * 3] = p[0];
      positions[i * 3 + 1] = p[1];
      positions[i * 3 + 2] = p[2] + 0.05;
    });
    this.pathLine.geometry.dispose();
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    this.pathLine.geometry = geometry;
    this.pathLine.visible = true;
  }

  setGroupVisible(name, visible) {
    if (this.groups[name]) this.groups[name].visible = visible;
  }

  // ── 视角 ──────────────────────────────────────────────
  /** 把相机框到当前可见内容。ROS 系：Z 是高度。 */
  resetView() {
    const box = new THREE.Box3();
    // 静态地图、对比点云、实时扫描都纳入取景范围。
    // 建图时前两组是空的，只看 map/compare 会把相机停在默认位置，
    // 实时点云可能刚好在视野外。
    for (const name of ["map", "compare", "scan"]) {
      this.groups[name].children.forEach((child) => {
        if (child.userData.empty) return;
        box.expandByObject(child);
      });
    }

    if (box.isEmpty()) {
      this.controls.target.set(0, 0, 0);
      this.camera.position.set(10, -14, 12);
    } else {
      const center = box.getCenter(new THREE.Vector3());
      const radius = Math.max(box.getSize(new THREE.Vector3()).length() * 0.6, 3);
      this.controls.target.copy(center);
      // 斜上方 45°，看得见地面也能看清墙面
      this.camera.position.set(
        center.x + radius * 0.8,
        center.y - radius * 0.8,
        center.z + radius * 0.9,
      );
    }
    this.controls.update();
  }

  /** 俯视：沿 Z 轴向下看。 */
  topView() {
    const target = this.controls.target;
    this.camera.up.set(0, 1, 0);
    this.camera.position.set(target.x, target.y, target.z + 20);
    this.controls.update();
    this.camera.up.set(0, 0, 1);
  }

  /**
   * 缩放。步长从 1.2 提到 1.45：原来点好几次才有一点变化，很难用。
   * 同时设上下限，避免缩到看不见或穿模。
   */
  zoom(delta) {
    const offset = this.camera.position.clone().sub(this.controls.target);
    const distance = offset.length();
    const scale = delta > 0 ? 1 / 1.45 : 1.45;
    const next = Math.min(
      this.maxDistance ?? 200,
      Math.max(this.minDistance ?? 1.5, distance * scale),
    );
    offset.setLength(next);
    this.camera.position.copy(this.controls.target).add(offset);
    this.controls.update();
  }

  // ── 交互 ──────────────────────────────────────────────
  setPicking(enabled) {
    this.picking = enabled;
    // 必须关掉 OrbitControls：否则拖动会被当成旋转视角，
    // 选点的 pointermove 根本收不到（原工作台也是这么做的）
    this.controls.enabled = !enabled;
    this.renderer.domElement.style.cursor = enabled ? "crosshair" : "grab";
    if (!enabled) {
      this._dragOrigin = null;
      this._lastDraggedYaw = null;
    }
  }

  /**
   * 屏幕坐标 → 地面交点（ROS 系 x/y）。
   *
   * 关键：root 节点绕 X 轴转了 -90°，所以 ROS 的水平面在世界坐标里的
   * 法向是 (0, 1, 0)，不是 (0, 0, 1)。用法向搞错的平面去求交，射线
   * 几乎与平面平行，交点会乱飞 —— 表现就是朝向只在几个值之间跳。
   *
   * 最稳的做法是直接让 root 自己做 raycast：把射线变换到 root 的局部
   * 空间，此时地面就是 z=0，再求交，最后不用转回来。
   */
  _groundPointAt(event) {
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
    this.raycaster.setFromCamera(this.pointer, this.camera);

    // root 不再旋转，射线直接在场景空间求交即可。
    // ROS 的地面就是 z=0 平面，法向 (0,0,1)。
    const plane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
    const hit = new THREE.Vector3();
    if (!this.raycaster.ray.intersectPlane(plane, hit)) return null;
    return { x: hit.x, y: hit.y, z: 0 };
  }

  /**
   * 选点交互照搬原工作台：**按下定位置，拖动定朝向，松手完成**。
   *
   * 单击也能用（朝向沿用上次），但拖一下更自然 —— yaw 靠鼠标方向
   * 画出来，不用让人填角度数字。
   */
  _onPointerDown(event) {
    if (!this.picking || event.button !== 0) return;
    if (event.shiftKey) return;          // shift 留给旋转视角

    const point = this._groundPointAt(event);
    if (!point) return;

    this._dragOrigin = point;
    // 先只报位置，朝向等拖动
    this.onPick({ ...point, yaw: null, dragging: true });
    this.renderer.domElement.setPointerCapture(event.pointerId);
  }

  _onPointerMove(event) {
    if (!this.picking || !this._dragOrigin) return;
    const current = this._groundPointAt(event);
    if (!current) return;

    const dx = current.x - this._dragOrigin.x;
    const dy = current.y - this._dragOrigin.y;
    // 原工作台是 0.05，太小会抖动，这里取 0.08 折中
    if (Math.hypot(dx, dy) < 0.08) return;

    const yawRad = Math.atan2(dy, dx);
    this._lastDraggedYaw = yawRad;
    this.onPick({
      x: this._dragOrigin.x,
      y: this._dragOrigin.y,
      z: 0,
      yaw: yawRad,
      dragging: true,
    });
  }

  _onPointerUp(event) {
    if (!this._dragOrigin) return;
    const origin = this._dragOrigin;
    const yaw = this._lastDraggedYaw ?? null;
    this._dragOrigin = null;
    this._lastDraggedYaw = null;
    try {
      this.renderer.domElement.releasePointerCapture(event.pointerId);
    } catch {
      /* 没捕获成功时忽略 */
    }
    // 松手即完成，位置与朝向一起交出去
    this.onPick({ ...origin, yaw, dragging: false });
  }

  // ── 内部 ──────────────────────────────────────────────
  _replaceGroup(group, factory) {
    while (group.children.length) {
      const child = group.children.pop();
      if (child.geometry) child.geometry.dispose();
      if (child.material) child.material.dispose();
    }
    factory().forEach((object) => group.add(object));
  }

  resize() {
    const width = this.host.clientWidth || 640;
    const height = this.host.clientHeight || 420;
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / Math.max(1, height);
    this.camera.updateProjectionMatrix();
  }

  _animate() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    requestAnimationFrame(this._animate);
  }

  dispose() {
    this.resizeObserver.disconnect();
    this.renderer.dispose();
    this.host.innerHTML = "";
  }
}

export { parsePointCloud2, parsePcd };
