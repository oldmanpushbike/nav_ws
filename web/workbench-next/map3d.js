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

/** 由点云生成 THREE.Points。按高度着色，便于分辨地面与墙壁。 */
function buildPoints(positions, count, { size, colorLow, colorHigh, opacity }) {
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
    const t = (positions[i * 3 + 2] - minZ) / span;
    temp.copy(low).lerp(high, Math.min(1, Math.max(0, t)));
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
    this.scene.background = new THREE.Color(0xeef1f4);

    this.camera = new THREE.PerspectiveCamera(55, 1, 0.1, 2000);
    this.camera.position.set(8, 8, 12);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    host.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.maxPolarAngle = Math.PI * 0.495; // 不穿到地面以下

    this.scene.add(new THREE.AmbientLight(0xffffff, 1.6));
    const key = new THREE.DirectionalLight(0xffffff, 1.1);
    key.position.set(6, 12, 8);
    this.scene.add(key);

    // 分组：各自独立开关，互不影响
    this.groups = {
      map: new THREE.Group(),
      compare: new THREE.Group(),   // 处理前后的另一份点云，用于对比
      scan: new THREE.Group(),
      grid: new THREE.Group(),
      path: new THREE.Group(),
      robot: new THREE.Group(),
    };
    Object.values(this.groups).forEach((g) => this.scene.add(g));

    this._buildGroundPicker();
    this._buildRobot();
    this._buildPathLine();
    this._buildGrid();

    this.raycaster = new THREE.Raycaster();
    this.pointer = new THREE.Vector2();
    this.renderer.domElement.addEventListener("pointerdown", (e) => this._onPointerDown(e));

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(host);
    this.resize();

    this._animate = this._animate.bind(this);
    requestAnimationFrame(this._animate);
  }

  // ── 场景元素 ──────────────────────────────────────────
  _buildGrid() {
    const size = 60;
    const divisions = 60;
    const grid = new THREE.GridHelper(size, divisions, 0xc9d3dc, 0xe3e9ee);
    grid.position.y = -0.01;
    this.groups.grid.add(grid);
    this.groups.grid.visible = false;
  }

  _buildGroundPicker() {
    // 一个不可见的水平面，用于把屏幕点击反算成地图上的 (x, y)
    const geometry = new THREE.PlaneGeometry(2000, 2000);
    const material = new THREE.MeshBasicMaterial({ visible: false });
    this.groundPlane = new THREE.Mesh(geometry, material);
    this.groundPlane.rotation.x = -Math.PI / 2;
    this.scene.add(this.groundPlane);
  }

  _buildRobot() {
    const body = new THREE.Mesh(
      new THREE.BoxGeometry(0.6, 0.25, 0.85),
      new THREE.MeshLambertMaterial({ color: 0x1d1d1f }),
    );
    body.position.y = 0.18;

    // 机头指向 +X，用一个小锥体标出来
    const nose = new THREE.Mesh(
      new THREE.ConeGeometry(0.14, 0.3, 12),
      new THREE.MeshLambertMaterial({ color: 0x007aff }),
    );
    nose.rotation.z = -Math.PI / 2;
    nose.position.set(0.52, 0.18, 0);

    // 相机朝后，方便看清朝向
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.42, 0.5, 32),
      new THREE.MeshBasicMaterial({ color: 0x007aff, side: THREE.DoubleSide, transparent: true, opacity: 0.5 }),
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.y = 0.02;

    this.robot = new THREE.Group();
    this.robot.add(body, nose, ring);
    this.robot.visible = false;
    this.groups.robot.add(this.robot);
  }

  _buildPathLine() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3), 3));
    const material = new THREE.LineBasicMaterial({ color: 0x00a896, linewidth: 2 });
    this.pathLine = new THREE.Line(geometry, material);
    this.pathLine.visible = false;
    this.groups.path.add(this.pathLine);

    this.goalMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.16, 16, 16),
      new THREE.MeshLambertMaterial({ color: 0xff3b30 }),
    );
    this.goalMarker.visible = false;
    this.groups.path.add(this.goalMarker);
  }

  // ── 数据写入 ──────────────────────────────────────────
  /** 静态地图（项目 PCD）。points 来自 HTTP 读取后解析。 */
  setStaticCloud(parsed) {
    this._replaceGroup(this.groups.map, () => {
      if (!parsed || !parsed.count) return [];
      const points = buildPoints(parsed.positions, parsed.count, {
        size: 0.045,
        colorLow: 0x8b98a8,
        colorHigh: 0xd8dee5,
        opacity: 1,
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

    // 按高度着色
    let minZ = Infinity;
    let maxZ = -Infinity;
    for (let i = 2; i < limited.count * 3; i += 3) {
      const z = limited.positions[i];
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }
    const span = Math.max(maxZ - minZ, 1e-6);
    const low = new THREE.Color(0xff7ac4);
    const high = new THREE.Color(0xb14de0);
    const temp = new THREE.Color();
    for (let i = 0; i < limited.count; i++) {
      const t = (limited.positions[i * 3 + 2] - minZ) / span;
      temp.copy(low).lerp(high, Math.min(1, Math.max(0, t)));
      colorAttr.array[i * 3] = temp.r;
      colorAttr.array[i * 3 + 1] = temp.g;
      colorAttr.array[i * 3 + 2] = temp.b;
    }
    colorAttr.needsUpdate = true;

    geometry.setDrawRange(0, limited.count);
    this.groups.scan.visible = true;
    this.scanPointCount = limited.count;
  }

  /** 栅格层（可通行/禁行/风险），来自 HTTP /api/layers。 */
  setLayerPoints(name, points) {
    const existing = this.groups.grid.getObjectByName("layer-" + name);
    if (existing) {
      this.groups.grid.remove(existing);
      existing.geometry.dispose();
      existing.material.dispose();
    }
    if (!points || !points.length) return;

    const positions = new Float32Array(points.length * 3);
    points.forEach((p, i) => {
      positions[i * 3] = p[0];
      positions[i * 3 + 1] = p[1];
      positions[i * 3 + 2] = p[2] + 0.02;
    });
    const colors = {
      traversable: { size: 0.09, color: 0x34c759, opacity: 0.5 },
      preblocked: { size: 0.1, color: 0xff3b30, opacity: 0.75 },
      risk: { size: 0.09, color: 0xffcc00, opacity: 0.6 },
      occupied: { size: 0.09, color: 0xff9500, opacity: 0.7 },
    }[name] || { size: 0.08, color: 0x888888, opacity: 0.6 };

    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    const material = new THREE.PointsMaterial({
      size: colors.size,
      color: colors.color,
      transparent: true,
      opacity: colors.opacity,
      sizeAttenuation: true,
    });
    const pointsObj = new THREE.Points(geometry, material);
    pointsObj.name = "layer-" + name;
    this.groups.grid.add(pointsObj);
    this.groups.grid.visible = true;
  }

  /** 机器人位姿（map 系）。yaw 为弧度。 */
  setRobotPose(x, y, z, yaw) {
    this.robot.position.set(x, y, Math.max(0, z - 0.35));
    this.robot.rotation.y = -(yaw + Math.PI / 2);
    this.robot.visible = true;
  }

  /** 规划路径（map 系点列）。 */
  setPath(points) {
    if (!points || points.length < 2) {
      this.pathLine.visible = false;
      this.goalMarker.visible = false;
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

    const last = points[points.length - 1];
    this.goalMarker.position.set(last[0], last[1], last[2] + 0.2);
    this.goalMarker.visible = true;
  }

  setGroupVisible(name, visible) {
    if (this.groups[name]) this.groups[name].visible = visible;
  }

  // ── 视角 ──────────────────────────────────────────────
  resetView() {
    const box = new THREE.Box3();
    Object.values(this.groups).forEach((group) => {
      if (group.visible) box.expandByObject(group);
    });
    if (box.isEmpty()) {
      this.camera.position.set(8, 8, 12);
      this.controls.target.set(0, 0, 0);
    } else {
      const center = box.getCenter(new THREE.Vector3());
      const size = box.getSize(new THREE.Vector3()).length();
      this.controls.target.copy(center);
      this.camera.position.set(
        center.x + size * 0.5,
        center.y + size * 0.75,
        center.z + size * 0.5,
      );
    }
    this.controls.update();
  }

  topView() {
    const target = this.controls.target;
    this.camera.position.set(target.x, target.y + 18, target.z + 0.01);
    this.controls.update();
  }

  zoom(delta) {
    const direction = new THREE.Vector3();
    this.camera.getWorldDirection(direction);
    const distance = Math.max(1, direction.length());
    this.camera.position.addScaledVector(direction, delta * 4);
    this.controls.update();
  }

  // ── 交互 ──────────────────────────────────────────────
  setPicking(enabled) {
    this.picking = enabled;
    this.renderer.domElement.style.cursor = enabled ? "crosshair" : "grab";
  }

  _onPointerDown(event) {
    if (!this.picking || event.button !== 0) return;
    // 拖动视角时不触发选点
    if (event.shiftKey) return;

    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
    this.raycaster.setFromCamera(this.pointer, this.camera);

    const hits = this.raycaster.intersectObject(this.groundPlane);
    if (!hits.length) return;
    const point = hits[0].point;
    this.onPick({ x: point.x, y: point.z, z: 0 });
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
