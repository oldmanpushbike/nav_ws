/* 模拟指针事件，验证选点交互：按下定位置、拖动定朝向、松手完成。 */
import { readFileSync } from "node:fs";

// 最小 three.js 桩件
const calls = { pick: [], controls: [] };
class V3 { constructor(x=0,y=0,z=0){this.x=x;this.y=y;this.z=z;} clone(){return new V3(this.x,this.y,this.z);} }
let groundHit = { x: 1, y: 2, z: 0 };

const THREE = {
  Vector2: class { constructor(){this.x=0;this.y=0;} },
  Vector3: V3,
  Plane: class { constructor(){} },
  Raycaster: class {
    constructor(){ this.setFromCamera = () => {
      // 用一个可变的 mock ray，intersectPlane 直接返回 groundHit
      this.ray = { intersectPlane: (_p, out) => {
        out.x = groundHit.x; out.y = groundHit.y; out.z = 0; return true;
      }};
    }; }
  },
  Group: class { constructor(){this.rotation={x:0,z:0};this.children=[];}
    add(){} remove(){} worldToLocal(v){return v;} },
};

function makeView() {
  const handlers = {};
  const dom = {
    style: {}, addEventListener: (n, f) => (handlers[n] = f),
    setPointerCapture(){}, releasePointerCapture(){},
    getBoundingClientRect: () => ({ left:0, top:0, width:800, height:600 }),
  };
  return {
    view: {
      picking: false,
      controls: { enabled: true },
      raycaster: new THREE.Raycaster(),
      pointer: new THREE.Vector2(),
      camera: {},
      renderer: { domElement: dom },
      root: { worldToLocal: (v) => v },
      _dragOrigin: null,
      _lastDraggedYaw: null,
      onPick: (p) => calls.pick.push(p),
      setPicking(enabled) {
        this.picking = enabled;
        this.controls.enabled = !enabled;
        calls.controls.push(enabled);
        if (!enabled) this._dragOrigin = null;
      },
      _groundPointAt: null, _onPointerDown: null, _onPointerMove: null, _onPointerUp: null,
    },
    handlers,
  };
}

// 从源文件摘出这几个方法绑定到桩件上
const src = readFileSync(new URL('../web/workbench-next/map3d.js', import.meta.url), "utf8");
function extract(name) {
  const i = src.indexOf(`  ${name}(`);
  if (i < 0) throw new Error("找不到 " + name);
  let depth = 0, started = false, j = i;
  for (; j < src.length; j++) {
    if (src[j] === "{") { depth++; started = true; }
    else if (src[j] === "}") { depth--; if (started && depth === 0) { j++; break; } }
  }
  return src.slice(i, j);
}

const { view, handlers } = makeView();
const body = ["_groundPointAt", "_onPointerDown", "_onPointerMove", "_onPointerUp"]
  .map(extract).join("\n");
// 用 class 包一层，让这些方法能互相调用 this.xxx
const factory = new Function("THREE", `return class { ${body} };`);
const Impl = factory(THREE);
const impl = new Impl();
for (const name of ["_groundPointAt", "_onPointerDown", "_onPointerMove", "_onPointerUp"]) {
  view[name] = impl[name].bind(view);
}

let pass = 0, fail = 0;
const check = (n, ok, d="") => { ok ? pass++ : fail++; console.log(`  ${ok?"✔":"✘"} ${n}${d?"  "+d:""}`); };

console.log("选点交互");
view.setPicking(true);
check("进入选点后禁用视角旋转", view.controls.enabled === false);

// 按下
groundHit = { x: 3.0, y: -1.0, z: 0 };
view._onPointerDown({ button: 0, clientX: 400, clientY: 300, pointerId: 1 });
check("按下上报位置", calls.pick.length === 1 && calls.pick[0].x === 3.0,
      JSON.stringify(calls.pick[0] && {x:calls.pick[0].x, dragging:calls.pick[0].dragging}));
check("按下时标记 dragging", calls.pick[0].dragging === true);

// 拖动：向右 2m → yaw ≈ 0
groundHit = { x: 5.0, y: -1.0, z: 0 };
view._onPointerMove({ clientX: 460, clientY: 300, pointerId: 1 });
const last = calls.pick[calls.pick.length - 1];
check("拖动算出朝向", Math.abs(last.yaw) < 0.01, `yaw=${last.yaw?.toFixed(3)}`);

// 拖动：向上 2m → yaw ≈ +90°
groundHit = { x: 3.0, y: 1.0, z: 0 };
view._onPointerMove({ clientX: 400, clientY: 240, pointerId: 1 });
const last2 = calls.pick[calls.pick.length - 1];
check("向上拖动 yaw ≈ 90°", Math.abs(last2.yaw - Math.PI/2) < 0.05,
      `yaw=${(last2.yaw*180/Math.PI).toFixed(0)}°`);

// 松手：只通知一次 dragging=false，不代表提交
groundHit = { x: 3.0, y: 1.0, z: 0 };
view._onPointerUp({ pointerId: 1 });
const done = calls.pick[calls.pick.length - 1];
check("松手上报 dragging=false", done.dragging === false);
check("松手保留位置", done.x === 3.0 && done.y === -1.0, `(${done.x}, ${done.y})`);
check("松手保留朝向", Math.abs(done.yaw - Math.PI/2) < 0.05);
check("松手后仍在选点模式", view.picking === true && view.controls.enabled === false);
check("松手后可继续调整", view._dragOrigin === null,
      "下一次按下应能重新开始");

// 再拖一次：覆盖上一次的朝向（按下与移动要给不同的地面点）
groundHit = { x: 6.0, y: 2.0, z: 0 };
view._onPointerDown({ button: 0, clientX: 400, clientY: 300, pointerId: 2 });
groundHit = { x: 8.0, y: 2.0, z: 0 };   // 向右 2m → yaw 0
view._onPointerMove({ clientX: 460, clientY: 300, pointerId: 2 });
const second = calls.pick[calls.pick.length - 1];
check("重新拖动可改朝向", Math.abs(second.yaw) < 0.01,
      `yaw=${(second.yaw*180/Math.PI).toFixed(0)}°`);
view._onPointerUp({ pointerId: 2 });

// 用户点「完成」后才退出选点
view.setPicking(false);
check("点完成后恢复视角", view.controls.enabled === true);

console.log(`\n通过 ${pass}/${pass+fail}`);
process.exit(fail ? 1 : 0);
