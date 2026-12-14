import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import { transformPoints } from '../web/workbench-next/geometry.js';

const source = fs.readFileSync(new URL('../web/workbench-next/app.js', import.meta.url), 'utf8');
const scan = source.slice(source.indexOf('  function renderScan('), source.indexOf('  /** 清空累积扫描'));
const localization = source.slice(source.indexOf('  function applyLiveLocalization('), source.indexOf('  // ── 启动方式'));
const state = { scene: 'nav', view: 'map', accumulatedScan: [new Float32Array([1, 0, 0])],
                lastScan: { positions: new Float32Array([1, 0, 0]) }, maxAccumulated: 100 };
let rendered;
const context = vm.createContext({
  state, transformPoints, Float32Array, Float64Array, inputChecked: () => true,
  locUI: { fitness: {}, rmse: {}, reason: {} },
  view3d: { setScanCloud: (parsed) => { rendered = parsed; }, setGroupVisible() {} },
});
vm.runInContext(scan + localization + '\nglobalThis.apply = applyLiveLocalization;', context);
const tilt = 13 * Math.PI / 180, c = Math.cos(tilt), s = Math.sin(tilt);
const transform = [[c, 0, s, 3], [0, 1, 0, 2], [-s, 0, c, .4], [0, 0, 0, 1]];
context.apply({ accepted: true, fitness: .9, transform });
assert.equal(rendered, undefined, '导航不把原始扫描画进普通点云视图');
assert.equal(state.mapToOdom[12], 3);
assert.equal(state.accumulatedScan.length, 1);
assert.equal(state.accumulatedScan[0][0], 1, '积累点必须保留原始坐标');
transform[0][3] = 5;
context.apply({ accepted: true, fitness: .9, transform });
assert.equal(state.mapToOdom[12], 5, '后端最新地图配准仍保留');
context.apply({ accepted: false });
assert.equal(state.mapToOdom, null);
assert.equal(rendered, null, '定位无效时不得将原始扫描当地图系叠加');
context.apply({ accepted: false, fitness: .99, preview_transform: transform,
                reason: '配准结果已过期', compute_ms: 4100 });
assert.equal(rendered, null, '未确认定位不显示导航点云');
assert.equal(state.scanTransformConfirmed, false);
assert.ok(!context.locUI.fitness.className.includes('good'), '99% 未通过时不能显示通过绿灯');
assert.match(context.locUI.reason.textContent, /配准结果已过期.*4100/);
state.scene = 'map';
state.view = 'live';
vm.runInContext('renderScan(false)', context);
assert.equal(rendered.positions[0], 1, '建图仍显示原始实时扫描');
const card = source.slice(source.indexOf('  function renderLocalizationCard('), source.indexOf('  /** 用后端返回的定位状态'));
const controls = { startBtn: {}, stopBtn: {}, gated: { setAttribute() {} }, poseAdd: {} };
let badge;
const cardContext = vm.createContext({ state: { localized: false, locStarted: true, busy: false },
  locUI: controls, setBadge: (text) => { badge = text; } });
vm.runInContext(card + '\nrenderLocalizationCard();', cardContext);
assert.equal(badge, '匹配中', '未通过不等于未启动');
assert.equal(controls.stopBtn.hidden, false, '未通过时也必须允许关闭定位');
assert.equal(controls.startBtn.hidden, true);
console.log('localization display transform: passed');
