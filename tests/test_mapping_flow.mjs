// 离线验证真实前端函数：不连接 ROS、不启动机器人。
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';

const source = fs.readFileSync(new URL('../web/workbench-next/app.js', import.meta.url), 'utf8');
const preview = source.slice(source.indexOf('  let previewGeneration = 0;'), source.indexOf('  // ── 建图入口'));
const result = source.slice(source.indexOf('  function applyMappingResult('), source.indexOf('  /** 用后端返回的候选'));
const staticMap = source.slice(source.indexOf('  async function loadStaticMap()'), source.indexOf('  function updateRobotDisplay'));
const elements = new Map();
const element = (id) => {
  if (!elements.has(id)) elements.set(id, { textContent: '', hidden: false, checked: true });
  return elements.get(id);
};
const state = { stage: 1, projectName: 'test', scene: 'map' };
const calls = [];
let resolveCloud;
const context = vm.createContext({
  state, api: { request: () => new Promise((resolve) => {
    resolveCloud = (data) => resolve({ ...data, points: [[0, 0, 0]] });
  }) }, $: element, groundCandidates: [],
  projectCache: [], findProject: () => undefined,
  AbortController, setTimeout, clearTimeout,
  view3d: {
    setStaticCloud: (cloud) => calls.push(['cloud', cloud]),
    clearCompareCloud() {}, resetView() {},
    setGroundCandidate: (value) => calls.push(['ground', value]),
  },
  RosBridge: { fetchPcd: () => new Promise((resolve) => { resolveCloud = resolve; }) },
  setView: (value) => calls.push(['view', value]), setMapEmpty() {}, updateView() {},
  loadLayers: async () => calls.push(['layers']),
  clearMappingTraces: () => calls.push(['clear']), resetScanAccumulation() {},
  setStatus() {}, fillGroundCandidates() {}, showGroundCandidate() {},
  currentProject: async () => state.projectName, toast() {},
});
vm.runInContext(preview + result + staticMap + '\n globalThis.flow = { loadPreview, loadStaticMap, applyMappingResult, invalidate: () => ++previewGeneration };', context);
const flow = context.flow;
flow.applyMappingResult('finish', { project: 'test', file: 'raw.pcd' });
assert.equal(state.stage, 2);
assert.equal(calls[0][0], 'clear');
let pending = flow.loadPreview('raw');
resolveCloud({ count: 123 });
await pending;
assert.equal(calls.find((item) => item[0] === 'view')[1], 'map');
assert.match(element('#preview-info').textContent, /raw.*123/);
flow.applyMappingResult('process', { file: 'prepared.pcd' });
assert.equal(state.stage, 4);
flow.applyMappingResult('ground_propose', { candidates: [{ index: 0 }] });
assert.equal(state.stage, 5);
assert.equal(element('#ground-confirm').checked, false);
flow.applyMappingResult('level', { file: 'leveled.pcd' });
assert.equal(state.stage, 6);
assert.ok(calls.some((item) => item[0] === 'ground' && item[1] === null));
flow.applyMappingResult('package', {});
assert.equal(state.stage, 7);
pending = flow.loadPreview('bundle');
resolveCloud({ count: 456 });
await pending;
assert.ok(calls.some((item) => item[0] === 'layers'));
const cloudCount = calls.filter((item) => item[0] === 'cloud').length;
pending = flow.loadPreview('raw');
flow.invalidate();
resolveCloud({ count: 999 });
await pending;
assert.equal(calls.filter((item) => item[0] === 'cloud').length, cloudCount, '旧预览不得覆盖中止后的画面');
// 导航页的旧请求即使最后才返回，也不能覆盖建图页。
state.scene = 'nav';
state.projectName = 'old-navigation-map';
pending = flow.loadStaticMap();
await new Promise(setImmediate);
flow.invalidate();
state.scene = 'map';
state.projectName = 'new-mapping-project';
resolveCloud({ count: 888 });
await pending;
assert.equal(calls.filter((item) => item[0] === 'cloud').length, cloudCount);
assert.ok(source.includes('/api/preview?file='), '手机建图预览必须走抽稀接口');
assert.ok(!source.includes('if (action === "finish") await loadPreview'), '预览不得锁住结束后的保存操作');
assert.ok(!source.includes('#preview-stage'));
assert.ok(!source.includes('#preview-compare'));
console.log('mapping flow: passed');
