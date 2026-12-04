import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';

const source = fs.readFileSync(new URL('../web/workbench-next/app.js', import.meta.url), 'utf8');
const block = source.slice(source.indexOf('  let mappingMode = "new";'), source.indexOf('  // ── 地面候选高亮'));
const elements = new Map();
const $ = (id) => {
  if (!elements.has(id)) elements.set(id, {
    value: '', textContent: '', checked: false, classList: { toggle() {} },
    append(option) { if (!this.value) this.value = option.value; },
  });
  return elements.get(id);
};
const state = { stage: 0, projectName: 'previous-navigation-map', busy: false };
const previews = [];
let clears = 0;
const context = vm.createContext({
  state, $, $$: () => [], groundCandidates: [], abortingMapping: false, mappingGeneration: 0,
  projectCache: [{ name: '大厅', folder: 'hall', stage: 'raw' }, { name: '走廊', folder: 'corridor', stage: 'raw' }],
  clearMappingTraces: () => clears++, updateMapping() {}, toast: (message) => { throw new Error(message); },
  loadPreview: async (stage) => previews.push([state.projectName, stage]),
  Option: function(text, value) { this.value = value; },
});
vm.runInContext(block + `
  refreshProjects = async () => { projectCache[1].stage = 'leveled'; };
  globalThis.enter = () => setMappingMode('continue');
`, context);
context.enter();
assert.equal(state.projectName, '');
assert.equal(previews.length, 0, '进入处理已有不应自动渲染首个项目');
$('#mapping-project').value = 'corridor';
$('#mapping-project').onchange();
assert.equal(state.projectName, '');
assert.equal(previews.length, 0, '选择项目只准备加载，不应自动渲染');
await $('#mapping-project-load').onclick();
assert.equal(state.projectName, 'corridor');
assert.equal(state.stage, 6);
assert.deepEqual(previews, [['corridor', 'leveled']], '显式加载应使用最新阶段，而不是旧列表中的 raw');
$('#mapping-project').value = 'hall';
$('#mapping-project').onchange();
assert.equal(state.projectName, '');
assert.equal(state.stage, 0);
assert.equal(previews.length, 1);
assert.ok(clears >= 3, '切换选择必须清理旧画面');
console.log('explicit mapping project load: passed');
