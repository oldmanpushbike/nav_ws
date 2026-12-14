import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';

const source = fs.readFileSync(new URL('../web/workbench-next/app.js', import.meta.url), 'utf8');
const slice = (a, b) => source.slice(source.indexOf(a), source.indexOf(b));
const elements = new Map();
const $ = (id) => {
  if (!elements.has(id)) elements.set(id, { value: '', textContent: '', checked: false });
  return elements.get(id);
};
const state = { scene: 'map', projectName: '', stage: 0 };
const previews = [];
const context = vm.createContext({
  $, $$: () => [], state, groundCandidates: [], abortingMapping: false,
  renderProjectList() {}, clearMappingTraces() {}, updateMapping() {}, clearPreparation() {},
  renderGoalList() {}, renderNav() {}, setStatus() {}, poseCache: [], loadStaticMap() {}, loadPoses() {},
  loadPreview: (stage) => previews.push([state.projectName, stage]),
});
vm.runInContext(slice('  let projectCache = [];', '  async function refreshProjects()') +
  slice('  let mappingMode = "new";', '  // ── 地面候选高亮') + `
  mappingMode = 'continue';
  globalThis.poll = syncDiskProjects;
  globalThis.select = adoptProjectStage;
`, context);

const prepared = { directory_id: '1:84', folder: 'hall', name: '大厅', stage: 'prepared', preview_files: {
  raw: { file: '01_raw/scans.pcd', revision: '1' },
  prepared: { file: '02_prepared/prepared.pcd', revision: '2' },
} };
context.poll([prepared]);
await context.select('hall');
state.stage = 5;
state.candidateReady = true;
context.poll([prepared]);
assert.equal(state.stage, 5, 'unchanged files must not reset ground selection');
const renamed = { ...prepared, folder: 'new-hall', name: '新大厅' };
context.poll([renamed]);
assert.equal(state.projectName, 'new-hall');
assert.equal($('#mapping-name').textContent, '新大厅');
state.busy = true;
const raw = { ...renamed, stage: 'raw', preview_files: { raw: renamed.preview_files.raw } };
context.poll([raw]);
assert.equal(state.stage, 4, 'do not change the current step while a job is running');
state.busy = false;
context.poll([raw]);
assert.equal(state.stage, 3);
const updated = { ...raw, preview_files: { raw: { ...raw.preview_files.raw, revision: '3' } } };
context.poll([updated]);
assert.deepEqual(previews, [['hall', 'prepared'], ['new-hall', 'prepared'], ['new-hall', 'raw'], ['new-hall', 'raw']]);
context.poll([{ ...updated, directory_id: '1:200' }]);
assert.equal(state.projectName, '', 'a replacement directory must not be selected automatically');
assert.equal(state.stage, 0);

state.scene = 'nav';
state.sessionLocksProject = true;
state.projectName = 'live-map';
context.poll([]);
assert.equal(state.projectName, 'live-map', 'disk sync must not switch an active navigation session');
state.sessionLocksProject = false;
context.poll([]);
assert.equal(state.projectName, '');
console.log('disk map rename, rollback, replacement, and session lock: passed');
