import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import { reconcileSession } from '../web/workbench-next/session.js';
const source = fs.readFileSync(new URL('../web/workbench-next/app.js', import.meta.url), 'utf8');
const adapter = source.slice(source.indexOf('  let sessionMemo = {};'), source.indexOf('  let pollTimer = null;'));
const elements = new Map();
const $ = (id) => { if (!elements.has(id)) elements.set(id, {}); return elements.get(id); };
const state = { scene: 'nav', epoch: 0, goalDraft: false, projectName: 'wrong-old-map', busy: false };
const reads = [], displayedPaths = [];
const context = vm.createContext({ state, $, reconcileSession, navigationProjectName: '', goals: {}, poseCache: [],
  clearMappingTraces() {}, resetScanAccumulation() {}, renderNav() {}, renderGoalList() {}, toast() {},
  refreshProjects: async () => reads.push('GET projects'),
  loadStaticMap: async () => reads.push('GET pcd'), loadPoses: async () => reads.push('GET poses'),
  routeLength: (points) => points.length > 1 ? 5 : 0,
  view3d: { setPath: (path) => displayedPaths.push(path), clearRobotPose() {} },
});
const route = source.slice(source.indexOf('  function plannedRoute('), source.indexOf('  async function planGoal('));
const mode = source.slice(source.indexOf('  function isScanPreview('), source.indexOf('  const scanLayers ='));
vm.runInContext(route + mode + adapter + '\nglobalThis.apply = applyRuntimeSnapshot;', context);
const snapshot = {
  localization: { accepted: true }, path: { fresh: true, frame_id: 'map', points: [[0, 0, 0], [3, 4, 0]] },
  session: { schema_version: 1, server_id: 'server', snapshot_sequence: 1,
    project: { folder: 'correct-project', name: '正确地图' },
    localization: { started: true, process_running: true, state: 'ready' },
    navigation: { started: true, process_running: true, state: 'idle', execution_state: 'idle',
      run_id: 'nav1', goal_revision: 1, goal: { x: 3, y: 4, z: .4, yaw: .2 }, readiness: { ready: true },
      plan: { state: 'ready', preview: true } },
    resources_remaining: ['nav', 'localization'], shutdown: { state: 'idle' } },
};
assert.equal(context.apply(snapshot), true);
await new Promise(setImmediate);
assert.equal(state.projectName, 'correct-project');
assert.equal(state.prepared, true);
assert.equal(state.localized, true);
assert.equal(state.pathReady, true);
assert.equal(state.goalPoint.x, 3);
assert.equal(state.goalPoint.yaw, .2, '刷新后恢复目标朝向');
assert.equal(state.distance, 5);
assert.deepEqual(reads, ['GET projects', 'GET pcd', 'GET poses'], '恢复只读取显示数据，不启动或执行');
snapshot.session.snapshot_sequence++;
snapshot.session.navigation.controller_mode = 'unified_scan';
context.apply(snapshot);
assert.equal(state.route.length, 2, 'SCAN 仍可预览全局路径');
assert.equal(state.pathReady, false, '预览模式不得进入执行确认');
snapshot.session.snapshot_sequence++;
snapshot.session.navigation.controller_mode = 'unified';
snapshot.path.fresh = false;
snapshot.session.navigation.plan.state = 'expired';
snapshot.session.navigation.readiness.ready = false;
context.apply(snapshot);
assert.equal(state.route.length, 2, '已过期的路线仍可预览');
assert.equal(state.pathReady, false, '已过期的路线不能执行');
snapshot.session.snapshot_sequence++;
snapshot.path.points = [[0, 0, 0], [9, 9, 0]];
context.apply(snapshot);
assert.equal(state.route.length, 0, '预览不得显示不匹配当前目标的路线');
state.goalDraft = true;
state.goalPoint = { x: 10, y: 20, z: 0 };
snapshot.session.snapshot_sequence++;
context.apply(snapshot);
assert.equal(state.goalPoint.x, 10, '轮询不应覆盖用户尚未提交的新目标');
assert.equal(state.pathReady, false, '草稿目标不得借用旧路径执行许可');
assert.equal(context.apply(snapshot), false, '重复快照必须被丢弃');
snapshot.session.snapshot_sequence++;
snapshot.session.shutdown = { state: 'stopping', operation_id: 'op', step: '关闭 nav' };
context.apply(snapshot);
assert.equal(state.shuttingDown, true);
assert.equal(state.pathReady, false);
snapshot.session.snapshot_sequence++;
snapshot.session.shutdown.state = 'completed';
snapshot.session.navigation = { started: false, process_running: false, execution_state: 'stopped' };
snapshot.session.localization = { started: false, process_running: false, state: 'stopped' };
snapshot.session.project = null;
snapshot.session.resources_remaining = [];
snapshot.path = null;
context.apply(snapshot);
assert.equal(state.prepared, false);
assert.equal(state.locStarted, false);
assert.equal(state.running, false);
assert.equal(state.goal, '');
assert.equal(state.epoch, 1, '关停完成应取消仍在等待的旧异步操作');
assert.equal(state.sessionHasServices, false);
console.log('frontend session adapter and shutdown completion: passed');
