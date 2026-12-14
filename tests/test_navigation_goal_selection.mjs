import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
const source = fs.readFileSync(new URL('../web/workbench-next/app.js', import.meta.url), 'utf8');
const code = source.slice(source.indexOf('  function mapPose('), source.indexOf('  function length(')) +
  source.slice(source.indexOf('  function selectedGoalPayload('), source.indexOf('  async function startNavigation()'));
const state = { goal: '', prepared: true, stopped: false, busy: false };
const calls = [], messages = [], previews = [];
const context = vm.createContext({
  state, poseCache: [{ id: 'current-map-pose' }],
  renderNav() {}, setStatus: (message) => messages.push(message), toast: (message) => messages.push(message),
  call: async (action, payload) => {
    calls.push({ action, payload });
    return { run_id: 'run', goal_revision: calls.length };
  },
  waitFor: async (predicate) => {
    const navigation = { run_id: 'run', goal_revision: calls.length - 1,
      goal: { x: 0, y: 1 }, readiness: { ready: true }, plan: { state: 'ready', preview: true } };
    const snapshot = { session: { navigation }, path: { frame_id: 'map', points: [[0, 0, 0], [0, 1, 0]] } };
    assert.equal(predicate(snapshot), false, '不得接收上一目标的路径');
    navigation.goal_revision++;
    assert.equal(predicate(snapshot), true, '当前目标规划完成后可显示');
    return snapshot;
  },
  applyRuntimeSnapshot: (snapshot) => { previews.push(snapshot.path.points); state.pathReady = true; },
});
vm.runInContext(code + '\nglobalThis.plan = planGoal; globalThis.hasGoal = hasSelectedGoal;', context);
await context.plan();
assert.equal(calls.length, 0, '没有目标不得发送空 pose_id');
assert.ok(messages.some((message) => message.includes('选择目的地')));
assert.equal(context.hasGoal(), false);
state.goal = 'old-map-pose';
await context.plan();
assert.equal(calls.length, 0, '旧项目点位不得沿用');
state.goal = 'current-map-pose';
await context.plan();
assert.equal(calls[0].action, 'nav_goal');
assert.equal(calls[0].payload.pose_id, 'current-map-pose');
state.goal = 'picked';
state.goalPoint = null;
await context.plan();
assert.equal(calls.length, 1, '未真正选取地图点不得规划');
state.goalPoint = { x: 0, y: 1, z: .4, yaw: .2 };
await context.plan();
assert.equal(calls[1].payload.x, 0);
assert.equal(calls[1].payload.y, 1);
assert.equal(calls[1].payload.z, .4);
assert.equal(calls[1].payload.yaw, .2);
assert.equal(previews.length, 2);
assert.deepEqual(previews[1], [[0, 0, 0], [0, 1, 0]]);
assert.ok(messages.some((message) => message.includes('路径已显示在预览中')));
state.goalPoint.x = NaN;
await context.plan();
assert.equal(calls.length, 2, '非有限坐标不得发送');
assert.ok(source.includes('if (state.prepared && hasSelectedGoal()) await planGoal()'));
console.log('navigation goal selection: passed');
