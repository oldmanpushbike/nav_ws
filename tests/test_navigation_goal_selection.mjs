import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
const source = fs.readFileSync(new URL('../web/workbench-next/app.js', import.meta.url), 'utf8');
const code = source.slice(source.indexOf('  function selectedGoalPayload('), source.indexOf('  async function startNavigation()'));
const state = { goal: '', prepared: true, stopped: false, busy: false };
const calls = [], messages = [];
const context = vm.createContext({
  state, poseCache: [{ id: 'current-map-pose' }],
  mapPose: (point) => ({ x: point.x, y: point.y, z: point.z || 0, yaw: .2 }),
  renderNav() {}, setStatus: (message) => messages.push(message), toast: (message) => messages.push(message),
  call: async (action, payload) => calls.push({ action, payload }),
  waitFor: async () => ({}),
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
state.goalPoint = { x: 0, y: 1, z: .4 };
await context.plan();
assert.equal(calls[1].payload.x, 0);
assert.equal(calls[1].payload.y, 1);
assert.equal(calls[1].payload.z, .4);
assert.equal(calls[1].payload.yaw, .2);
state.goalPoint.x = NaN;
await context.plan();
assert.equal(calls.length, 2, '非有限坐标不得发送');
assert.ok(source.includes('if (state.prepared && hasSelectedGoal()) await planGoal()'));
console.log('navigation goal selection: passed');
