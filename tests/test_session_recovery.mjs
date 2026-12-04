import assert from 'node:assert/strict';
import { reconcileSession } from '../web/workbench-next/session.js';

const snapshot = {
  localization: { accepted: true },
  session: {
    schema_version: 1, server_id: 'backend-a', snapshot_sequence: 1, revision: 4,
    project: { folder: 'selected-map', name: '大厅' },
    localization: { started: true, process_running: true, state: 'ready' },
    navigation: { started: true, process_running: true, run_id: 'nav-1',
      execution_state: 'moving', goal_revision: 2, goal: { x: 3, y: 4, z: .4, yaw: .2 },
      readiness: { ready: true } },
    resources_remaining: ['nav', 'localization', 'fastlio'],
    shutdown: { state: 'idle' },
  },
};
const recovered = reconcileSession({}, snapshot);
assert.equal(recovered.project.folder, 'selected-map');
assert.equal(recovered.localized, true);
assert.equal(recovered.prepared, true);
assert.equal(recovered.running, true);
assert.equal(recovered.goal.x, 3);
assert.equal(recovered.restoreGoal, true);
const memo = { serverId: recovered.serverId, sequence: recovered.sequence, goalKey: recovered.goalKey };
assert.equal(reconcileSession(memo, snapshot), null, '过时/重复快照不能覆盖状态');
snapshot.session.snapshot_sequence++;
assert.equal(reconcileSession(memo, snapshot).restoreGoal, false, '普通轮询不应覆盖尚未提交的目标草稿');
snapshot.session.navigation.goal_revision++;
assert.equal(reconcileSession(memo, snapshot).restoreGoal, true);
snapshot.session.shutdown = { state: 'stopping', operation_id: 'op1', step: '关闭 nav' };
let next = reconcileSession(memo, snapshot);
assert.equal(next.ending, true);
assert.equal(next.pathReady, false);
snapshot.session.shutdown.state = 'failed';
next = reconcileSession(memo, snapshot);
assert.equal(next.failed, true);
assert.equal(next.pathReady, false);
snapshot.session.server_id = 'backend-b';
snapshot.session.snapshot_sequence = 1;
snapshot.session.navigation = { started: false, process_running: false, execution_state: 'stopped' };
snapshot.session.localization = { started: false, process_running: false, state: 'stopped' };
snapshot.session.shutdown = { state: 'completed' };
snapshot.session.resources_remaining = [];
next = reconcileSession(memo, snapshot);
assert.equal(next.running, false);
assert.equal(next.localized, false, '后台重启不能继承旧 accepted');
assert.equal(next.prepared, false);
assert.equal(next.restoreGoal, true);
assert.equal(reconcileSession({}, {}).supported, false, '旧后台不能假装已完成同步');
console.log('read-only runtime session recovery: passed');
