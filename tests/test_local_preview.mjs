import assert from 'node:assert/strict';
import { canShowScanGrid, scanGridPositions, trackingLookahead } from '../web/workbench-next/local-preview.js';
const session = { navigation: { controller_mode: 'unified_scan', process_running: true, run_id: 'a' } };
const state = { scene: 'nav', view: 'grid', prepared: true, localized: true, runtimeSession: session };
assert.equal(canShowScanGrid(state), true);
assert.equal(canShowScanGrid({...state, view: 'map'}), false);
assert.equal(canShowScanGrid({...state, scene: 'map'}), false);
assert.equal(canShowScanGrid({...state, shuttingDown: true}), false);
assert.equal(canShowScanGrid({...state, runtimeSession: { navigation: {...session.navigation, controller_mode: 'unified'} }}), false);
assert.deepEqual(Array.from(scanGridPositions({points: [[1, 0, 0]], pose: {x: 1, y: 2, z: 3, roll: 0, pitch: 0, yaw: Math.PI/2}})), [1, 3, 3]);
assert.deepEqual(Array.from(scanGridPositions({points: [[1, 2, 3]]})), [1, 2, 3]);
const live = { controller: { fresh: true, age: 0.1, mode: 'track',
  lookahead: { frame_id: 'map', traj_id: 12, x: 1, y: 1, z: 0.4 } },
  local_trajectory: { fresh: true, id: 12 } };
assert.deepEqual(trackingLookahead(live), live.controller.lookahead);
live.local_trajectory.id = 13;
assert.equal(trackingLookahead(live), null, '换段后不画旧蓝球');
live.local_trajectory.id = 12;
live.controller.mode = 'blocked';
assert.equal(trackingLookahead(live), null, '停车时藏起蓝球');
console.log('read-only SCAN grid overlay: passed');
