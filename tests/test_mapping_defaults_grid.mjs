import assert from 'node:assert/strict';
import fs from 'node:fs';
import * as THREE from '../web/workbench-next/vendor/three.module.js';

const apiSource = fs.readFileSync(new URL('../web/workbench-next/api.js', import.meta.url), 'utf8');
const { default: api } = await import('data:text/javascript;base64,' + Buffer.from(apiSource).toString('base64'));
let body;
globalThis.fetch = async (url, options) => {
  body = JSON.parse(options.body);
  return { ok: true, text: async () => '{"ok":true}' };
};
await api.process('selected-map');
assert.equal(body.voxel, 0.05);
assert.equal(body.project, 'selected-map');
await api.package('selected-map');
assert.equal(body.resolution, 0.3);
assert.equal(body.robot_radius, 0.25);
assert.equal(body.project, 'selected-map');

const source = fs.readFileSync(new URL('../web/workbench-next/map3d.js', import.meta.url), 'utf8');
const method = source.slice(source.indexOf('  _buildGrid() {'), source.indexOf('  _buildGrid() {') + source.slice(source.indexOf('  _buildGrid() {')).indexOf('\n  }') + 4);
const builder = new Function('THREE', `return ({${method}});`)(THREE);
builder.groups = { reference: new THREE.Group(), grid: new THREE.Group() };
builder._buildGrid();
assert.equal(builder.groups.reference.children.length, 1);
assert.equal(builder.groups.grid.children.length, 0);
builder.groups.grid.visible = false;
assert.equal(builder.groups.reference.visible, true, '隐藏规划栅格不能隐藏水平参考网格');
const grid = builder.groups.reference.children[0];
grid.updateMatrixWorld(true);
const normal = new THREE.Vector3(0, 1, 0).transformDirection(grid.matrixWorld);
assert.ok(Math.abs(normal.z) > 0.999, '参考平面应平行 ROS XY 地面');
assert.ok(Math.abs(grid.position.z) < 0.02);
console.log('mapping default voxel and horizontal grid: passed');
