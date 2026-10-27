import fs from 'node:fs';
import assert from 'node:assert/strict';
const root=new URL('../src/jie_3d_nav/jie_octomap/web/',import.meta.url);
const THREE=await import('data:text/javascript;base64,'+Buffer.from(fs.readFileSync(new URL('vendor/three.module.js',root))).toString('base64'));
const source=fs.readFileSync(new URL('main.js',root),'utf8');
const body=source.slice(source.indexOf('function resolveRobotPose() {'),source.indexOf('\nfunction updateRobotVisual()'));
const transforms={
 'map/camera_init':{translation:{x:10,y:20,z:1},rotation:{x:0,y:0,z:Math.SQRT1_2,w:Math.SQRT1_2}},
 'camera_init/body':{translation:{x:2,y:0,z:0.5},rotation:{x:0,y:0,z:0,w:1}}
};
const resolve=new Function('THREE','getTfTransform','getTfTransformAnyMatch','findTransformByChildPrefixMatch','setRobotTfStatus','applyRobotCenterOffset','yawFromQuaternion',body+';return resolveRobotPose;')(THREE,(a,b)=>transforms[a+'/'+b],()=>null,()=>null,()=>{},p=>p,(x,y,z,w)=>Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)));
let p=resolve();assert(Math.abs(p.x-10)<1e-9);assert(Math.abs(p.y-22)<1e-9);assert.equal(p.z,1.5);assert(Math.abs(p.yaw-Math.PI/2)<1e-9);
transforms['camera_init/body'].translation.x=3;p=resolve();assert(Math.abs(p.y-23)<1e-9);
console.log('PASS: FAST-LIO TF composition, heading and live translation update');
