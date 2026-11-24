import * as THREE from '/vendor/three.module.js';
import {OrbitControls} from '/vendor/jsm/controls/OrbitControls.js';
const $=id=>document.getElementById(id), scene=new THREE.Scene(), camera=new THREE.PerspectiveCamera(55,1,.01,2000), renderer=new THREE.WebGLRenderer({antialias:true});
const box=$('viewport');renderer.setPixelRatio(Math.min(devicePixelRatio,2));box.appendChild(renderer.domElement);camera.up.set(0,0,1);camera.position.set(6,-6,5);
const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;
const grid=new THREE.GridHelper(100,100,0x526079,0x26344a);grid.rotation.x=Math.PI/2;scene.add(grid);const body=new THREE.AxesHelper(.8);scene.add(body);body.visible=false;
let activeMap='';let navLine=null, navStamp=0;let cloud=null, trajectory=null, accumulated=[], lastStamp=0, staticMode=false, previewFile='', latestTelemetry={}, center=new THREE.Vector3(), radius=8;
function resize(){renderer.setSize(box.clientWidth,box.clientHeight);camera.aspect=box.clientWidth/box.clientHeight;camera.updateProjectionMatrix()}addEventListener('resize',resize);new ResizeObserver(resize).observe(box);resize();
let groundObject=null, groundFile='';function showGround(){dispose(groundObject);groundObject=null;const g=groundCandidates[+$('ground-candidate').value];if(!g||!staticMode||groundFile!==previewFile)return;groundObject=new THREE.Points(new THREE.BufferGeometry().setAttribute('position',new THREE.Float32BufferAttribute(g.points.flat(),3)),new THREE.PointsMaterial({color:0x22ff66,size:.10}));scene.add(groundObject)}
$('ground-candidate').onchange=showGround;
let layerData=null,layerObject=null,layerFile='';function showLayer(){dispose(layerObject);layerObject=null;if(!layerData||layerFile!==$('file').value){$('layer-info').textContent='请预览当前文件的配套规划层';return}const name=$('layer').value,l=layerData[name];dispose(groundObject);groundObject=null;layerObject=new THREE.Points(new THREE.BufferGeometry().setAttribute('position',new THREE.Float32BufferAttribute(l.points.flat(),3)),new THREE.PointsMaterial({color:{occupied:0xff8800,traversable:0x22ff66,preblocked:0xff2222,risk:0xffff00}[name],size:.12}));scene.add(layerObject);$('layer-info').textContent=`${name}：${l.count} 体素（最多采样显示 5 万）；这是规划候选，非安全验证。`}
$('layer').onchange=showLayer;
$('layers').onclick=async()=>{try{const c=await api('/api/layers?file='+encodeURIComponent($('file').value));layerData=c.layers;layerFile=$('file').value;showLayer()}catch(e){showError(e)}};
$('package').onclick=()=>{if(!confirm('确认地图地面与坐标正确？将另存配套地图包；处理可能耗时数分钟，不启动机器人。'))return;action('package',{file:$('file').value,resolution:+$('map-resolution').value,radius:+$('robot-radius').value})};
let alignment=null, correction=null;function overlay(points){dispose(alignment);alignment=null;if(!correction||!staticMode||!points.length)return;const m=correction, transformed=points.slice(-6000).map(p=>[m[0][0]*p[0]+m[0][1]*p[1]+m[0][2]*p[2]+m[0][3],m[1][0]*p[0]+m[1][1]*p[1]+m[1][2]*p[2]+m[1][3],m[2][0]*p[0]+m[2][1]*p[1]+m[2][2]*p[2]+m[2][3]]);alignment=new THREE.Points(new THREE.BufferGeometry().setAttribute('position',new THREE.Float32BufferAttribute(transformed.flat(),3)),new THREE.PointsMaterial({color:0xff3399,size:.065}));scene.add(alignment)}
function dispose(obj){if(obj){scene.remove(obj);obj.geometry.dispose();obj.material.dispose()}}
function draw(points){dispose(cloud);if(!points.length){cloud=null;return}const geo=new THREE.BufferGeometry();geo.setAttribute('position',new THREE.Float32BufferAttribute(points.flat(),3));geo.computeBoundingBox();const lo=geo.boundingBox.min.z, range=Math.max(.01,geo.boundingBox.max.z-lo), colors=[], color=new THREE.Color();for(const p of points){color.setHSL(.66*(1-(p[2]-lo)/range),.85,.6);colors.push(color.r,color.g,color.b)}geo.setAttribute('color',new THREE.Float32BufferAttribute(colors,3));cloud=new THREE.Points(geo,new THREE.PointsMaterial({vertexColors:true,size:.04}));scene.add(cloud)}
function frame(points){if(!points.length)return;const bounds=new THREE.Box3().setFromObject(cloud);bounds.getCenter(center);radius=Math.max(3,bounds.getSize(new THREE.Vector3()).length()*.65);reset()}
function reset(){controls.target.copy(center);camera.position.copy(center).add(new THREE.Vector3(radius,-radius,radius*.7));controls.update()}
$('reset').onclick=reset;$('top').onclick=()=>{controls.target.copy(center);camera.position.copy(center).add(new THREE.Vector3(0,-.001,radius*1.5));controls.update()};
function updateTelemetry(t){latestTelemetry=t;dispose(trajectory);trajectory=null;if(t.trajectory?.length){trajectory=new THREE.Line(new THREE.BufferGeometry().setFromPoints(t.trajectory.map(p=>new THREE.Vector3(...p))),new THREE.LineBasicMaterial({color:0xffd85c}));scene.add(trajectory)}const pose=t.pose;if(pose){body.position.fromArray(pose.position);body.quaternion.fromArray(pose.quaternion)}body.visible=!!pose&&!staticMode&&$('show-pose').checked;if(trajectory)trajectory.visible=!staticMode&&$('show-path').checked;
const age=t.odom_stamp?(Date.now()/1000-t.odom_stamp):Infinity;$('telemetry').textContent=pose?`里程计 ${age<2?'更新正常':'已中断'} | frame=${pose.frame}\n位置 x/y/z：${pose.position.map(n=>n.toFixed(2)).join(' / ')} m\n线速度模长：${pose.speed.toFixed(2)} m/s | 预览更新率：${t.cloud_hz||0} Hz（经过限频，非雷达原始频率）`:'等待 /Odometry';}
for(const id of ['show-path','show-pose'])$(id).onchange=()=>updateTelemetry(latestTelemetry);$('show-grid').onchange=()=>grid.visible=$('show-grid').checked;
function loop(){requestAnimationFrame(loop);controls.update();renderer.render(scene,camera)}loop();
async function api(path,options){const r=await fetch(path,options);const j=await r.json();if(!r.ok)throw Error(j.error||'请求失败');return j}
function updateServices(s){const el=$('services');if(!el)return;const procs=Object.entries(s.processes||{});const svc=s.services||{};const loc=s.localization||{},fresh=loc.stamp&&Date.now()/1000-loc.stamp<5,items=procs.map(([n,st])=>st.returncode==null?`<div class="svc up">运行中 ${n}（pid ${st.pid}）</div>`:`<div class="svc down">已退出 ${n}（rc=${st.returncode}）</div>`);items.push('<div class="svc">端口：'+(Object.entries(svc).map(([k,v])=>`${k} ${String(v).startsWith('listening')?('监听'+String(v).replace('listening','')):'未监听'}`).join('，')||'无')+'</div>');items.push(`<div class="svc">定位：${s.mode==='localizing'?(fresh?(loc.accepted?'已接受 fitness '+Number(loc.fitness||0).toFixed(2)+' RMSE '+(loc.rmse==null?'-':Number(loc.rmse).toFixed(3)):'未通过匹配'):'状态过期/等待'):'未启动'}</div>`);const orphans=s.orphans||[];if(orphans.length){items.push('<div class="svc down">⚠ 残留进程：'+orphans.join('，')+'（可「停止所有服务」清理）</div>')}
el.innerHTML=items.join('')}
async function refresh(){const s=await api('/api/status');activeMap=s.selected_map;const nav=s.navigation||{};$('start-nav').disabled=s.mode!=='localizing'||nav.started;$('plan-goal').disabled=!nav.started;$('execute-nav').disabled=!nav.started||!nav.path?.length;$('manual-enable').disabled=!nav.started;const ctl=s.controller||{};const ctlText=ctl.mode?` | 控制器 ${ctl.mode}${ctl.reason?'（'+ctl.reason+'）':''}`:'';
  $('nav-status').textContent=nav.manual?'手动授权有效：桥已请求使能，注意实际机器人状态':nav.started?`导航软件已启动 | 路径 ${nav.path?.length||0} 点 | 执行需单独确认`:'导航软件未启动';if(nav.stamp!==navStamp){navStamp=nav.stamp;dispose(navLine);navLine=null;if(nav.path?.length){navLine=new THREE.Line(new THREE.BufferGeometry().setFromPoints(nav.path.map(p=>new THREE.Vector3(...p))),new THREE.LineBasicMaterial({color:0x00ffff}));scene.add(navLine)}}if(navLine)navLine.visible=staticMode;$('result').textContent=s.result?`最近结果：${s.result}`:'';$('mode').textContent=s.mode;$('error').textContent=s.error||'';$('pending').hidden=s.mode!=='pending';$('start').disabled=s.mode!=='idle';$('finish').disabled=s.mode!=='mapping';$('process').disabled=s.mode!=='idle';const select=$('file'), old=select.value;select.replaceChildren();s.files.forEach(f=>{const o=document.createElement('option');o.value=f;o.textContent=f;select.append(o)});if([...select.options].some(o=>o.value===old))select.value=old;$('logs').textContent=Object.entries(s.logs||{}).map(([k,v])=>`--- ${k} ---\n${v}`).join('\n');updateServices(s);updateTelemetry(s.telemetry||{});const loc=s.localization||{};const fresh=loc.stamp&&Date.now()/1000-loc.stamp<5;const provisional=loc.provisional&&fresh;correction=(loc.accepted||provisional)&&fresh?loc.transform:null;if(!correction){dispose(alignment);alignment=null;}
updateBodyMarker();$('localization-status').textContent=s.mode==='localizing'?`地图：${s.selected_map} | ${fresh?(loc.accepted?'ICP 已接受（仍需人工检查）':'ICP 未通过'):'等待匹配或状态过期'} | fitness=${Number(loc.fitness||0).toFixed(3)} | RMSE=${loc.rmse==null?'-':Number(loc.rmse).toFixed(3)} | ${loc.reason||''}`:'未启动定位';$('localize').disabled=s.mode!=='idle';$('ground').disabled=s.mode!=='idle';$('package').disabled=s.mode!=='idle';$('level').disabled=s.mode!=='idle'||!groundCandidates.length;$('send-pose').disabled=s.mode!=='localizing';$('stop-localization').disabled=s.mode!=='localizing';if(!staticMode){const c=s.cloud||{}, age=c.stamp?(Date.now()/1000-c.stamp):Infinity;$('cloud-info').textContent=`实时 ${c.count||0} 点 | ${c.frame||'-'} | ${age<2?'更新正常':'等待或数据中断'}`}}
async function action(action,extra={}){try{await api('/api/action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action,...extra})});await refresh()}catch(e){$('error').textContent=e.message}}
$('ground').onclick=async()=>{try{const c=await api('/api/ground?file='+encodeURIComponent($('file').value));groundCandidates=c.candidates;groundFile=$('file').value;const s=$('ground-candidate');s.replaceChildren();groundCandidates.forEach((g,i)=>{const o=document.createElement('option');o.value=i;o.textContent=`候选 ${i+1}: 高度 ${g.height.toFixed(2)}m / 倾角 ${g.tilt.toFixed(1)}° / ${g.count}点`;s.append(o)});showGround();$('ground-info').textContent=groundCandidates.length?'请在静态预览中观察候选对应的平面，然后确认。':'未找到候选';}catch(e){showError(e)}};
$('level').onclick=()=>{if(groundFile!==$('file').value||!staticMode||previewFile!==groundFile){showError(Error('请先预览当前文件并重新识别候选'));return}if(!confirm('确认绿色平面是地面？整张地图将旋转并将此平面设为 Z=0，结果另存。'))return;action('level',{file:groundFile,candidate:+$('ground-candidate').value})};
$('localize').onclick=()=>{if(!staticMode||previewFile!==$('file').value){showError(Error('请先预览准备使用的定位 PCD'));return}action('localize',{file:$('file').value,localization_backend:$('loc-backend').value})};$('stop-localization').onclick=()=>action('stop_localization');$('send-pose').onclick=()=>action('initialpose',{x:+$('pose-x').value,y:+$('pose-y').value,z:+$('pose-z').value,yaw:+$('pose-yaw').value});
$('manual-enable').onclick=async()=>{if(!confirm('机器人可能运动！确认急停有效、现场无人、网卡正确。开启后使用8081摇杆；此授权不验证全局定位。'))return;$('manual-hold').checked=true;await action('manual_enable')};
$('manual-hold').onchange=()=>{if(!$('manual-hold').checked)action('nav_stop')};
setInterval(()=>{if($('manual-hold').checked)api('/api/action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:'manual_keepalive'})}).catch(e=>{$('manual-hold').checked=false;showError(e)})},800);
$('start-nav').onclick=()=>action('start_nav',{controller_mode:$('controller-mode').value});$('plan-goal').onclick=()=>{if(!staticMode||previewFile!==activeMap){showError(Error('请预览当前定位使用的地图再设置目标'));return}action('nav_goal',{x:+$('goal-x').value,y:+$('goal-y').value,z:+$('goal-z').value,yaw:+$('goal-yaw').value})};$('execute-nav').onclick=()=>{if(confirm('确认当前位置与路径正确？执行后 Go2-W 将运动。'))action('nav_execute')};$('stop-nav').onclick=()=>{$('manual-hold').checked=false;action('nav_stop')};
$('shutdown-nav').onclick=()=>{if(!confirm('一键关闭导航软件与指令桥？规划器、8081网页与 rosbridge 会一并退出。'))return;$('manual-hold').checked=false;action('shutdown_navigation')};
$('kill-all').onclick=()=>{if(!confirm('停止全部服务（雷达/FAST-LIO/定位/导航/桥）？关闭后需重新启动定位。'))return;$('manual-hold').checked=false;action('kill_all_services')};
let pickTarget='pose', picking=false, dragStart=null, groundCandidates=[];const poseArrow=new THREE.ArrowHelper(new THREE.Vector3(1,0,0),new THREE.Vector3(),1,0xff66aa);poseArrow.visible=false;scene.add(poseArrow);
$('pick-goal').onclick=()=>{if(!staticMode||previewFile!==activeMap){showError(Error('请先预览当前定位地图'));return}pickTarget='goal';picking=true;controls.enabled=false};
$('pick-pose').onclick=()=>{pickTarget='pose';if(!staticMode){showError(Error('请先预览定位 PCD'));return}picking=true;controls.enabled=false};

function planePoint(event){const rect=renderer.domElement.getBoundingClientRect(), ray=new THREE.Raycaster();ray.setFromCamera(new THREE.Vector2((event.clientX-rect.left)/rect.width*2-1,-(event.clientY-rect.top)/rect.height*2+1),camera);const point=new THREE.Vector3();return ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0,0,1),-Number($(pickTarget+'-z').value)),point)}
renderer.domElement.addEventListener('pointerdown',e=>{if(!picking)return;dragStart=planePoint(e);if(!dragStart)return;renderer.domElement.setPointerCapture(e.pointerId);$(pickTarget+'-x').value=dragStart.x.toFixed(2);$(pickTarget+'-y').value=dragStart.y.toFixed(2);poseArrow.position.copy(dragStart);poseArrow.visible=true});
renderer.domElement.addEventListener('pointermove',e=>{if(!picking||!dragStart)return;const point=planePoint(e);if(!point)return;const delta=point.sub(dragStart);delta.z=0;if(delta.length()<.05)return;$(pickTarget+'-yaw').value=(Math.atan2(delta.y,delta.x)*180/Math.PI).toFixed(1);poseArrow.setDirection(delta.normalize())});
function finishPick(){if(!picking)return;picking=false;dragStart=null;controls.enabled=true}renderer.domElement.addEventListener('pointerup',finishPick);renderer.domElement.addEventListener('pointercancel',finishPick);
$('start').onclick=()=>{staticMode=false;center.set(0,0,0);radius=8;reset();action('start')};$('finish').onclick=()=>action('finish');$('keep').onclick=()=>action('keep');$('discard').onclick=()=>action('discard');$('process').onclick=()=>action('process',{file:$('file').value,voxel:+$('voxel').value});$('refresh').onclick=()=>refresh().catch(showError);
function showError(e){$('error').textContent=e.message}
$('preview').onclick=async()=>{const file=$('file').value;if(!file)return;const button=$('preview');button.disabled=true;try{const c=await api('/api/preview?file='+encodeURIComponent(file));staticMode=true;previewFile=c.file;dispose(layerObject);layerObject=null;draw(c.points);showGround();frame(c.points);updateTelemetry(latestTelemetry);$('cloud-info').textContent=`静态：${c.file} | 原图 ${c.count} 点 / 预览 ${c.points.length} 点 | XYZ 范围 ${c.min.map(n=>n.toFixed(1)).join(',')} → ${c.max.map(n=>n.toFixed(1)).join(',')} m`; }catch(e){showError(e)}finally{button.disabled=false}};
$('live').onclick=()=>{staticMode=false;dispose(layerObject);layerObject=null;dispose(groundObject);groundObject=null;dispose(alignment);alignment=null;draw(accumulated);center.set(0,0,0);radius=8;reset();updateTelemetry(latestTelemetry)};
async function cloudPoll(){try{const c=await api('/api/cloud');if(!c.stamp&&lastStamp){lastStamp=0;accumulated=[];if(!staticMode)draw([])}if(c.points?.length&&c.stamp!==lastStamp){lastStamp=c.stamp;accumulated=accumulated.concat(c.points).slice(-120000);if(!staticMode)draw(accumulated);overlay(c.points)}}catch(e){}setTimeout(cloudPoll,500)}refresh().catch(showError);setInterval(()=>refresh().catch(showError),2000);cloudPoll();


let bodyMarker=null;function updateBodyMarker(){if(bodyMarker){scene.remove(bodyMarker);bodyMarker=null}const m=correction,pose=latestTelemetry&&latestTelemetry.pose;if(!m||!pose)return;const q4=pose.quaternion||[0,0,0,1];const pos=new THREE.Vector3(...(pose.position||[0,0,0]));pos.applyMatrix4(new THREE.Matrix4().set(m[0][0],m[0][1],m[0][2],m[0][3],m[1][0],m[1][1],m[1][2],m[1][3],m[2][0],m[2][1],m[2][2],m[2][3],0,0,0,1));if(!pos.isFinite())return;const g=new THREE.Group();const pole=new THREE.Line(new THREE.BufferGeometry().setFromPoints([pos.clone(),pos.clone().add(new THREE.Vector3(0,0,1.6))]),new THREE.LineBasicMaterial({color:0xffee00}));g.add(pole);const tip=new THREE.Mesh(new THREE.SphereGeometry(.12,16,16),new THREE.MeshBasicMaterial({color:0xffee00}));tip.position.set(pos.x,pos.y,pos.z+1.6);g.add(tip);const ring=new THREE.Mesh(new THREE.RingGeometry(.55,.75,48),new THREE.MeshBasicMaterial({color:0xffee00,side:THREE.DoubleSide}));ring.rotation.x=-Math.PI/2;ring.position.set(pos.x,pos.y,pos.z+.05);g.add(ring);const q=new THREE.Quaternion(q4[0],q4[1],q4[2],q4[3]);const dir=new THREE.Vector3(1,0,0).applyQuaternion(q);dir.z=0;if(dir.lengthSq()<1e-6)dir.set(1,0,0);dir.normalize();const arrow=new THREE.ArrowHelper(dir,new THREE.Vector3(pos.x,pos.y,pos.z+.08),1.1,0xffffff,.28,.16);g.add(arrow);bodyMarker=g;scene.add(g)}

// ---- 全屏：把 3D 视口切到整屏，便于建图时观察 ----
const fullscreenBtn = $('fullscreen');
if (fullscreenBtn) {
  const viewportEl = $('viewport');
  const syncLabel = () => {
    const on = document.fullscreenElement === viewportEl ||
      document.fullscreenElement?.contains?.(viewportEl);
    fullscreenBtn.textContent = on ? '退出全屏' : '全屏';
  };
  fullscreenBtn.onclick = async () => {
    try {
      if (document.fullscreenElement) {
        await document.exitFullscreen();
      } else {
        await viewportEl.requestFullscreen();
      }
    } catch (e) {
      showError(new Error('浏览器拒绝全屏：' + e.message));
    }
    // 全屏后需要重新计算渲染尺寸
    setTimeout(() => {
      const w = viewportEl.clientWidth || window.innerWidth;
      const h = viewportEl.clientHeight || window.innerHeight;
      renderer.setSize(w, h);
      camera.aspect = w / Math.max(1, h);
      camera.updateProjectionMatrix();
    }, 120);
    syncLabel();
  };
  document.addEventListener('fullscreenchange', syncLabel);
  // iOS Safari 不支持 requestFullscreen，退化为铺满窗口
  if (!viewportEl.requestFullscreen) {
    fullscreenBtn.title = '此浏览器不支持标准全屏，将隐藏侧栏铺满窗口';
    fullscreenBtn.onclick = () => {
      const on = document.body.classList.toggle('viewport-max');
      fullscreenBtn.textContent = on ? '退出全屏' : '全屏';
      setTimeout(() => window.dispatchEvent(new Event('resize')), 60);
    };
  }
}

// ---- 导航网页链接：按当前访问的主机名生成，手机端不会跳到 localhost ----
const navLink = $('open-nav-link');
if (navLink) {
  const host = window.location.hostname || '127.0.0.1';
  const proto = window.location.protocol === 'https:' ? 'https' : 'http';
  navLink.href = `${proto}://${host}:8081/`;
  navLink.textContent = `打开导航网页 (${host}:8081) ↗`;
}
