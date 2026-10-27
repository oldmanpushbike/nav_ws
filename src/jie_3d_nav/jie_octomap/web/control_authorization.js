// Single-page authorization for the existing jie Web controls.
export function attachControlAuthorization(ros, ROSLIB, stopMotion) {
  const enable = new ROSLIB.Topic({ros, name:'/go2w_cmd_enable', messageType:'std_msgs/Bool'});
  const heartbeat = new ROSLIB.Topic({ros, name:'/go2w_control_heartbeat', messageType:'std_msgs/Bool'});
  const status = new ROSLIB.Topic({ros, name:'/go2w_cmd_enabled', messageType:'std_msgs/Bool'});
  let authorized = false, lastStatus = 0, requestedAt = 0;
  let panel = document.getElementById('go2w-authorization');
  if (!panel) {
    panel = document.createElement('div'); panel.id='go2w-authorization';
    panel.innerHTML='<button id="go2w-enable" type="button">确认授权运动</button> <button id="go2w-disable" type="button">停止并禁用</button><p id="go2w-state">等待指令桥状态；未授权</p><small>授权后摇杆或自主确认都可能引起运动。仅限单操作者现场监督；切后台、断连将撤销授权，恢复后需重新确认。</small>';
    document.getElementById('manual-velocity-display').after(panel);
  }
  const label=panel.querySelector('#go2w-state');
  function disable() {
    authorized=false;
    if(ros.isConnected){stopMotion();enable.publish(new ROSLIB.Message({data:false}));}
    label.textContent='未授权 / 已请求禁用';
  }
  panel.querySelector('#go2w-enable').onclick=()=>{
    if(!ros.isConnected || Date.now()-lastStatus>1500){label.textContent='指令桥未连接或状态过期，不能授权';return;}
    if(!confirm('机器人可能运动。确认独立急停有效、场地安全且只有一名操作者？授权后才能使用摇杆或执行路径。'))return;
    stopMotion();heartbeat.publish(new ROSLIB.Message({data:true}));
    requestedAt=Date.now();authorized=true;enable.publish(new ROSLIB.Message({data:true}));
  };
  panel.querySelector('#go2w-disable').onclick=disable;
  const callback=msg=>{
    lastStatus=Date.now();
    if(!msg.data && Date.now()-requestedAt>600) authorized=false;
    label.textContent=msg.data?'桥已使能（不代表定位或SDK执行成功）':'桥已禁用';
  };
  status.subscribe(callback);
  const timer=setInterval(()=>{
    if(authorized && Date.now()-lastStatus>1500){disable();return;}
    if(authorized && ros.isConnected) heartbeat.publish(new ROSLIB.Message({data:true}));
  },400);
  const hidden=()=>{if(document.hidden)disable();};
  document.addEventListener('visibilitychange',hidden);
  window.addEventListener('pagehide',disable);
  const stopButton=document.getElementById('stop-navigation-btn');
  stopButton.addEventListener('click',disable);
  ros.on('close',disable);
  return ()=>{disable();stopButton.removeEventListener('click',disable);clearInterval(timer);status.unsubscribe(callback);document.removeEventListener('visibilitychange',hidden);window.removeEventListener('pagehide',disable);ros.off('close',disable);};
}
