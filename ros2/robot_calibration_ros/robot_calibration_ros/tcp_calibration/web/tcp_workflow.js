/* Station-owned persistence and supervised validation; upstream sampling stays reusable. */
(() => {
  const panel=document.createElement('section');
  panel.innerHTML=`<h2 id="station-title">4 · 保存到工位并选用 TCP</h2>
    <p>每台机器人分别保存标定值。位置来自当前解，方向由你定义；保存不会使能或移动机器人。</p>
    <div class="row"><label>TCP 名称<input id="station-tcp-name" placeholder="suction_left"></label>
    <label>Roll °<input id="station-roll" type="number" value="0"></label><label>Pitch °<input id="station-pitch" type="number" value="0"></label><label>Yaw °<input id="station-yaw" type="number" value="0"></label></div>
    <label class="check"><input id="station-accepted" type="checkbox">我接受当前位置误差，并确认以上工具方向；方向尚未经对针标定。</label>
    <label class="check"><input id="station-default" type="checkbox">作为该机器人下次启动的默认 TCP</label>
    <div class="row"><button id="station-save">保存当前候选到工位</button><select id="station-tcp-select"></select><button id="station-apply">选用已保存 TCP</button></div>
    <label class="check"><input id="station-installed" type="checkbox">已确认实际工具及安装状态与所选 TCP 一致，已退出拖动并停稳。</label>
    <p id="station-registry-status" class="muted"></p>
    <div id="station-cone"><h2>5 · 绕当前 TCP 做锥面验证</h2>
    <p>保持 TCP 位置不变，使工具 Z 轴沿锥面转一圈后返回初始朝向。青色线为计划方向示意，长度仅作显示。
    请观察实体尖端是否偏移；模型显示的 TCP 不动不能证明实际精度。路径预检不包含碰撞检测。</p>
    <div class="row"><label>半角 °<input id="station-cone-angle" type="number" min="0.1" max="10" step="0.1" value="3"></label><button id="station-preview">预览并检查可达性</button></div>
    <label class="check"><input id="station-interlock" type="checkbox">已核对完整机械臂和工具的扫掠空间，固定针尖不会形成刚性顶压，具备停止及观察条件。</label>
    <div class="row"><button id="station-acquire">取得验证控制权</button><button id="station-enable">使能机器人</button><button id="station-execute">执行已预览锥面</button><button id="station-stop">停止验证</button><button id="station-recover">确认状态并恢复</button></div>
    <p id="station-motion-status" class="muted">尚未生成路径；打开页面不会使能或运动。</p></div>`;
  document.querySelector('main').append(panel);
  const $s=id=>document.getElementById('station-'+id);
  for(const button of panel.querySelectorAll('button'))button.disabled=button.id!=='station-stop';
  let token=null, pending=false, registry=null, workflow=null, overlay=null, overlayKey=null;
  const call=(action,body={})=>request(action,body);
  async function act(action,body={}) {
    if(pending)return;
    pending=true; error('');
    try {const result=await call(action,body); if(result?.control_session)token=result.control_session; return result;}
    catch(e){error(e.message);} finally {pending=false; await refresh(); update();}
  }
  $s('save').onclick=()=>{
    const fields=['roll','pitch','yaw'].map(k=>$s(k).value);
    if(fields.some(v=>!v.trim()||!Number.isFinite(Number(v))))return error('请填写有限的工具方向角');
    const [r,p,y]=fields.map(v=>Number(v)*Math.PI/360), cr=Math.cos(r),sr=Math.sin(r),cp=Math.cos(p),sp=Math.sin(p),cy=Math.cos(y),sy=Math.sin(y);
    act('registry_save',{name:$s('tcp-name').value,accepted:$s('accepted').checked,default:$s('default').checked,
      orientation:[sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy],revision:state?.station_tcp?.revision});
  };
  $s('apply').onclick=()=>act('registry_apply',{name:$s('tcp-select').value,revision:registry?.revision,installation_confirmed:$s('installed').checked});
  $s('preview').onclick=()=>act('cone_preview',{angle_deg:Number($s('cone-angle').value),samples:24});
  $s('acquire').onclick=()=>act('control_acquire',{interlock_confirmed:$s('interlock').checked});
  $s('enable').onclick=()=>act('control_enable',{control_session:token});
  $s('execute').onclick=()=>act('cone_execute',{control_session:token,plan_id:workflow?.plan?.id,interlock_confirmed:$s('interlock').checked});
  $s('stop').onclick=async()=>{try{await call('control_stop');token=null;}catch(e){error(e.message);}};
  $s('recover').onclick=()=>act('control_recover',{confirmed:$s('interlock').checked});
  setInterval(async()=>{
    const current=token;
    if(!current)return;
    try {await call('control_heartbeat',{control_session:current});}
    catch(e){
      if(token!==current)return;
      token=null;
      try {
        state=await request('state');render();update();
        // Normal completion closes the session while a heartbeat may be in flight.
        if(!['stopping','succeeded','failed'].includes(state?.station_tcp?.workflow?.run?.status))error(e.message);
      } catch(_) {error(e.message);}
    }
  },350);
  async function draw(plan) {
    const key=plan?.id;
    if(!scene||overlayKey===key)return;
    overlayKey=key;
    if(overlay){scene.scene.remove(overlay);overlay.geometry.dispose();overlay.material.dispose();overlay=null;}
    if(!plan)return;
    const THREE=await import('three'), points=[];
    for(const pose of plan.poses){const start=new THREE.Vector3(...pose.position),end=new THREE.Vector3(0,0,.08).applyQuaternion(new THREE.Quaternion(...pose.orientation)).add(start);points.push(start,end);}
    overlay=new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(points),new THREE.LineBasicMaterial({color:'#52ded2'}));scene.scene.add(overlay);
  }
  function update(){
    registry=state?.station_tcp;workflow=registry?.workflow;
    if(!registry)return;
    const scara=!!state.view?.scara;
    $s('title').textContent=scara?'4 · 保存 TCP 候选到工位':'4 · 保存到工位并选用 TCP';
    if($s('scope'))$s('scope').textContent=scara?'仅保存候选，不在此处切换工具或执行运动。':'采样只读取反馈；下方验证运动需单独确认并启动。';
    $s('cone').hidden=scara;
    $s('apply').hidden=$s('tcp-select').hidden=$s('installed').parentElement.hidden=scara;
    for(const axis of ['roll','pitch']){
      $s(axis).disabled=scara;
      if(scara)$s(axis).value='0';
    }
    const candidateNote=[...document.querySelectorAll('#result p strong')].find(e=>e.textContent.includes('工具方向'));
    if(candidateNote)candidateNote.textContent='工具方向未标定；保存和选用状态见下方工位 TCP 配置。';
    const names=['flange',...Object.keys(registry.robot?.entries||{})], select=$s('tcp-select'), previous=select.value;
    if(JSON.stringify([...select.options].map(o=>o.value))!==JSON.stringify(names)){select.replaceChildren(...names.map(n=>new Option(n,n)));select.value=names.includes(previous)?previous:names[0];}
    const current=state.robot_state?.frames?.tcp?.active;
    $s('registry-status').textContent=`当前生效：${current||'未知'} · 工位配置版本 ${registry.revision} · 启动默认：${registry.robot?.active||'flange'}`;
    const c=workflow?.control,plan=workflow?.plan,run=workflow?.run, running=['running','stopping'].includes(run?.status);
    $s('motion-status').textContent=c?.fault|| (running?`验证 ${run.status} · 已完成 ${run.completed_segments}/${run.plan.poses.length} 段`:plan?`已预检 ${plan.poses.length} 段，预计 ${plan.duration.toFixed(1)} 秒；半角 ${plan.angle_deg}°。`:run?`最近验证：${run.status}。实物精度待人工观察判断。`:'尚未生成路径。');
    for(const id of ['save','apply','preview','acquire','enable','execute','recover'])$s(id).disabled=pending||!state.robot_state;
    $s('save').disabled ||= !state.solution||!$s('accepted').checked||c?.active||running;
    $s('apply').disabled ||= !$s('installed').checked||c?.active||running;
    $s('preview').disabled ||= c?.active||running;
    $s('acquire').disabled ||= c?.active||running||!plan||!$s('interlock').checked;
    const ready=state.robot_state?.enabled===true && state.robot_state?.command_ready===true;
    if(token && !running && !ready && !c?.fault) $s('motion-status').textContent='已取得控制权，请显式使能机器人后再执行验证。';
    $s('enable').disabled ||= !token||running||ready;
    $s('execute').disabled ||= !ready||!token||!plan||running||!$s('interlock').checked;
    $s('recover').disabled ||= c?.active||running||!$s('interlock').checked;
    const usablePlan=state.robot_state&&!state.error&&(JSON.stringify(plan?.frames)===JSON.stringify(state.robot_state.frames))?plan:null;
    draw(usablePlan).catch(e=>error(e.message));
  }
  setInterval(update,250);
})();
