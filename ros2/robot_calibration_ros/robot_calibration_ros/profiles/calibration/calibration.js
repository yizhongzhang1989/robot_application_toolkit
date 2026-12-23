const $=id=>document.getElementById(id);
let stopPending=false,lastJob='',heartbeatReady=false;
let state=null,liveState=null,sessionKey=null,ownedRobot=null,sessionTopology='',sampleTopology='',jointTopology='',selectionSession;
const notice=(message,error=false)=>{$('notice').textContent=message;$('notice').className=error?'error':'';};
function calibrationError(error){return /need at least (30 fitting views|6 independent validation views)/.test(error||'')?'历史任务受旧数量门槛限制；现在可使用全部已采图像重新标定。':error;}
let scene,sceneLoading=false;
async function ensureScene(data){if(scene||sceneLoading||!data.robots.some(r=>r.model_url))return;sceneLoading=true;try{const {CalibrationScene}=await import('./calibration_scene.js');scene=new CalibrationScene($('scene-canvas'),$('scene'),message=>$('scene-status').textContent=message);$('reset-view').onclick=()=>scene.reset();}catch(e){$('scene-status').textContent='3D 显示不可用：'+e.message;}finally{sceneLoading=false;}}
async function post(action,body={}){const response=await fetch('/api/calibration/'+action,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({request_id:crypto.randomUUID(),...body})});const value=await response.json();if(!response.ok)throw Error(value.error||'请求未完成');return value;}
function bind(id,action){$(id).onclick=async()=>{const button=$(id);if(button.dataset.pending)return;button.dataset.pending='true';button.disabled=true;try{await action();}catch(e){notice(e.message,true);}finally{delete button.dataset.pending;button.disabled=false;renderTeaching(state);if(state)renderReadiness(state);}};}
function options(id,values){const select=$(id),before=select.value;const signature=JSON.stringify(values);if(select.dataset.signature===signature)return;select.dataset.signature=signature;select.replaceChildren();for(const [value,label]of values){const option=document.createElement('option');option.value=value;option.textContent=label;select.append(option);}if(values.some(([v])=>v===before))select.value=before;}
function robot(){return state?.robots.find(r=>r.id===($('robot').value||state.selected?.robot_id));}
function controlBody(){return {robot_id:ownedRobot||$('robot').value,session_key:sessionKey};}
function teachingBody(){return {session_id:state?.selected?.id,robot_id:$('robot').value,camera_id:$('camera').value};}
let teachingPlan=null,teachingSignature='',automaticStarting=false,automaticMessage=null,automaticJobId=null,replayPlan=null;
function automaticNotice(text,error=false){automaticMessage={text,error};renderTeaching(state);notice(text,error);}
function openTask(name){
  const task=$('task-'+name);
  task.open=true;
  task.scrollIntoView({block:'start'});
}
for(const [id,action,message] of [['record-point','record_point','已记录实测点位'],['record-start','record_start','正在记录实测轨迹'],['record-stop','record_stop','轨迹录制已结束'],['record-clear','record_clear','已开始新的示教记录，原记录已归档'],['sample-teaching','sample_teaching','已按轨迹均匀选取采样点']]){
  bind(id,async()=>{const result=await post(action,{...teachingBody(),count:Number($('sample-count').value)});if(state)state.teaching=result.cleared?null:result;teachingPlan=null;automaticMessage=null;$('automatic-confirmed').checked=false;notice(message);});
}
async function prepareTeaching(remaining=false){
  openTask('capture');teachingPlan=null;$('automatic-confirmed').checked=false;
  if(robot()?.read_only&&!robot()?.point_capture){
    automaticMessage=null;
    notice('请在机器人控制器定位，停稳后点击「采集当前位置」。示教点不包含图像。');
    return;
  }
  automaticNotice('正在检查实测起点并生成示教采集计划…');
  try{
  const identity=teachingBody(),plan=await post(robot()?.point_capture?'point_plan':'plan_teaching',remaining?{...identity,remaining_only:true}:identity);
  if(JSON.stringify(identity)!==JSON.stringify(teachingBody()))throw Error('设备或会话已切换，请重新生成计划');
  teachingPlan=plan;
  const points=teachingPlan.waypoints;
  const policy=teachingPlan.sampling_policy;
  $('teaching-plan').textContent=`${points.length} 个采样点 · ${points.filter(p=>p.split==='fit').length} 拟合 / ${points.filter(p=>p.split==='validation').length} 独立验证\n${policy?`静止观测采样：${policy.adjusted_points} 个点向限位内侧调整，余量 ${policy.joint_limit_margin_rad} rad；本次到位范围 ${policy.joint_goal_tolerance_rad} rad。采图采用实测关节位置，普通运动精度不变。`:'机器人按记录关节位置依次执行。'}\n蓝线表示原始实测示教轨迹；原始记录保留。\nTCP 观察范围 / m：${teachingPlan.workspace_min.map(n=>n.toFixed(3)).join(', ')} → ${teachingPlan.workspace_max.map(n=>n.toFixed(3)).join(', ')}\n顺序：${points.map(p=>p.id).join(' → ')}`;
  $('teaching-plan').classList.toggle('point-plan',!!plan.path);
  if(plan.path){
    const mm=values=>values.map(n=>(1000*n).toFixed(1)).join(' / ');
    $('teaching-plan').textContent=`关节定位 · 速度 ${plan.speed_j}% · 加速度 ${plan.acc_j}%\n蓝线为关节插值预览，未检查碰撞。\nTCP 范围 / mm：${mm(plan.workspace_min)} → ${mm(plan.workspace_max)}\n起点：${mm(plan.path[0])}\n顺序 · XYZ / mm · R / °\n`+points.map(p=>`${p.id}  ${mm(p.pose.position)}  ${yawDegrees(p.pose)}°  ${p.split==='fit'?'拟合':'验证'}`).join('\n');
  }
  if(plan.completed_prefix)$('teaching-plan').prepend(`保留本会话已采的 ${plan.completed_prefix} 张，仅补采下列 ${points.length} 点。\n`);
  if(plan.arrived_motion)$('teaching-plan').prepend(`${points[0].id} 已到位，仅原地补拍，不重发运动。\n`);
  automaticMessage=null;renderTeaching(state);notice('计划已生成，请核对完整路径后确认执行');
  $('automatic-confirmed').scrollIntoView({block:'center'});$('automatic-confirmed').focus({preventScroll:true});
  }catch(e){automaticNotice('计划生成失败：'+e.message,true);$('automatic-status').scrollIntoView({block:'center'});throw e;}
}
bind('plan-teaching',prepareTeaching);bind('next-teaching',prepareTeaching);
bind('plan-remaining',()=>prepareTeaching(true));
$('automatic-confirmed').onchange=()=>{automaticMessage=null;renderTeaching(state);};
bind('run-teaching',async()=>{
  if(!heartbeatReady)throw Error('控制心跳服务尚未就绪，请等待或重新加载页面');
  if(!$('automatic-confirmed').checked||!teachingPlan)throw Error('先查看计划并核对执行路径');
  if(automaticStarting)return;
  automaticStarting=true;
  let acquired=false;
  try{
    const solve=$('solve-after').checked;
    if(teachingPlan.path){
      const key=crypto.randomUUID(),identity=teachingBody();
      const job=await post('point_run',{...identity,plan_id:teachingPlan.id,session_key:key,setup_confirmed:true,interlock_confirmed:true,solve});
      sessionKey=key;ownedRobot=identity.robot_id;automaticJobId=job.id;state.job=job;
      teachingPlan=null;automaticMessage=null;$('automatic-confirmed').checked=false;
      notice('正在按审核点位采集，停止后不会自动续跑');return;
    }
    automaticNotice('正在取得机器人控制权…');
    if(!sessionKey){const value=await post('acquire',{robot_id:$('robot').value,interlock_confirmed:true});sessionKey=value.session_key;ownedRobot=$('robot').value;acquired=true;}
    if(!robot()?.state?.command_ready){
      automaticNotice('正在使能机器人，等待可执行反馈…');
      await teach('enable');
      let ready=false;const deadline=performance.now()+3000;
      while(performance.now()<deadline){
        const response=await fetch('/api/calibration/live',{signal:AbortSignal.timeout(800)}),live=await response.json();
        const measured=live.robots?.find(r=>r.id===ownedRobot)?.state;
        if(measured?.command_ready&&measured.mode==='idle'&&!measured.errors?.length){ready=true;break;}
        await new Promise(resolve=>setTimeout(resolve,50));
      }
      if(!ready)throw Error('使能后尚未收到可执行的新鲜反馈');
    }
    automaticNotice('正在提交示教采集任务…');
    const job=await post('run_teaching',{...teachingBody(),...controlBody(),setup_confirmed:true,solve});
    automaticJobId=job.id;state.job=job;teachingPlan=null;automaticMessage=null;notice('正在逐点运动采集');
  }catch(e){automaticNotice('自动采集未启动：'+e.message,true);if(acquired){try{await post('stop',controlBody());}catch(cleanup){automaticNotice('自动采集未启动：'+e.message+'；停止确认失败：'+cleanup.message,true);}finally{sessionKey=ownedRobot=null;}}throw e;}
  finally{automaticStarting=false;renderTeaching(state);}
});
bind('cancel-automatic',async()=>{await post('stop',controlBody());sessionKey=ownedRobot=null;notice('已请求停止自动任务，已采数据保留');});
bind('recover-automatic',async()=>{
  automaticNotice('正在核对机器人状态并解除上次中断…');
  try{
    await post(robot()?.point_capture?'point_recover':'recover',{robot_id:$('robot').value,confirmed:true});
    teachingPlan=null;$('automatic-confirmed').checked=false;
    const r=robot();if(r?.control)r.control.fault=null;
    automaticNotice('中断已解除，机器人没有恢复运动。请生成 / 更新示教采集计划，再确认执行。');
  }catch(e){automaticNotice('无法解除中断：'+e.message,true);throw e;}
});
function yawDegrees(pose){
  const [x,y,z,w]=pose.orientation;
  return (Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))*180/Math.PI).toFixed(2);
}
function nearbyPose(a,b){
  if(!a?.orientation||!b?.orientation)return false;
  const distance=Math.hypot(...a.position.map((v,i)=>v-b.position[i]));
  const dot=a.orientation.reduce((n,v,i)=>n+v*b.orientation[i],0);
  return distance<0.002&&Math.abs(dot)>Math.cos(0.01/2);
}
function renderManualReference(selected,points,arm){
  const link=$('manual-dashboard');
  link.hidden=!arm.dashboard_url;
  if(arm.dashboard_url)link.href=arm.dashboard_url;
  $('manual-reference').hidden=!selected?.scara||!points.length;
  if($('manual-reference').hidden)return;
  const rows=points.map(({id,pose})=>{
    const here=nearbyPose(pose,arm.state?.tcp_pose);
    const saved=selected.samples.some(s=>nearbyPose(pose,s.after?.tcp_pose));
    return [id,pose.position.map(v=>(v*1000).toFixed(2)).join(' / '),yawDegrees(pose),
      [here?'当前':'',saved?'有图':''].filter(Boolean).join(' · ')||'—'];
  });
  const table=$('manual-points'),signature=JSON.stringify(rows);
  if(table.dataset.signature===signature)return;
  table.dataset.signature=signature;
  table.replaceChildren();
  for(const fields of rows){
    const row=table.insertRow();
    for(const text of fields)row.insertCell().textContent=text;
  }
}
function renderTeaching(data){
  if(!data)return;
  const t=data.teaching,selected=data.selected;
  const matched=selected&&selected.robot_id===$('robot').value&&selected.camera_id===$('camera').value&&selected.calibration_mode!=='intrinsic';
  const recording=t?.status==='recording',busy=data.job?.status==='running'||automaticStarting;
  const arm=data.robots.find(r=>r.id===selected?.robot_id),native=arm?.point_capture,manual=!!arm?.read_only&&!native;
  $('point-guide').hidden=!native;
  $('solve-after').disabled=busy;
  $('run-teaching').textContent=$('solve-after').checked?'开始自动采集并标定':'开始自动采集';
  const singleOnly=manual||selected?.calibration_mode==='intrinsic';
  $('automatic-section').hidden=singleOnly;
  $('replay').closest('details').hidden=singleOnly||!!native;
  $('manual-section').hidden=!manual;
  $('manual-guide').hidden=!manual;
  $('teaching-guide').hidden=$('sampling-guide').hidden=manual;
  $('next-teaching').textContent=manual?'下一步：手动逐点采图':'下一步：查看示教采集计划';
  if(manual)renderManualReference(selected,t?.waypoints||[],arm);
  $('teaching-count').textContent=t?`${t.recorded_count} 个实测记录 · ${t.waypoints.length} 个采样点`:'尚无示教记录';
  $('teaching-status').textContent=!matched?'请选择与当前手眼会话一致的机械臂和相机':t?.error?(t.status==='captured'?'采图完成，标定未完成：':'记录中断：')+calibrationError(t.error):recording?'正在记录：可拖动机械臂，完成后点击结束录制':t?.waypoints.length?'采样点已显示在 3D 场景，可进入第 3 步':'可记录离散点位，或开始连续轨迹录制';
  for(const id of ['record-point','record-start','record-clear','sample-teaching','plan-teaching'])$(id).disabled=!matched||busy||recording||!!$(id).dataset.pending;
  if(manual&&matched&&!t?.error&&!recording)$('teaching-status').textContent=`已记录 ${t?.waypoints.length||0} 个参考点 · 已保存 ${selected.samples.length} 张图像`;
  $('next-teaching').disabled=!matched||busy||recording||(!manual&&!t?.waypoints.length)||!!$('next-teaching').dataset.pending;
  $('record-stop').disabled=!recording;
  if(teachingPlan&&(teachingPlan.source_session!==selected?.id||!t||t.revision>teachingPlan.revision||Date.now()/1000-teachingPlan.created_unix>120)){
    teachingPlan=null;$('automatic-confirmed').checked=false;
    automaticMessage={text:'计划已过期或示教记录已改变。点击“生成 / 更新示教采集计划”即可继续，已有轨迹和采样点保留。',error:true};
    $('teaching-plan').textContent='需要更新计划；已有示教轨迹和采样点保留。';
  }
  const enough=!!t?.waypoints.length;
  const control=robot()?.control,fault=native?.fault||control?.fault;
  $('plan-remaining').hidden=!(native&&t?.status==='capture_failed'&&selected.samples.length>0&&selected.samples.length<t.waypoints.length);
  $('plan-remaining').disabled=!matched||busy||!!fault||!!$('plan-remaining').dataset.pending;
  $('run-teaching').disabled=manual||!heartbeatReady||!matched||busy||recording||!!fault||!enough||!teachingPlan||!!teachingPlan.path!==!!native||!$('automatic-confirmed').checked||!!$('run-teaching').dataset.pending;
  $('recover-automatic').hidden=!fault;
  $('recover-automatic').disabled=manual||!matched||busy||!!control?.active||!!control?.stopping||!!$('recover-automatic').dataset.pending;
  $('automatic-confirmed').disabled=!matched||busy||!teachingPlan;
  const job=data.job,phase={moving:'运动到采样点',settling:'等待静止',capturing:'采集原图与位姿',solving:'求解并生成报告',completed:'已完成'};
  $('automatic-progress').textContent=job?.kind==='automatic'?`${phase[job.phase]||job.status} · ${job.progress} / ${job.total||t?.waypoints.length||0}`:'等待自动采集';
  if(singleOnly)$('automatic-progress').textContent=`已采 ${selected.samples.length} 张`;
  let message=!matched?'请在第 1 步选择与会话一致的机械臂和相机。':recording?'先结束轨迹录制，再选择采样点。':!t?.waypoints.length?'先在第 2 步录制并选取采样点。':!enough?'请先记录采样点。':!teachingPlan?`已有 ${t.waypoints.length} 个示教采样点，请点击“生成 / 更新示教采集计划”。`:!$('automatic-confirmed').checked?'下一步：勾选上方执行确认，再点击“开始自动采集并标定”。':'已就绪，点击“开始自动采集并标定”。';
  let error=false;
  if(job?.kind==='automatic'&&(job.status==='running'||(!teachingPlan&&(job.id===automaticJobId||['captured','interrupted'].includes(t?.status))))){
    message=job.status==='failed'?(t?.status==='captured'?'采图完成，标定未完成：':'自动采集失败：')+calibrationError(job.error):job.status==='succeeded'?(job.result?.solution?'自动采集与标定已完成，可进入第 4 步查看报告。':'自动采图已完成，可在下方核对有效观测并运行标定。'):job.status==='cancelled'?'自动采集已取消，已采数据保留。':`${phase[job.phase]||'正在启动自动采集'} · ${job.progress||0} / ${job.total||t?.waypoints.length||0}`;
    error=job.status==='failed';
  }
  if(automaticMessage?.heartbeatJob&&automaticMessage.heartbeatJob===job?.id&&(job.status!=='running'||job.phase==='solving'))automaticMessage=null;
  if(automaticMessage){message=automaticMessage.text;error=automaticMessage.error;}
  if(fault&&!automaticStarting&&!$('recover-automatic').dataset.pending){
    const reason=fault.startsWith('cleanup_failed')?'上次停止未确认完成':fault;
    message='需要先解除中断：'+reason+'。核对机器人已静止、无人操作后，点击“核对现场后解除中断”；解除本身不会恢复运动。';error=true;
  }
  $('automatic-status').textContent=message.replace('开始自动采集并标定',$('run-teaching').textContent);$('automatic-status').classList.toggle('error',error);
  if(teachingPlan?.path&&t)t.preview={id:teachingPlan.id,path:teachingPlan.path};
  if(!automaticStarting&&job?.id===automaticJobId&&(job.status!=='running'||['solving','completed'].includes(job.phase))&&sessionKey&&!robot()?.control?.active)sessionKey=ownedRobot=null;
  if(replayPlan&&replayPlan.session!==selected?.id)replayPlan=null;
  $('replay').disabled=!replayPlan||!$('setup-confirmed').checked||!sessionKey||ownedRobot!==selected?.robot_id||busy||!!$('replay').dataset.pending;
  $('replay-status').textContent=job?.kind==='replay'&&job.status==='failed'?'重采失败：'+calibrationError(job.error)+'。新录制的示教点请使用上方自动采集入口。':!replayPlan?'先生成此工具自己的重采计划；示教采集计划不能用于此按钮。':!$('setup-confirmed').checked?'请核对并勾选此重采计划的执行确认。':!sessionKey?'请先在第 2 步取得控制权并使能机器人。':'重采计划已就绪。';
  const signature=JSON.stringify([selected?.id,t?.revision,t?.waypoints.length]);
  if(signature!==teachingSignature){teachingSignature=signature;$('teaching-points').replaceChildren();for(const point of t?.waypoints||[]){const row=document.createElement('tr');for(const text of [point.id,point.split==='fit'?'拟合':'独立验证',point.pose.position.map(n=>n.toFixed(4)).join(' / ')]){const cell=document.createElement('td');cell.textContent=text;row.append(cell);}$('teaching-points').append(row);}}
  window.calibrationTeachingState=t;
}
function teach(operation,args={}){return post('teach',{...controlBody(),operation,arguments:args});}
$('session-link').onclick=event=>{event.preventDefault();openTask('session');$('robot').focus({preventScroll:true});};
// The toolkit owns the schema, parameter controls, conversion and pattern geometry.
// Load its original classic scripts only when the picker is requested.
let picker, pickerLoading, patternInitialized=false;
let patternInput=$('pattern');
export function bindPatternPicker(button,input){
  button.addEventListener('click',()=>{patternInput=input;});
}
bindPatternPicker($('choose-pattern'),$('pattern'));
const patternScripts=new Map();
function loadPatternScript(name){
  if(!patternScripts.has(name))patternScripts.set(name,new Promise((resolve,reject)=>{
    const script=document.createElement('script');
    script.src='/calibration-assets/toolkit/'+name;
    script.onload=resolve;
    script.onerror=()=>{patternScripts.delete(name);reject(Error('无法加载标定板选择器'));};
    document.head.append(script);
  }));
  return patternScripts.get(name);
}
async function createPicker(){
  const [response]=await Promise.all([
    fetch('/api/calibration/patterns'),
    loadPatternScript('chessboard-config.js'),
    loadPatternScript('pattern-modal.js')
  ]);
  if(!response.ok)throw Error('读取标定板类型失败');
  const definitions=await response.json();
  class StationPatternPicker extends PatternSelectionModal {
    onPatternSelected(event){
      super.onPatternSelected(event);
      $('apply-pattern').disabled=true;
    }
    generateParameterForm(){
      super.generateParameterForm();
      // A physical length such as 6.6 mm is valid even with a 1 mm spinner step.
      for(const param of this.availablePatterns[this.selectedPattern].parameters){
        if(param.type==='float')$('modal-param-'+param.name).step='any';
      }
    }
    invalidate(){
      clearTimeout(this.timer);
      this.request=Symbol();
      this.validated=null;
      $('apply-pattern').disabled=true;
      $('pattern-preview-container').replaceChildren();
    }
    updatePreview(){
      this.invalidate();
      const request=this.request;
      $('pattern-info-display').textContent='正在生成预览…';
      this.timer=setTimeout(async()=>{
        try{
          const pattern=this.getCurrentConfiguration();
          $('apply-pattern').disabled=true;
          if(!pattern)return;
          if($('pattern-config-container').querySelector(':invalid'))throw Error('请检查参数范围和必填项');
          const result=await post('pattern_preview',{pattern});
          if(this.request!==request)return;
          const image=new Image();
          image.alt=result.pattern.name;
          image.src='data:image/png;base64,'+result.png;
          $('pattern-preview-container').replaceChildren(image);
          $('pattern-info-display').textContent=result.pattern.name+' · 尺寸单位 m';
          this.validated=result.pattern;
          $('apply-pattern').disabled=false;
        }catch(error){
          if(this.request===request)$('pattern-info-display').textContent=error.message;
        }
      },180);
    }
    applyConfiguration(){
      if(!this.validated)return;
      patternInput.value=JSON.stringify(this.validated,null,2);
      patternInput.dispatchEvent(new Event('input',{bubbles:true}));
      patternInput.closest('details').open=true;
      $('pattern-picker').hidePopover();
      patternInput.scrollIntoView({block:'nearest'});
      notice('已填入 '+this.validated.name+(patternInput===$('pattern')?' 参数，创建会话时生效':' 参数，用于识别固定点'));
    }
  }
  const modal=new StationPatternPicker();
  modal.availablePatterns=definitions;
  modal.setupEventListeners();
  return modal;
}
$('pattern-picker').addEventListener('toggle',async event=>{
  if(event.newState==='closed'){picker?.invalidate();return;}
  const select=$('pattern-type-select');
  select.disabled=true;
  $('pattern-info-display').textContent='正在加载标定板类型…';
  try{
    pickerLoading??=createPicker();
    picker=await pickerLoading;
    if(!$('pattern-picker').matches(':popover-open'))return;
    let current;
    try{current=JSON.parse(patternInput.value);}catch{current=null;}
    const known=current?.parameters&&Object.hasOwn(picker.availablePatterns,current.pattern_id);
    picker.selectedConfig=known?current:null;
    select.replaceChildren(new Option('',known?current.pattern_id:''));
    picker.populatePatternSelect();
    $('apply-pattern').disabled=true;
    select.disabled=false;
    select.focus();
  }catch(error){
    if(!picker)pickerLoading=null;
    $('pattern-info-display').textContent=error.message;
  }
});
function restorePattern(session){
  $('session-pattern').hidden=!session?.pattern;
  if(!session?.pattern)return;
  $('pattern').value=JSON.stringify(session.pattern,null,2);
  patternInitialized=true;
  $('board-frame').value=session.board_frame;
  $('setup-id').value=session.setup_id;
  $('session-name').value=session.name;
  $('session-pattern-name').textContent='本次标定板：'+(session.pattern.name||session.pattern.pattern_id);
  $('pattern-draft').hidden=true;
  $('download-pattern').onclick=()=>{
    const file=new Blob([JSON.stringify(session.pattern,null,2)],{type:'application/json'});
    const link=document.createElement('a');
    link.href=URL.createObjectURL(file);
    link.download=session.id+'-pattern.json';
    link.click();
    setTimeout(()=>URL.revokeObjectURL(link.href),1000);
  };
}
$('pattern').oninput=()=>{
  patternInitialized=true;
  $('pattern-draft').hidden=$('pattern').value===JSON.stringify(state?.selected?.pattern,null,2);
};
// Optical parameters come from a completed solve, not the resized preview or a mount estimate.
const opticsFields=['image_size','camera_matrix','distortion_coefficients'];
const emptyScara=JSON.parse($('scara-data').defaultValue);
const lensSelect=$('intrinsics-source'),lensNote=$('intrinsics-note');
let lensCamera='',lensKey='',lensEpoch=0,lensChoices=[],chosenLens=null,manualLens=false;
const opticalKey=value=>JSON.stringify(opticsFields.map(k=>value[k]));
function scaraDraft(){return JSON.parse($('scara-data').value);}
function putScara(params){
  $('scara-data').value=JSON.stringify(params,null,2);
  $('scara-z').value=Number.isFinite(params.board_z)?Number((params.board_z*1000).toPrecision(14)):'';
  $('scara-datum').value=params.datum_source||'';
  $('scara-estimated').checked=params.estimated!==false;
}
function selectLens(item){
  chosenLens=item;
  manualLens=!item;
  lensSelect.value=item?.solution_id||'';
  if(!item){
    lensNote.textContent='手动填写：请核对原图尺寸、相机矩阵和畸变系数。';
    $('scara-json').open=true;
    return;
  }
  let params;
  try{params=scaraDraft();}catch{params={...emptyScara};}
  for(const key of opticsFields)params[key]=item[key];
  putScara(params);
  lensNote.textContent=item.camera_id+' · '+item.image_size.join(' × ')+' · RMS '+item.rms_px.toFixed(3)+' px · '+(item.accepted?'已验收':'候选，未验收');
}
function syncIntrinsics(saved=null){
  if($('calibration-mode').value!=='scara_eye_in_hand'){
    lensEpoch++;lensKey='';return;
  }
  const camera=$('camera').value,setup=$('setup-id').value.trim();
  const size=liveState?.camera_id===camera&&liveState.image?.fresh?liveState.image.image_size:null;
  const key=JSON.stringify([camera,setup,size]);
  if(!saved&&lensCamera===camera&&(!size||key===lensKey))return;
  const epoch=++lensEpoch;
  const changed=camera!==lensCamera;
  lensKey=key;lensCamera=camera;
  if(saved){
    const legacy=!Object.hasOwn(saved.scara,'board_z');
    $('legacy-scara-height').hidden=!legacy;
    // Restore the original optics, never substitute the previous camera Z for board Z.
    putScara(legacy?{...emptyScara,...Object.fromEntries(opticsFields.map(k=>[k,saved.scara[k]]))}:saved.scara);
    manualLens=true;chosenLens=null;
  }else if(changed){
    $('legacy-scara-height').hidden=true;
    putScara(emptyScara);
    manualLens=false;chosenLens=null;
  }else if(!manualLens){
    putScara({...scaraDraft(),...Object.fromEntries(opticsFields.map(k=>[k,emptyScara[k]]))});
    chosenLens=null;
  }
  lensChoices=[];
  lensSelect.replaceChildren(new Option('手动填写',''));
  lensNote.textContent=saved?'当前会话已保存的内参':camera?'等待相机原图分辨率…':'请选择相机';
  if(!camera||!size)return;
  const frozen=state?.selected?.scara&&state.selected.camera_id===camera?state.selected:null;
  lensNote.textContent='正在匹配 '+camera+' · '+size.join(' × ')+'…';
  fetch('/api/calibration/cameras/'+encodeURIComponent(camera)+'/intrinsics',{signal:AbortSignal.timeout(5000)})
    .then(async response=>{
      if(!response.ok)throw Error('读取内参失败');
      const results=await response.json();
      if(epoch!==lensEpoch)return;
      lensChoices=results.filter(r=>r.camera_id===camera&&r.image_size[0]===size[0]&&r.image_size[1]===size[1]);
      for(const r of lensChoices){
        const label=r.name+' · '+r.setup_id+' · '+r.rms_px.toFixed(3)+' px · '+r.solution_id.slice(-6);
        lensSelect.add(new Option(label,r.solution_id));
      }
      if(manualLens){
        const original=lensChoices.find(r=>r.solution_id===frozen?.intrinsics_source?.solution_id);
        if(original&&opticalKey(original)===opticalKey(scaraDraft()))selectLens(original);
        else lensNote.textContent=frozen?'保留当前会话内参快照。':'保留手动参数。';
        return;
      }
      const matches=lensChoices.filter(r=>r.setup_id===setup);
      const best=matches.find(r=>r.accepted)||matches[0];
      if(best)selectLens(best);
      else{
        lensNote.textContent=lensChoices.length?'本批次没有内参。请核对镜头后手动选择其他批次。':
          '没有匹配 '+camera+' · '+size.join(' × ')+' 的内参，请先标定或手动填写。';
        $('scara-json').open=true;
      }
    }).catch(e=>{if(epoch===lensEpoch){lensNote.textContent=e.message+'，可手动填写。';$('scara-json').open=true;}});
}
lensSelect.onchange=()=>selectLens(lensChoices.find(c=>c.solution_id===lensSelect.value));
$('setup-id').addEventListener('change',()=>syncIntrinsics());
for(const id of ['scara-z','scara-datum','scara-estimated'])$(id).oninput=()=>{
  try{
    const params=scaraDraft();
    params.board_z=$('scara-z').value===''?null:$('scara-z').valueAsNumber/1000;
    params.datum_source=$('scara-datum').value;
    params.estimated=$('scara-estimated').checked;
    $('scara-data').value=JSON.stringify(params,null,2);
  }catch{lensNote.textContent='请先修正下方 JSON 格式';}
};
$('scara-data').oninput=()=>{
  try{
    const params=scaraDraft();
    if(chosenLens&&opticalKey(params)!==opticalKey(chosenLens))selectLens(null);
    if(!chosenLens)manualLens=true;
    $('scara-z').value=Number.isFinite(params.board_z)?params.board_z*1000:'';
    $('scara-datum').value=params.datum_source||'';
    $('scara-estimated').checked=params.estimated!==false;
  }catch{manualLens=true;}
};
function scaraPayload(){
  if($('calibration-mode').value!=='scara_eye_in_hand')return {scara:null};
  const scara=scaraDraft();
  if(Object.hasOwn(scara,'camera_z_m'))throw Error('新会话请只使用标定板高度 board_z（m）');
  if(!Number.isFinite(scara.board_z)||!scara.datum_source?.trim())throw Error('请填写标定板在机器人基座系下的 Z 和高度来源');
  if(!chosenLens)return {scara};
  const {camera_id,source,session_id,solution_id}=chosenLens;
  if(camera_id!==$('camera').value||opticalKey(scara)!==opticalKey(chosenLens))throw Error('相机或内参已变化，请重新选择内参');
  return {scara,intrinsics_source:{source,session_id,solution_id}};
}
bind('create-session',async()=>{const value=await post('create',{robot_id:$('robot').value,camera_id:$('camera').value,calibration_mode:$('calibration-mode').value,...scaraPayload(),name:$('session-name').value,board_frame:$('board-frame').value,setup_id:$('setup-id').value,pattern:JSON.parse($('pattern').value)});notice('已创建会话：'+value.name);sampleTopology='';});
bind('select-session',async()=>{const value=await post('select',{id:$('sessions').value});if(value.robot_id)$('robot').value=value.robot_id;$('camera').value=value.camera_id;restorePattern(value);notice('已打开：'+value.name);sampleTopology='';});
bind('acquire',async()=>{if(!$('interlock').checked)throw Error('请先核对机械臂、工具和工作区');const value=await post('acquire',{robot_id:$('robot').value,interlock_confirmed:true});sessionKey=value.session_key;ownedRobot=$('robot').value;notice('已取得示教控制权；机器人使能需要独立操作');});
bind('stop',async()=>{stopPending=true;const stoppedKey=sessionKey;try{const result=await post('stop',controlBody());if(sessionKey===stoppedKey)sessionKey=ownedRobot=null;teachingPlan=null;$('automatic-confirmed').checked=false;notice(result.no_motion_owned?'本页没有执行中的运动。外部运动请在原控制器停止。':'已请求停止并退出示教，请核对反馈状态');}finally{stopPending=false;}});
bind('recover',async()=>{await post('recover',{robot_id:$('robot').value});notice('中断已解除；没有恢复任何运动');});
bind('enable',async()=>{await teach('enable');notice('使能请求已确认');});
bind('disable',async()=>{await teach('disable');notice('失能请求已确认');});
bind('freedrive-on',async()=>{await teach('freedrive',{enabled:true});notice('零力拖动请求已确认');});
bind('freedrive-off',async()=>{await teach('freedrive',{enabled:false});notice('已请求结束拖动并保持');});
bind('spacemouse',async()=>{await post('spacemouse',{...controlBody(),topic:$('joy-topic').value});notice('SpaceMouse 已连接示教会话：先松开，再按住左键操作');});
bind('capture',async()=>{if(!state?.selected||$('camera').value!==state.selected.camera_id)throw Error('当前预览相机与采集会话不同，请创建或打开对应会话');await post('capture',{split:$('split').value,camera_id:$('camera').value,session_id:state.selected.id});notice('正在检查静止状态并采集原图');});
bind('solve',async()=>{await post('solve');notice('正在通过 camera_calibration_toolkit 求解并生成报告');});
function vector(id){const values=$(id).value.split(',').map(v=>Number(v.trim()));if(values.length!==3||values.some(v=>!Number.isFinite(v))||!$(id).value.trim())throw Error('填写三个有限坐标值，以逗号分隔，单位 m');return values;}
bind('preview-replay',async()=>{replayPlan=null;const identity=state.selected?.id;const selected=[...document.querySelectorAll('#samples input:checked')].map(e=>e.value);const plan=await post('preview_replay',{workspace_min:vector('workspace-min'),workspace_max:vector('workspace-max'),sample_ids:selected});replayPlan={session:identity};$('replay-preview').textContent=JSON.stringify(plan,null,2);$('setup-confirmed').checked=false;notice('重采计划已生成。核对起点、路径、安装和控制权后再执行。');});
$('setup-confirmed').onchange=()=>renderTeaching(state);
bind('replay',async()=>{if(!$('setup-confirmed').checked)throw Error('请先核对重采计划与现场安装');await post('replay',{...controlBody(),setup_confirmed:true});notice('正在按记录位姿重采，新图像将保存在新会话中');});
// Keep the live preview independent of the saved, full-resolution session images.
const photoGrid=$('photo-grid');
let photoSession=null, photos=[], viewedPhoto=null, thumbnailLoads=0;
const pendingPhotos=new Set();
const thumbnails=new IntersectionObserver(entries=>{
  for(const {target,isIntersecting} of entries){
    if(isIntersecting&&target.isConnected)pendingPhotos.add(target);
    else pendingPhotos.delete(target);
  }
  loadThumbnails();
},{root:photoGrid,rootMargin:'80px'});

function loadThumbnails(){
  // Limit simultaneous PNG decoding. Only a small canvas remains for each viewed photo.
  while(thumbnailLoads<2&&pendingPhotos.size){
    const canvas=pendingPhotos.values().next().value;
    pendingPhotos.delete(canvas);
    thumbnails.unobserve(canvas);
    if(!canvas.isConnected)continue;
    thumbnailLoads++;
    const image=new Image();
    image.src=canvas.dataset.src;
    image.decode().then(()=>{
      if(!canvas.isConnected)return;
      const scale=Math.min(canvas.width/image.width,canvas.height/image.height);
      const w=image.width*scale,h=image.height*scale;
      canvas.getContext('2d').drawImage(image,(canvas.width-w)/2,(canvas.height-h)/2,w,h);
    }).catch(()=>{
      const ctx=canvas.getContext('2d');
      ctx.font='24px sans-serif';ctx.fillStyle='#ffb5ab';ctx.textAlign='center';
      ctx.fillText('图片不可用',canvas.width/2,canvas.height/2);
    }).finally(()=>{thumbnailLoads--;loadThumbnails();});
  }
}
function photoURL(sample){
  return '/calibration-reports/'+encodeURIComponent(photoSession)+'/'+encodeURIComponent(sample.image);
}
function photoLabel(sample){
  const split=sample.split==='validation'?'独立验证':'拟合';
  return split+' · '+sample.observation.count+' 个角点'+(sample.calibration_usable===false?' · 预检未通过':'');
}
function showPhoto(id){
  const index=photos.findIndex(s=>s.id===id),sample=photos[index];
  viewedPhoto=sample?.id||null;
  $('photo-actions').hidden=$('photo-view').hidden=!sample;
  $('gallery-meta').hidden=!!sample;
  photoGrid.hidden=!!sample||!photos.length;
  $('gallery-empty').hidden=photos.length>0;
  if(!sample){
    $('photo-large').removeAttribute('src');
    $('photo-original').removeAttribute('href');
    return;
  }
  $('photo-original').href=$('photo-large').src=photoURL(sample);
  $('photo-large').alt='采集图像 '+(index+1);
  $('photo-caption').textContent=(index+1)+' / '+photos.length+'　'+photoLabel(sample)+'　'+(sample.image_size||[]).join(' × ');
  $('photo-prev').disabled=index===0;
  $('photo-next').disabled=index===photos.length-1;
}
function renderPhotos(selected){
  const samples=selected?.samples||[];
  const sameSession=photoSession===selected?.id&&photos.every((p,i)=>p.id===samples[i]?.id);
  if(!sameSession){
    thumbnails.disconnect();pendingPhotos.clear();photoGrid.replaceChildren();
    viewedPhoto=null;
  }
  const start=sameSession?photos.length:0;
  photoSession=selected?.id;
  photos=samples;
  $('gallery-count').textContent=photos.length+' 张';
  $('gallery-hint').textContent=selected?'采集成功后，照片会自动出现在这里':'创建或打开采集会话后，在这里查看照片';
  $('gallery-meta').textContent=photos.length?'最新在前 · 点击放大':'';
  for(let i=start;i<photos.length;i++){
    const sample=photos[i],button=document.createElement('button');
    button.className='photo';button.type='button';
    button.title='查看第 '+(i+1)+' 张 · '+photoLabel(sample);
    button.onclick=()=>showPhoto(sample.id);
    const canvas=document.createElement('canvas');
    canvas.width=360;canvas.height=225;canvas.dataset.src=photoURL(sample);
    const number=document.createElement('b');
    number.textContent='#'+String(i+1).padStart(2,'0');
    const label=document.createElement('span');
    label.textContent=photoLabel(sample);
    if(sample.calibration_usable===false)label.className='amber';
    else if(sample.split==='validation')label.className='cyan';
    button.append(canvas,number,label);photoGrid.prepend(button);
    thumbnails.observe(canvas);
  }
  showPhoto(viewedPhoto);
  if(!sameSession||photoGrid.scrollTop<5)photoGrid.scrollTop=0;
}
$('photo-back').onclick=()=>showPhoto(null);
$('photo-prev').onclick=()=>showPhoto(photos[photos.findIndex(s=>s.id===viewedPhoto)-1]?.id);
$('photo-next').onclick=()=>showPhoto(photos[photos.findIndex(s=>s.id===viewedPhoto)+1]?.id);
function renderSamples(selected){const signature=JSON.stringify([selected?.id,selected?.samples.map(s=>s.id)]);if(signature===sampleTopology)return;sampleTopology=signature;renderPhotos(selected);const checked=new Set([...document.querySelectorAll('#samples input:checked')].map(e=>e.value));$('samples').replaceChildren();for(const sample of selected?.samples||[]){const row=document.createElement('tr');const check=document.createElement('input');check.type='checkbox';check.value=sample.id;check.checked=checked.size===0||checked.has(sample.id);const fields=[check,sample.id,sample.calibration_usable===false?'采集预检 · '+(rejectionNames[sample.rejection_reason]||sample.rejection_reason):sample.split==='fit'?'拟合':'独立验证',sample.end_to_base ? sample.after.tcp_pose.position.map(n=>n.toFixed(4)).join(' / ') : '固定相机 · 移动标定板',String(sample.observation.count)];for(const field of fields){const cell=document.createElement('td');if(field instanceof Node)cell.append(field);else cell.textContent=field;row.append(cell);}const cell=document.createElement('td'),link=document.createElement('a');link.href='/calibration-reports/'+selected.id+'/'+sample.image;link.target='_blank';link.rel='noopener';link.textContent='查看原图 ↗';cell.append(link);row.append(cell);$('samples').append(row);}}
function renderRobot(){const r=robot();if(!r){$('robot-status').classList.remove('error');$('robot-status').textContent='未发现机器人；固定相机内参可独立标定';for(const id of ['acquire','enable','disable','recover','spacemouse','freedrive-on','freedrive-off'])$(id).disabled=true;return;}const s=r.state;const key=JSON.stringify([r.id,r.info.joint_names]);if(key!==jointTopology){jointTopology=key;$('joints').replaceChildren();for(const [index,name]of (r.info.joint_names||[]).entries()){const line=document.createElement('div');line.className='joint';const label=document.createElement('strong');label.textContent=name;const value=document.createElement('span');value.id='joint-'+index;line.append(label,value);for(const direction of [-1,1]){const button=document.createElement('button');button.textContent=direction<0?'−':'+';button.className='quiet';button.onclick=async()=>{button.disabled=true;try{await teach('joint_step',{joint:index,delta:direction*.02});notice('关节示教请求已接受，等待实测到位');}catch(e){notice(e.message,true);}finally{button.disabled=false;}};line.append(button);}$('joints').append(line);}}
for(const [i,value]of (s?.positions||[]).entries())if($('joint-'+i))$('joint-'+i).textContent=value.toFixed(4)+(r.info.joint_types?.[i]==='prismatic'?' m':' rad');
const owns=!!sessionKey&&ownedRobot===r.id&&r.control?.active;const enabled=!!s?.enabled;const idle=s?.mode==='idle';$('acquire').disabled=!heartbeatReady||!!r.read_only||stopPending||owns||!!r.control?.stopping||!!s?.errors?.length;
for(const id of ['enable','disable'])$(id).disabled=!owns;
for(const button of document.querySelectorAll('#joints button'))button.disabled=!(owns&&enabled&&idle);
$('spacemouse').disabled=!(owns&&enabled&&idle&&(r.info.capabilities||[]).includes('servo_twist'));$('spacemouse-status').textContent=state.teleop?`${state.teleop.topic} · ${state.teleop.status} · ${state.teleop.active?'按住左键操作':'已结束'}`:'先松开左键，再按住左键移动；输入失效即停止速度指令。';
const free=(r.info.capabilities||[]).includes('freedrive');$('freedrive-on').disabled=!(owns&&enabled&&idle&&free);$('freedrive-off').disabled=!(owns&&free&&s?.mode==='freedrive');$('freedrive-note').textContent=free?'控制器声明支持零力拖动；采图前先结束拖动。':'该控制器未声明零力拖动能力，可使用关节示教或机器人原生控制台。';
$('capabilities').textContent=r.info.name?`${r.id} · ${r.info.name} · ${(r.info.joint_names||[]).length} 轴`:'等待控制器能力信息';
$('control-status').textContent=r.point_capture?'手动示教请用原控制器；自动采集请在「采集与标定」审核路径。':r.read_only?'只读接入：请在机器人原生控制台定位和停止':r.control?.fault?'中断：'+r.control.fault:owns?'本页持有示教控制权，离开页面或心跳失效将请求保持':s?.control_lease?.active?'控制权由 '+s.control_lease.owner+' 持有':'当前仅观察；无示教控制权';
$('robot-status').classList.toggle('error',!!(s?.stop_unconfirmed||s?.errors?.length));
$('robot-status').textContent=s?`${r.id} · ${enabled?'已使能':'未使能'} · ${s.mode}${s.stop_unconfirmed?' · 停止未确认':''} · TCP ${s.tcp_pose?.position.map(n=>n.toFixed(4)).join(', ')||'不可用'}${s.errors?.length?' · '+s.errors.join('；'):''}`:(r.error||'等待新鲜机器人状态');
$('native-dashboard').hidden=!r.dashboard_url;if(r.dashboard_url)$('native-dashboard').href=r.dashboard_url;
// A state response may predate acquisition; only the identity-checked heartbeat clears ownership.
}
const rejectionNames={board_not_visible:'未检测到标定板',insufficient_board_corners:'角点不足',board_motion:'标定板发生移动',unknown:'观测不合格'};
function renderReadiness(data){
  const samples=data.selected?.samples||[],usable=samples.filter(s=>s.calibration_usable!==false);
  const fit=usable.filter(s=>s.split==='fit').length,validation=usable.filter(s=>s.split==='validation').length;
  const readiness=data.calibration_readiness||{collected:samples.length,usable_fit:fit,usable_validation:validation,excluded:samples.length-usable.length,rejection_counts:{}};
  if(!data.calibration_readiness)for(const sample of samples.filter(s=>s.calibration_usable===false)){const reason=sample.rejection_reason||'unknown';readiness.rejection_counts[reason]=(readiness.rejection_counts[reason]||0)+1;}
  $('counts').textContent=`已保存 ${readiness.collected} 张 · 采集预检通过 ${readiness.usable_fit+readiness.usable_validation} 张 · 预检未通过 ${readiness.excluded} 张`;
  const reasons=Object.entries(readiness.rejection_counts).map(([reason,count])=>`${rejectionNames[reason]||reason} ${count} 张`).join('；');
  $('all-views-guide').hidden=!!data.selected?.scara;
  const message=!data.selected?'请先创建或打开采集会话。':data.selected.scara?`SCARA：${fit} 张拟合 / ${validation} 张独立验证。至少采集 3 个有效拟合姿态，需有平移和腕角变化。独立验证图不参与拟合。`:!samples.length?'尚无已采集图像，请先采图。':`使用全部 ${samples.length} 张原图重新检测角点并标定，不受计划数量或原用途划分限制。未检出角点的图像由标定程序过滤；本次不做独立验证。`;
  $('solve-readiness').textContent=message+(reasons?' 采集预检记录：'+reasons+'。原图全部保留并送入求解。':'');
  $('solve').disabled=!samples.length||(!!data.selected?.scara&&samples.filter(s=>s.split==='fit').length<3)||data.job?.status==='running'||!!$('solve').dataset.pending;
  $('solve').title=message;
}
function renderReports(data){const solution=data.solution;const signature=JSON.stringify([data.selected?.id,solution?.id,data.selected?.samples.length]);if(signature===sessionTopology)return;sessionTopology=signature;$('reports').replaceChildren();if(!solution){const p=document.createElement('p');p.className='muted';p.textContent='尚无标定结果。'+$('solve-readiness').textContent;$('reports').append(p);return;}const links=document.createElement('div');links.className='report-links';for(const [kind,value]of Object.entries(solution.reports)){const a=document.createElement('a');a.href=`/calibration-reports/${data.selected.id}/${solution.id}/${value.html}`;a.target='_blank';a.rel='noopener';a.textContent=(kind==='intrinsics'?'相机内参报告':'手眼标定报告')+' ↗';links.append(a);}$('reports').append(links);const p=document.createElement('p');p.className='muted';p.textContent=solution.use_all_views?`状态：${solution.status} · 提交 ${solution.fit_ids.length} 张 · 检出 ${solution.detected_fit_ids?.length||0} 张 · 未检出 ${solution.not_detected_ids?.length||0} 张 · 全部有效图用于拟合，未做独立验证 · 尚未进行物理精度验收`:`状态：${solution.status} · ${solution.fit_ids.length} 个拟合观测 / ${solution.validation_ids.length} 个独立验证观测 · ${solution.acquisition_summary?.excluded.length||0} 张原图不用于标定 · 尚未进行物理精度验收`;$('reports').append(p);}
async function refresh(){try{const response=await fetch('/api/calibration/state',{signal:AbortSignal.timeout(2000)});const data=await response.json();if(!response.ok)throw Error(data.error||'状态读取失败');state=data;
if(data.tcp_dashboard_port){
  const tcpUrl=new URL('/tcp-calibration',location.origin);
  tcpUrl.port=data.tcp_dashboard_port;
  $('tcp-link').href=tcpUrl.href;
  $('tcp-link').hidden=false;
}
if(data.job){const signature=data.job.id+data.job.status;if(signature!==lastJob&&data.job.status!=='running')notice((data.job.kind==='solve'?'标定':data.job.kind==='replay'?'重采':data.job.kind==='automatic'?'自动标定':'采集')+' · '+({succeeded:'已完成',cancelled:'已取消',failed:'失败'}[data.job.status]||data.job.status)+(data.job.error?'：'+calibrationError(data.job.error):''),data.job.status==='failed');lastJob=signature;}options('robot',data.robots.length?data.robots.map(r=>[r.id,r.id]):[['','无需机器人（仅内参）']]);options('camera',data.cameras.map(c=>[c.id,c.id]));
if(selectionSession!==data.selected?.id){
  selectionSession=data.selected?.id;
  restorePattern(data.selected);
  if(data.teaching?.waypoints.length)$('sample-count').value=data.teaching.waypoints.length;
  if(data.selected){$('camera').value=data.selected.camera_id;if(data.selected.robot_id)$('robot').value=data.selected.robot_id;$('calibration-mode').value=data.selected.calibration_mode;$('scara-input').hidden=!data.selected.scara;if(data.selected.scara)$('scara-data').value=JSON.stringify(data.selected.scara,null,2);$('robot').disabled=data.selected.calibration_mode==='intrinsic';}
  syncIntrinsics(data.selected?.scara?data.selected:null);
}
syncPreviewSession(data.selected?.id||null);
options('sessions',[['','选择会话'],...data.sessions.map(s=>[s.id,`${s.name} · ${s.robot_id||'固定相机'} / ${s.camera_id} · ${s.sample_count} 幅`])]);if(!patternInitialized){$('pattern').value=JSON.stringify(data.default_pattern,null,2);patternInitialized=true;}$('mode').textContent=data.mode==='sim'?'隔离仿真 · 非硬件验收':'硬件模式';$('selected-session').textContent=data.selected?`${data.selected.name} · ${data.selected.robot_id||'固定相机'} / ${data.selected.camera_id} · ${data.selected.calibration_mode}${data.selected.unfinished_jobs?.length?' · 有未完成历史任务，核对原始记录后再操作':''}`:'尚未选择会话';const samples=data.selected?.samples||[];renderReadiness(data);
$('job').textContent=data.job?`${data.job.kind} · ${data.job.status} · 已完成 ${data.job.progress} 个位姿${data.job.error?' · '+calibrationError(data.job.error):''}`:'无运行任务';renderSamples(data.selected);renderRobot();renderReports(data);renderTeaching(data);await ensureScene(data);scene?.update({...data,view_robot_id:robot()?.id});window.calibrationConsoleState={robots:data.robots.length,cameras:data.cameras.length,session:data.selected?.id,samples:samples.length,solution:data.solution?.id};}catch(e){notice('会话信息暂时不可用：'+e.message,true);}finally{setTimeout(refresh,1000);}}
const heartbeatWorker=new Worker(new URL('./calibration_heartbeat.js',import.meta.url));
heartbeatWorker.onmessage=({data})=>{
  if(data.ready){heartbeatReady=true;renderTeaching(state);return;}
  if(sessionKey!==data.session_key)return;
  window.calibrationHeartbeatState={ok:data.ok,timestamp:data.timestamp,error:data.error};
  if(!data.ok){
    sessionKey=ownedRobot=null;
    // A final lease heartbeat can cross the controller's successful release.
    // Keep the failure visible until this exact job confirms its terminal state.
    automaticMessage={text:'控制会话已中断：'+data.error,error:true,heartbeatJob:automaticJobId};
    renderTeaching(state);
    if(automaticMessage)notice(automaticMessage.text,true);
  }
};
heartbeatWorker.onerror=()=>{heartbeatReady=false;sessionKey=ownedRobot=null;automaticNotice('控制心跳服务不可用，已停止续期；请检查连接并重新加载页面。',true);};
function heartbeat(){heartbeatWorker.postMessage(controlBody());setTimeout(heartbeat,100);}
$('robot').onchange=()=>{if(sessionKey){$('robot').value=ownedRobot;notice('先退出当前示教控制权，再切换机械臂',true);}renderRobot();};
$('calibration-mode').onchange=()=>{$('scara-input').hidden=$('calibration-mode').value!=='scara_eye_in_hand';$('robot').disabled=$('calibration-mode').value==='intrinsic';syncIntrinsics();};
let previewKey='',previewURL=null,previewSession=null,previewCamera=null,previewStamp=0,previewEpoch=0;
function syncPreviewSession(identity,camera=$('camera').value){
  if(identity===previewSession&&camera===previewCamera)return;
  previewSession=identity;previewCamera=camera;previewEpoch++;previewKey='';previewStamp=0;
  $('board-image').hidden=true;$('board-image').removeAttribute('src');
  if(previewURL)URL.revokeObjectURL(previewURL);previewURL=null;
  updatePreviewStatus();
}
function previewIsFresh(){const age=Date.now()/1000-previewStamp;return !!previewURL&&age>=0&&age<.5;}
function updatePreviewStatus(){
  const hasImage=!!previewURL;
  const fresh=previewIsFresh();
  $('preview').classList.toggle('stale',hasImage&&!fresh);
  $('preview-status').hidden=fresh;
  if(!fresh)$('capture').disabled=true;
  $('preview-status').textContent=hasImage?'图像暂未更新 · 显示上次画面':'等待相机图像';
  window.calibrationPreviewState={session:previewSession,camera:previewCamera,timestamp:previewStamp,fresh,hasImage};
}
$('camera').onchange=()=>{
  liveState=null;syncPreviewSession(state?.selected?.id||null);syncIntrinsics();
  $('capture').disabled=true;$('detection-image').hidden=true;
  $('board-status').textContent='等待角点检测';
  $('camera-status').textContent=$('camera').value+' · 等待相机图像';renderTeaching(state);
};
// Expiration is independent of request completion: a stalled fetch cannot leave an old frame live.
setInterval(updatePreviewStatus,100);
async function refreshLive(){
  const started=performance.now();
  try{
    if(!state)return;
    const camera=$('camera').value;
    const epoch=previewEpoch;
    const endpoint=camera?'/api/calibration/cameras/'+encodeURIComponent(camera)+'/live':'/api/calibration/live';
    const response=await fetch(endpoint,{signal:AbortSignal.timeout(800)});
    const data=await response.json();if(!response.ok)throw Error(data.error||'实时反馈不可用');
    if(epoch!==previewEpoch||camera!==$('camera').value||(camera&&data.camera_id!==camera))return;
    liveState=data;
    if(!$('scara-input').hidden)syncIntrinsics();
    const incoming=new Map(data.robots.map(r=>[r.id,r]));
    state.robots=state.robots.map(r=>({...r,...(incoming.get(r.id)||{state:null})}));
    renderRobot();scene?.updateRealtime(state.robots,robot()?.id,data);
    const selected=state.selected,matched=!!selected&&selected.id===data.session_id&&selected.camera_id===camera;
    const fresh=data.image?.fresh;
    syncPreviewSession(selected?.id||null,camera);
    const detected=matched&&data.board?.timestamp&&Date.now()/1000-data.board.timestamp<.5;
    $('detection-image').hidden=!detected;
    $('board-status').textContent=detected?(data.board.found?`发现 ${data.board.count} 个角点`:'未发现标定板'):matched?'等待角点检测':'相机预览';
    $('camera-status').textContent=camera?`${camera} · 实时原图${matched?' · '+(data.board?.image_size?.join(' × ')||''):''}${matched&&data.board?.error?' · '+data.board.error:''}`:'等待已发现相机';
    const samplingRobot=state.robots.find(r=>r.id===selected?.robot_id);
    const busy=state.job?.status==='running',ready=matched&&fresh&&previewIsFresh();
    $('capture').disabled=!ready||busy||(selected?.calibration_mode!=='intrinsic'&&!samplingRobot?.capture_ready);
    $('capture').title=samplingRobot?.capture_reason||'';
    $('capture-status').textContent=!selected?'创建或打开采集会话':!matched?'当前预览相机与采集会话不同，请创建或打开对应会话':!ready?'等待新鲜相机图像':busy?'正在执行采集任务':samplingRobot?.capture_reason|| (samplingRobot?.state?.mode==='physical_teach_released'?'采样就绪：物理示教已松开，采样不会恢复运动控制':'采样就绪：采集时继续核对静止状态');
    window.calibrationLiveState={timestamp:Date.now(),session:data.session_id,camera:data.camera_id,imageSequence:data.image?.sequence,robotTimestamps:data.robots.map(r=>r.state?.timestamp)};
  }catch(e){
    liveState=null;$('capture').disabled=true;
    $('robot-status').textContent='等待新鲜机器人反馈';scene?.invalidate();
  }finally{setTimeout(refreshLive,Math.max(0,1000/30-(performance.now()-started)));}
}
async function refreshImage(){
  const started=performance.now();
  let candidateURL=null;
  try{
    const data=liveState,identity=state?.selected?.id||null,camera=$('camera').value;
    if(!camera||data?.camera_id!==camera||!data.image?.fresh)return;
    syncPreviewSession(identity,camera);
    const epoch=previewEpoch,key=JSON.stringify([identity,camera,data.image.sequence]);
    if(key===previewKey)return;
    const response=await fetch('/api/calibration/cameras/'+encodeURIComponent(camera)+'/preview.jpg',{signal:AbortSignal.timeout(800)});
    if(!response.ok)throw Error('图像暂未更新');
    const blob=await response.blob();
    candidateURL=URL.createObjectURL(blob);
    const candidate=new Image();candidate.src=candidateURL;await candidate.decode();
    // Do not touch the visible image until decoding, source identity and age all pass.
    if(epoch!==previewEpoch||(state?.selected?.id||null)!==identity||$('camera').value!==camera||liveState?.camera_id!==camera)return;
    if(Date.now()/1000-data.image.timestamp>=.5)return;
    const previous=previewURL;
    $('board-image').src=candidateURL;
    previewURL=candidateURL;candidateURL=null;
    previewKey=key;previewStamp=data.image.timestamp;$('board-image').hidden=false;
    updatePreviewStatus();
    if(previous)URL.revokeObjectURL(previous);
  }catch(e){
    // Keep the last successfully decoded frame. Its age, not a transient request error,
    // controls the stale indicator; acquisition and motion gates remain independent.
    updatePreviewStatus();
  }finally{
    if(candidateURL)URL.revokeObjectURL(candidateURL);
    setTimeout(refreshImage,Math.max(0,1000/30-(performance.now()-started)));
  }
}
refresh();refreshLive();refreshImage();heartbeat();

// Optional station shell: read the same view and liveness without exporting lease keys.
export function calibrationView(){
  return {
    scene, robot:robot(), cameras:state?.cameras||[], selected:state?.selected,
    busy:!!sessionKey||automaticStarting||state?.job?.status==='running'||
      state?.teaching?.status==='recording'||!!state?.robots.some(r=>r.control?.active||r.control?.stopping)
  };
}
