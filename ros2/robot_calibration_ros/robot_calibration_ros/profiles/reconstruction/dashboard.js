import {CalibrationScene} from '/calibration-assets/web/calibration_scene.js';
const $=id=>document.getElementById(id),api='/api/reconstruction/';
let state={},key=null,ownedRobot=null,plan=null,captureJob=null,scene=null,heartbeatReady=false;
let imageGeneration=0,imageSequence=null,imageUrl=null,selection=null,connected=false;
const worker=new Worker('/calibration-assets/web/calibration_heartbeat.js?api=reconstruction');
const notice=(message,error=false)=>{$('notice').textContent=message;$('notice').classList.toggle('error',error);};
worker.onmessage=({data})=>{if(data.ready)heartbeatReady=true;if(data.session_key===key&&data.ok===false){clearOwnership();notice('控制心跳已结束：'+data.error,true);}};
function clearOwnership(){key=null;ownedRobot=null;worker.postMessage({});}
function robotId(){return $('robot').value;}
function identity(){if(!state.selected)throw Error('请先创建或打开扫描会话');if(robotId()!==state.selected.robot_id||$('camera').value!==state.selected.camera_id)throw Error('当前设备与会话不同，请创建对应会话');return {session_id:state.selected.id,robot_id:robotId(),camera_id:$('camera').value};}
function control(){if(!key||ownedRobot!==robotId())throw Error('请先接管所选机械臂');return {robot_id:ownedRobot,session_key:key};}
function training(){return {steps:Number($('steps').value)};}
async function post(action,body={}){const response=await fetch(api+action,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({request_id:crypto.randomUUID(),...body}),signal:AbortSignal.timeout(12000)});const result=await response.json();if(!response.ok)throw Error(result.error||'请求失败');return result;}
function bind(id,action){$(id).onclick=async()=>{const button=$(id);button.disabled=true;try{await action();await refresh();}catch(e){notice(e.message,true);}finally{button.disabled=false;}};}
function options(id,values){const e=$(id),old=e.value,signature=JSON.stringify(values);if(e.dataset.signature===signature)return;e.dataset.signature=signature;e.replaceChildren(...values.map(([value,label])=>new Option(label,value)));if(values.some(([v])=>v===old))e.value=old;}
function source(){const value=JSON.parse($('sources').value||'null');if(!value)throw Error('请选择已有路径或图像来源');return value;}
async function acquire(){if(!$('confirmed').checked)throw Error('请检查工作区并勾选确认');if(!heartbeatReady)throw Error('等待心跳线程就绪');const selected=robotId();const result=await post('acquire',{robot_id:selected,interlock_confirmed:true});key=result.session_key;ownedRobot=selected;worker.postMessage(control());}
bind('create',async()=>{const selected=await post('create',{robot_id:robotId(),camera_id:$('camera').value,name:$('name').value});state.selected=selected;plan=null;notice('扫描会话已创建');});
bind('select',async()=>{if(!$('sessions').value)throw Error('请选择扫描会话');state.selected=await post('select',{id:$('sessions').value});plan=null;notice('会话已打开');});
bind('import-path',async()=>{const result=await post('import_teaching',{...identity(),...source()});plan=null;notice(`已导入 ${result.recorded_count} 个实测记录`);});
bind('import-images',async()=>{const result=await post('import_dataset',{...identity(),...source()});notice(`已导入并校验 ${result.imported} 张原图`);});
for(const name of ['record-start','record-stop','record-point','record-clear'])bind(name,async()=>{await post(name.replaceAll('-','_'),identity());plan=null;notice(name==='record-start'?'正在记录拖动轨迹':'记录已更新');});
bind('sample',async()=>{await post('sample_teaching',{...identity(),count:Number($('count').value)});plan=null;notice('采样点已生成');});
bind('plan',async()=>{plan=await post('plan_teaching',identity());const policy=plan.sampling_policy;$('plan-text').textContent=`${plan.waypoints.length} 个采样点，${policy.adjusted_points} 个点向限位内侧调整。\nTCP 范围 / m：${plan.workspace_min.map(x=>x.toFixed(3)).join(', ')} → ${plan.workspace_max.map(x=>x.toFixed(3)).join(', ')}\n采图使用静止时的实测关节位置。`;notice('执行计划已生成');});
bind('acquire',acquire);
bind('enable',async()=>{await post('teach',{...control(),operation:'enable'});notice('已请求使能');});
for(const enabled of [true,false])bind(enabled?'freedrive-on':'freedrive-off',async()=>{await post('teach',{...control(),operation:'freedrive',arguments:{enabled}});notice(enabled?'已请求拖动模式':'已结束拖动模式');});
bind('recover',async()=>{await post('recover',{robot_id:robotId()});clearOwnership();notice('已核对恢复状态；重新生成计划后执行');});
async function stop(){await post('stop',{robot_id:ownedRobot||robotId()});clearOwnership();notice('已请求停止；计算任务等待终态确认');}
bind('stop',stop);bind('release',stop);
bind('capture-run',async()=>{if(!plan||plan.source_session!==identity().session_id)throw Error('请先查看当前执行计划');if(!$('confirmed').checked)throw Error('请确认工作区和计划');if(!key)await acquire();await post('teach',{...control(),operation:'enable'});const job=await post('run_teaching',{...identity(),...control(),setup_confirmed:true,solve:true,training:training()});captureJob=job.id;plan=null;notice('正在按示教路径采图，随后自动重建');});
bind('capture-one',async()=>{await post('capture',{...identity(),split:'fit'});notice('正在等待静止并采集');});
bind('reconstruct',async()=>{await post('reconstruct',{...identity(),training:training()});notice('已启动重建计算');});
bind('refresh-compute',async()=>{await post('refresh_compute',identity());notice('正在查询原计算任务');});
$('robot').onchange=()=>{plan=null;};$('camera').onchange=()=>{imageGeneration++;imageSequence=null;plan=null;};
$('reset').onclick=()=>scene?.reset();
try{scene=new CalibrationScene($('scene-canvas'),$('scene'),message=>{$('scene-status').textContent=message;});}catch(e){$('scene-status').textContent=e.message;}
function render(){
 options('robot',(state.robots||[]).map(r=>[r.id,r.id]));options('camera',(state.cameras||[]).map(c=>[c.id,c.id]));
 options('sessions',[['','选择扫描会话'],...(state.sessions||[]).map(s=>[s.id,`${s.name} · ${s.sample_count} 张`])]);
 const candidates=(state.sources||[]).filter(s=>s.id!==state.selected?.id&&s.robot_id===robotId()&&s.camera_id===$('camera').value);
 options('sources',[['','选择来源'],...candidates.map(s=>[JSON.stringify({source_session:s.id,source_kind:s.source_kind}),`${s.source_kind==='calibration'?'标定':'扫描'} · ${s.name} · ${s.sample_count} 张`])]);
 if(selection!==state.selected?.id){selection=state.selected?.id;if(state.selected){$('robot').value=state.selected.robot_id;$('camera').value=state.selected.camera_id;imageGeneration++;imageSequence=null;}}
 $('mode').textContent=state.mode==='hardware'?'真机':'仿真';$('selected').textContent=state.selected?`${state.selected.name} · ${state.selected.id}`:'尚未选择会话';
 $('teaching-status').textContent=state.teaching?`${state.teaching.recorded_count} 个记录 / ${state.teaching.waypoints.length} 个采样点 · ${state.teaching.status}`:'尚无路径';
 const job=state.job,statusNames={running:'进行中',succeeded:'已完成',failed:'失败',cancelled:'已取消',queued:'排队中',submitting:'正在提交'},phaseNames={moving:'移动到采样点',holding:'保持实测位置',settling:'等待静止',capturing:'采集原图',solving:'提交计算',compute:'重建计算',completed:'完成',sfm:'恢复相机位姿',training:'Gaussian 训练',export:'准备训练数据'};$('job-status').textContent=job?`${statusNames[job.status]||job.status}${job.total?' · '+job.progress+'/'+job.total+' 个点':''} · ${phaseNames[job.phase]||job.phase||''}${job.error?' · '+job.error:''}`:'等待任务';
 $('sample-status').textContent=`已保存 ${state.selected?.sample_count||0} 张原图；图像与实测位姿保留在当前会话。`;
 if(captureJob===job?.id&&['solving','compute','completed'].includes(job.phase)&&key)clearOwnership();
 const result=state.compute,remote=result?.remote,measurement=remote?.result?.evaluation?.aggregate;
 $('compute-details').textContent=JSON.stringify({service:state.compute_url,job:result?.job_id,status:result?.status,phase:remote?.progress,evaluation:remote?.result?.evaluation,trajectory:remote?.result?.trajectory},null,2);
 $('result-status').textContent=result?`${statusNames[result.status]||result.status}${remote?.result?` · ${remote.result.gaussians.toLocaleString()} 个 Gaussian`:''}${measurement?` · 留出 PSNR ${measurement.psnr_db.toFixed(2)} dB / SSIM ${measurement.ssim.toFixed(3)}`:''} · 尺度与区域覆盖尚未验收`:'尚无重建结果。';
 $('model-link').hidden=!result?.model_url;if(result?.model_url)$('model-link').href=result.model_url;
 $('viewer').hidden=!result?.viewer_url;if(result?.viewer_url&&$('viewer').getAttribute('src')!==result.viewer_url)$('viewer').src=result.viewer_url;
 scene?.update({...state,view_robot_id:robotId()});
 const busy=job?.status==='running';for(const id of ['create','select','import-path','import-images','record-start','record-point','record-clear','sample','plan','capture-run','capture-one','reconstruct','refresh-compute'])$(id).disabled=busy;
 const passive=!!state.robots?.find(r=>r.id===robotId())?.read_only;
 for(const id of ['acquire','enable','recover','freedrive-on','freedrive-off','release'])$(id).disabled=passive&&!key;
 $('capture-run').disabled=busy||!plan||passive;
 if(passive)$('sample-status').textContent+=' 只读接入：在机器人原生控制台定位和停止，停稳后采集当前位置。';
}
async function refresh(){const response=await fetch(api+'state',{signal:AbortSignal.timeout(4000)});const value=await response.json();if(!response.ok)throw Error(value.error);state=value;window.reconstructionState=state;render();if(!connected){connected=true;notice(`已发现 ${state.robots.length} 台机械臂和 ${state.cameras.length} 台相机`);}}
async function stateLoop(){try{await refresh();}catch(e){notice(e.message,true);}setTimeout(stateLoop,1000);}
async function liveLoop(){const camera=$('camera').value,generation=imageGeneration;if(camera){try{const response=await fetch(api+`cameras/${encodeURIComponent(camera)}/live`,{signal:AbortSignal.timeout(1500)});const live=await response.json();if(!response.ok)throw Error(live.error);if(camera!==$('camera').value||generation!==imageGeneration){setTimeout(liveLoop,80);return;}
 const values=new Map(live.robots.map(r=>[r.id,r]));state.robots=(state.robots||[]).map(r=>({...r,...values.get(r.id)}));scene?.updateRealtime(state.robots,robotId(),live);
 const r=state.robots.find(r=>r.id===robotId());$('robot-status').textContent=r?.state?`${r.id} · ${r.state.mode} · ${r.state.enabled?'已使能':'未使能'}${r.control?.fault?' · '+r.control.fault:''}`:(r?.error||'等待机器人反馈');
 $('image-status').textContent=live.image?.fresh?'实时画面':'等待新鲜图像';
 const token=live.image&&camera+':'+live.image.sequence;if(live.image?.fresh&&token!==imageSequence){const image=await fetch(api+`cameras/${encodeURIComponent(camera)}/preview.jpg`,{signal:AbortSignal.timeout(1500)});if(image.ok){const blob=await image.blob();if(camera===$('camera').value&&generation===imageGeneration){const old=imageUrl;imageUrl=URL.createObjectURL(blob);$('image').src=imageUrl;imageSequence=token;if(old)URL.revokeObjectURL(old);}}}
 }catch(e){$('image-status').textContent='图像更新暂不可用';}}setTimeout(liveLoop,80);}
stateLoop();liveLoop();
