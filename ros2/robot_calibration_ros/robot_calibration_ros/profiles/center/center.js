import {bindPatternPicker,calibrationView} from '/calibration-assets/web/calibration.js';

const $ = id => document.getElementById(id);
const template = $('center-layout').content;
const rail = $('control-body');
const section = id => template.querySelector('#'+id);
const equipment = section('equipment');
for (const id of ['robot','camera','setup-id']) equipment.append($(id).closest('label'));
document.body.append($('pattern-picker'));
document.querySelector('.displays').append(section('task-data'));
section('optics-controls').append(...rail.querySelectorAll(':scope > .task'));
rail.append(template);
bindPatternPicker($('choose-plane-pattern'),$('plane-pattern'));
bindPatternPicker($('choose-locate-pattern'),$('locate-pattern'));
document.documentElement.classList.add('center');
$('task-session').querySelector('summary span').textContent='相机标定会话';
$('task-session').open=false;
$('session-link').textContent='会话与报告';
$('session-link').href='#library';
$('board-frame').closest('label').classList.add('full-row');
const tasks=[...rail.querySelectorAll('.module')];
const gallery=document.querySelector('.gallery');
const liveTipLabel=tag('div','','live-tip');
liveTipLabel.hidden=true;
$('scene').append(liveTipLabel);
const labels={optics:'相机内参 / 手眼',locate:'固定相机单图定位',tip:'TCP 对针记录',surface:'工作平面对应点',height:'基座高度复核',library:'会话与报告',catalog:'标定参数库'};
const types={camera:'相机标定',fixed_pose:'固定相机单图定位',intrinsic:'相机内参',eye_in_hand:'眼在手上',eye_to_hand:'眼在手外',scara_eye_in_hand:'SCARA 手眼',tcp:'TCP 对针',plane:'工作平面',height:'高度基准'};
const ids=()=>({robot_id:$('robot').value,camera_id:$('camera').value});
const units=v=>Number.isFinite(v)?(v*1000).toFixed(3):'—';
const xyz=v=>v?.map(units).join(' / ')||'—';
const value=id=>$(id).value.trim();
const metres=id=>value(id)===''?null:$(id).valueAsNumber/1000;
let active='optics',pending=false,sequence=0,records=[],tcp=null,plane=null,datum=null;
let frozen=null,points=[],picked=null,detected=false,planeImage=null;
function notify(text,bad=false){
  $('notice').classList.toggle('error',bad);
  $('notice').textContent=text;
}
async function api(path,body){
  const options=body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({...body,request_id:crypto.randomUUID()})};
  const response=await fetch('/api/'+path,options);
  const data=await response.json();
  if(!response.ok)throw Error(data.error||'请求失败');
  return data;
}
function post(kind,action,body={}){
  const current=kind==='tcp'?tcp:plane;
  return api(kind+'/'+action,{...ids(),session_id:current?.selected?.id,...body});
}
function action(id,fn){
  $(id).onclick=async()=>{
    if(pending)return;
    const button=$(id);
    pending=true;button.disabled=true;notify('正在处理…');
    try{const text=await fn();notify(text||'操作完成');}
    catch(e){notify(e.message,true);}
    finally{pending=false;button.disabled=false;await refresh();}
  };
}
function fill(id,choices,empty){
  const el=$(id),key=JSON.stringify(choices);
  if(key===el.dataset.list)return;
  const old=el.value;
  el.replaceChildren(...(empty?[new Option(empty,'')]:[]),...choices.map(([v,text])=>new Option(text,v)));
  if(choices.some(([v])=>v===old))el.value=old;
  el.dataset.list=key;
}
function tag(name,text,cls){
  const el=document.createElement(name);el.textContent=text;if(cls)el.className=cls;return el;
}
function link(text,url,download=false){
  const a=tag('a',text);a.href=url;a.rel='noopener';
  if(download)a.download='';else a.target='_blank';
  return a;
}
function operation(text,fn){
  const button=tag('button',text,'quiet');
  button.onclick=async()=>{
    if(pending)return;
    pending=true;
    try{await fn();}catch(e){notify(e.message,true);}
    finally{pending=false;await refresh();}
  };
  return button;
}
function table(headers,rows,empty){
  const list=$('record-list');
  if(!rows.length){list.replaceChildren(tag('p',empty,'blank'));return;}
  const t=document.createElement('table'),head=t.createTHead().insertRow();
  headers.forEach(h=>head.append(tag('th',h)));
  const body=t.createTBody();
  for(const items of rows){
    const row=body.insertRow();
    for(const item of items){
      const cell=row.insertCell();
      if(item instanceof Node)cell.append(item);
      else if(Array.isArray(item))cell.append(...item);
      else cell.textContent=item??'—';
    }
  }
  const binding=JSON.stringify([active,tcp?.selected?.id,plane?.selected?.id]);
  if(list.dataset.binding===binding&&list.firstElementChild?.isEqualNode(t))return;
  list.dataset.binding=binding;
  list.replaceChildren(t);
}
function metrics(items=[]){
  $('measurement').hidden=!items.length;
  $('measurement').replaceChildren(...items.map(([label,text])=>{
    const cell=document.createElement('div');cell.append(tag('small',label),tag('strong',text));return cell;
  }));
}
function exportRecord(kind,s){
  $('export-data').hidden=!s;
  if(s)$('export-data').href='/center-records/'+kind+'/'+s.id+'/record.json';
}
function changeTask(id){
  if(id!==active&&(pending||calibrationView().busy)){
    notify('请先结束当前操作、录制或示教控制，再切换任务。',true);
    $(active).open=true;$(id).open=false;return;
  }
  for(const el of tasks)el.open=el.id===id;
  if(active!==id){
    if(active==='catalog'||id==='catalog')resetCatalog();
    clearLocation();
    active=id;sequence++;notify('');metrics();$('data-caption').textContent='';
    $('record-list').replaceChildren();$('export-data').hidden=true;
    gallery.hidden=id!=='optics';$('task-data').hidden=!gallery.hidden;
    $('plane-board').hidden=id!=='surface';$('data-title').textContent=labels[id];
    $('robot').disabled=id==='optics'&&$('calibration-mode').value==='intrinsic';
    $('stop').hidden=id!=='optics'&&!calibrationView().busy;
    rail.scrollTop=0;
    $('task-data').classList.toggle('is-plane',id==='surface');
    history.replaceState(null,'','#'+id);
  }
  refresh();
}
for(const task of tasks)task.ontoggle=()=>{if(task.open)changeTask(task.id);};
$('collapse').onclick=()=>{for(const el of rail.querySelectorAll(':scope > details'))el.open=false;};
$('session-link').onclick=e=>{e.preventDefault();changeTask('library');};
function resetIdentity(){
  restoreLocation=false; // An explicit device choice takes precedence over the last view.
  if(active==='catalog')resetCatalog();
  clearLocation();
  for(const k of ['tip-aligned','tip-confirm','tip-accept','plane-fixed','plane-aligned','height-confirm'])$(k).checked=false;
  datum=null;resetPlane();$('tip-z').value=$('tip-source').value=$('flange-height').value=$('plane-lens').value='';refresh();
}
for(const key of ['robot','camera','setup-id'])$(key).addEventListener('change',resetIdentity);

const tipBound=()=>!!tcp?.connection.robot_id&&tcp.connection.robot_id===ids().robot_id;
const surfaceBound=()=>!!plane?.connection.camera_id&&plane.connection.robot_id===ids().robot_id&&plane.connection.camera_id===ids().camera_id;
const yaw=m=>(Math.atan2(m[1][0],m[0][0])*180/Math.PI).toFixed(1);
const activeTip=()=>tipBound()&&tcp.selected?.setup_id===value('setup-id');
const activePlane=()=>surfaceBound()&&plane.selected?.setup_id===value('setup-id');
function gate(id,ok){$(id).disabled=pending||!ok;}
function requireBound(current){
  if(!current)throw Error('设备或安装批次已改变，请重新连接或打开会话');
}
function renderTcp(){
  const connected=tipBound(),s=activeTip()?tcp.selected:null,sol=s&&tcp.solution;
  const v=tcp.view, m=connected&&v.flange_to_base;
  const scara=connected?v.scara:tcp.robots.find(r=>r.id===ids().robot_id)?.scara;
  const stable=m&&!v.stationary_error&&!tcp.error;
  const summary=m?'法兰 Z '+units(m[2][3])+' mm'+(scara?' · 总腕角 '+yaw(m)+'°':'')+' · '+(v.stationary_error||'可采样'):
    connected?(tcp.error||'等待实测反馈'):'请先连接所选机器人';
  $('tip-device').textContent=connected?tcp.connection.robot_id:'未连接';
  $('tip-pose').textContent=$('height-pose').textContent=summary;
  $('tip-scara').hidden=!scara;$('tip-spatial').hidden=!!scara;
  $('tip-work').hidden=!s;
  $('tip-connect').disabled=pending||!ids().robot_id;
  $('height-connect').disabled=pending||!ids().robot_id;
  $('tip-session').textContent=s?s.name+' · '+s.tool_id+' / '+s.setup_id+(s.scara?' · 针尖 Z '+units(s.scara.reference_z_m)+' mm':''):
    connected&&tcp.selected?'安装批次与会话不同，请核对后重新打开':'请新建或打开对针会话';
  const samples=s?.samples||[],fit=samples.filter(p=>!p.excluded&&p.role==='fit');
  const valid=samples.filter(p=>!p.excluded&&p.role==='validation'&&p.solution_id===sol?.id);
  $('tip-count').textContent=connected?(scara?'SCARA':'多轴')+' · '+fit.length+' 点':'未连接';
  fill('tip-history',tcp.sessions.filter(r=>r.robot_id===ids().robot_id).map(r=>[r.id,r.name+' · '+r.setup_id]),'选择对针记录');
  gate('tip-create',connected&&m&&value('tip-tool')&&$('tip-confirm').checked&&
    (!scara||(Number.isFinite(metres('tip-z'))&&value('tip-source'))));
  gate('tip-open',value('tip-history')&&$('tip-confirm').checked);
  gate('tip-fit',s&&stable&&$('tip-aligned').checked);
  gate('tip-check',s&&stable&&sol&&$('tip-aligned').checked);
  gate('tip-solve',s&&fit.length>=(scara?3:4));gate('tip-validate',sol&&valid.length>=3);
  $('tip-save-panel').hidden=!sol;gate('tip-save',sol&&value('tip-key')&&$('tip-accept').checked);
  gate('height-save',scara&&stable&&Number.isFinite(metres('flange-height'))&&value('height-source')&&$('height-confirm').checked);
  if(active!=='tip')return;
  exportRecord('tcp',s);
  $('data-caption').textContent=fit.length+' 拟合 / '+valid.length+' 当前解验证';
  metrics(sol?[
    ['相对法兰 XYZ / mm',xyz(sol.tcp_position_in_flange_m)],
    ['拟合 RMS / 最大 · mm',units(sol.rms_m)+' / '+units(sol.max_m)],
    ['独立验证 RMS / 最大 · mm',s.validation?units(s.validation.rms_m)+' / '+units(s.validation.max_m):'待验证']
  ]:[]);
  const errs=new Map();
  for(const result of [sol,s?.validation])if(result)result.sample_ids.forEach((id,i)=>errs.set(id,result.errors_m[i]));
  table(['编号','用途','法兰 XYZ / mm','R / °','误差 / mm','操作'],samples.map((p,i)=>[
    i+1,p.excluded?'已排除':p.role==='fit'?'拟合':p.solution_id===sol?.id?'验证':'旧验证',
    xyz(p.flange_to_base.slice(0,3).map(row=>row[3])),yaw(p.flange_to_base),units(errs.get(p.id)),
    p.excluded?p.exclusion_reason:operation('排除',async()=>{
      const reason=prompt('排除原因（原始记录保留）');
      if(reason)await post('tcp','exclude',{session_id:s.id,sample_id:p.id,reason});
    })
  ]),'连接机器人并创建对针会话后，实测姿态和逐点误差会显示在这里。');
}
for(const id of ['tip-connect','height-connect'])action(id,async()=>{
  await post('tcp','connect');$('tip-aligned').checked=false;return '已连接机器人，只读反馈';
});
action('tip-create',async()=>{
  requireBound(tipBound());
  await post('tcp','create',{name:value('tip-name'),tool_id:value('tip-tool'),setup_id:value('setup-id'),setup_confirmed:$('tip-confirm').checked,
    scara:tcp.view.scara?{reference_z_m:metres('tip-z'),height_source:value('tip-source')}:null});
  $('tip-confirm').checked=$('tip-aligned').checked=false;return '已创建对针会话';
});
action('tip-open',async()=>{
  const s=await post('tcp','select',{id:value('tip-history'),setup_confirmed:$('tip-confirm').checked});
  $('setup-id').value=s.setup_id;$('tip-tool').value=s.tool_id;$('tip-name').value=s.name;
  $('tip-confirm').checked=$('tip-aligned').checked=false;return '已打开对针会话';
});
for(const [id,role] of [['tip-fit','fit'],['tip-check','validation']])action(id,async()=>{
  requireBound(activeTip());
  const confirmed=$('tip-aligned').checked;$('tip-aligned').checked=false;
  await post('tcp','capture',{role,alignment_confirmed:confirmed,note:value('tip-note')});
  $('tip-note').value='';return '已保存对针姿态';
});
for(const op of ['solve','validate'])action('tip-'+op,async()=>{
  requireBound(activeTip());await post('tcp',op);return op==='solve'?'已求解候选，另取 3 个新姿态独立验证':'已计算独立验证误差';
});
action('tip-save',async()=>{
  requireBound(activeTip());
  await post('tcp','registry_save',{name:value('tip-key'),accepted:$('tip-accept').checked,default:false,
    orientation:tcp.solution.candidate_tool.orientation,revision:tcp.station_tcp.revision});
  $('tip-accept').checked=false;return '已保存到工位，未切换当前工具';
});

const canvas=$('plane-canvas'), ctx=canvas.getContext('2d');
let imageEpoch=0;
function resetPlane(){
  imageEpoch++;frozen=planeImage=picked=null;points=[];detected=false;
  ctx.clearRect(0,0,canvas.width,canvas.height);
  $('plane-image-title').textContent='等待冻结图像';
  $('plane-pixel').textContent=$('plane-position').textContent='';
  $('plane-project').checked=$('plane-aligned').checked=false;
}
async function displayPlane(url,title){
  const token=++imageEpoch,img=new Image();img.src=url;await img.decode();
  if(token!==imageEpoch)return;
  planeImage=img;canvas.width=img.naturalWidth;canvas.height=img.naturalHeight;
  $('plane-image-title').textContent=title;
  drawPlane();
}
function drawPlane(){
  if(!planeImage)return;
  ctx.drawImage(planeImage,0,0);
  const scale=canvas.width/650;
  ctx.lineWidth=2*scale;ctx.font='bold '+13*scale+'px sans-serif';
  for(const point of [...points,...(picked?[{pixel:picked,id:'+'}]:[])]){
    const [x,y]=point.pixel;ctx.strokeStyle=point.id===value('plane-anchor')||point.pixel===picked?'#ffad58':'#31eed6';
    ctx.beginPath();ctx.arc(x,y,5*scale,0,2*Math.PI);ctx.stroke();
    ctx.fillStyle='#0a1927';ctx.fillText(point.id,x+8*scale,y+scale);
    ctx.fillStyle=ctx.strokeStyle;ctx.fillText(point.id,x+8*scale,y);
  }
  $('plane-pixel').textContent=picked?'像素 '+picked.map(n=>n.toFixed(1)).join(', '):points.length+' 个固定点';
}
function renderPlane(){
  const connected=surfaceBound(),s=activePlane()?plane.selected:null,sol=s&&plane.solution;
  const fixed=s?.correspondence_mode==='fixed_points', reference=s?.reference;
  const rows=s?.samples||[],fits=rows.filter(r=>r.enabled&&r.role==='fit');
  const count=fixed?new Set(fits.map(r=>r.anchor_id)).size:fits.length;
  const checks=rows.filter(r=>r.enabled&&r.role==='validation'&&r.solution_id===sol?.id);
  $('plane-count').textContent=s?count+' 拟合 / '+checks.length+' 验证':'固定相机';
  $('plane-device').textContent=connected?(plane.error||plane.connection.camera_id+' · '+plane.connection.robot_id):'请连接固定相机与机器人';
  $('plane-session').textContent=s?s.name+' · '+s.image_size.join(' × ')+' · '+(s.pose_initialized?'Z '+units(s.plane_z_m)+' mm':'高度待首个对点确定'):connected&&plane.selected?'安装批次不一致，请核对后重新打开会话':'尚未选择平面会话';
  fill('plane-history',plane.sessions.filter(v=>v.camera_id===ids().camera_id&&v.robot_id===ids().robot_id).map(v=>[v.id,v.name+' · '+v.setup_id]),'选择平面记录');
  $('plane-work').hidden=!s;
  gate('plane-connect',ids().robot_id&&ids().camera_id);
  $('plane-reference').hidden=!fixed||!!reference;
  $('choose-plane-pattern').closest('.pattern-section').hidden=value('anchor-type')==='manual';
  $('anchor-field').hidden=!reference;
  $('plane-freeze').textContent=fixed&&!reference?'拍摄无遮挡底图':fixed?'查看底图':'冻结图像与位姿';
  $('plane-clear').hidden=!!reference;
  gate('plane-create',connected&&!plane.error&&$('plane-fixed').checked);
  gate('plane-open',value('plane-history'));
  gate('plane-detect',frozen&&$('anchor-type').value!=='manual');
  gate('plane-save',frozen&&points.length>=5);
  gate('plane-capture',s&&!plane.error&&$('plane-aligned').checked&&(fixed?reference&&value('plane-anchor'):frozen&&picked));
  gate('plane-solve',count>=4);gate('plane-validate',checks.length);gate('plane-activate',sol?.validation?.passed&&!s?.active_solution);
  gate('plane-project',sol&&planeImage);
  $('data-caption').textContent=s?(s.active_solution?'已启用坐标查询':'未启用'):'暂无会话';
  exportRecord('plane',s);
  metrics(sol?[['拟合 RMS / mm',units(sol.fit_rmse_m)],['最大误差 / mm',units(sol.fit_max_error_m)],['独立验证',sol.validation?(sol.validation.passed?'通过':'未通过')+' · '+units(sol.validation.max_error_m)+' mm':'待验证']]:[]);
  table(['点','用途','像素 XY','基座 XY / mm','原图','操作'],rows.map((r,i)=>[r.anchor_id||i+1,r.enabled?r.role==='fit'?'拟合':'验证':'已排除',r.pixel.map(x=>x.toFixed(1)).join(' / '),r.xy_m.map(units).join(' / '),link('查看','/plane-records/'+s.id+'/'+r.image),
    r.enabled?operation('排除',()=>post('plane','exclude',{session_id:s.id,sample_id:r.id})):'—'
  ]),'固定相机连接后，创建会话并拍摄底图或冻结对应点。');
}
async function referenceImage(s){
  resetPlane();points=s.reference.anchors;
  fill('plane-anchor',points.map(a=>[a.id,a.id]));
  await displayPlane('/plane-records/'+s.id+'/'+s.reference.image,'固定点底图 · 非实时');
}
action('plane-connect',async()=>{await post('plane','connect');resetPlane();return '已连接，请核对固定安装';});
action('plane-open',async()=>{
  const s=await post('plane','select',{id:value('plane-history')});
  $('setup-id').value=s.setup_id;resetPlane();if(s.reference)await referenceImage(s);
  return '已打开工作平面';
});
action('plane-create',async()=>{
  requireBound(surfaceBound());
  await post('plane','create',{name:value('plane-name'),setup_id:value('setup-id'),fixed_camera_confirmed:$('plane-fixed').checked,
    correspondence_mode:value('plane-type'),plane_z_m:metres('plane-z'),max_error_m:metres('plane-limit'),
    lens:value('plane-lens')?JSON.parse(value('plane-lens')):null});
  resetPlane();$('plane-fixed').checked=false;$('plane-role').value='fit';return '已创建工作平面';
});
action('plane-freeze',async()=>{
  requireBound(activePlane());
  if(plane.selected.reference){await referenceImage(plane.selected);return '已显示固定点底图';}
  resetPlane();const snap=await post('plane','snapshot');
  await displayPlane(snap.image_raw_url,'冻结原图 · 非实时');frozen=snap;
  return '已冻结原图与实测位姿';
});
action('plane-clear',async()=>{picked=null;points=[];detected=false;drawPlane();return '已清除待保存点';});
action('plane-detect',async()=>{
  const pattern=value('plane-pattern'),kind=value('anchor-type');
  const result=await post('plane','detect_reference',{snapshot_id:frozen.id,kind,pattern:JSON.parse(pattern)});
  if(pattern!==value('plane-pattern')||kind!==value('anchor-type'))throw Error('标定板参数已更改，请重新识别');
  points=result.anchors;detected=true;drawPlane();return '识别到 '+points.length+' 个固定点';
});
for(const id of ['anchor-type','plane-pattern'])$(id).addEventListener('input',()=>{
  if(detected){points=[];detected=false;drawPlane();}
});
action('plane-save',async()=>{
  await post('plane','set_reference',{snapshot_id:frozen.id,anchors:points,use_detection:detected,fixed_confirmed:true});
  frozen=null;fill('plane-anchor',points.map(a=>[a.id,a.id]));$('plane-image-title').textContent='固定点底图 · 非实时';drawPlane();return '底图已保存';
});
$('plane-anchor').onchange=drawPlane;
canvas.onclick=async event=>{
  if(!planeImage||!activePlane()||pending)return;
  const box=canvas.getBoundingClientRect(),xy=[(event.clientX-box.left)*canvas.width/box.width,(event.clientY-box.top)*canvas.height/box.height];
  if($('plane-project').checked){
    try{
      const result=await post('plane','project',{pixel:xy,preview:true});
      $('plane-position').textContent=(result.active?'已启用':'候选')+' XY / mm：'+result.position_m.slice(0,2).map(units).join(', ');
    }catch(e){$('plane-position').textContent=e.message;}
    return;
  }
  if(plane.selected.reference){
    const near=points.find(p=>Math.hypot(xy[0]-p.pixel[0],xy[1]-p.pixel[1])<15*canvas.width/box.width);
    if(near)$('plane-anchor').value=near.id;
  }else if(plane.selected.correspondence_mode==='free')picked=xy;
  else{if(detected)points=[];detected=false;points.push({id:'P'+(points.length+1),pixel:xy});}
  $('plane-aligned').checked=false;drawPlane();renderPlane();
};
action('plane-capture',async()=>{
  requireBound(activePlane());
  const fixed=!!plane.selected.reference;
  const body={role:value('plane-role'),alignment_confirmed:$('plane-aligned').checked};
  $('plane-aligned').checked=false;
  if(fixed){
    body.anchor_id=value('plane-anchor');body.reference_unchanged_confirmed=true;
    body.snapshot_id=(await post('plane','snapshot')).id;
  }else{body.pixel=picked;body.snapshot_id=frozen.id;}
  await post('plane','capture',body);
  if(!fixed)resetPlane();
  return '已保存实测对应点';
});
for(const name of ['solve','validate','activate'])action('plane-'+name,async()=>{
  requireBound(activePlane());
  const result=await post('plane',name);
  if(name==='solve')$('plane-role').value='validation';
  return name==='solve'?'映射已求解，请采集新位置验证':name==='activate'?'已启用坐标查询':result.passed?'验证通过':'未通过验证，请检查误差';
});

function conversion(){
  const reading=metres('target-height'), valid=datum&&datum.robot===ids().robot_id&&datum.setup===value('setup-id');
  const z=valid&&Number.isFinite(reading)?reading*1000-datum.height:null;
  $('converted').textContent=!valid?'请选择基准记录':z===null?'当前基座零面离台面 '+datum.height.toFixed(3)+' mm':
    '相对基座 Z：'+z.toFixed(3)+' mm  /  '+(z/1000).toFixed(6)+' m';
  gate('apply-height',z!==null);
  gate('apply-board-height',z!==null);
  return z;
}
$('target-height').oninput=conversion;
$('apply-board-height').onclick=()=>{
  const z=conversion();
  if(z===null||pending||calibrationView().busy)return;
  changeTask('optics');
  $('task-session').open=true;
  $('calibration-mode').value='scara_eye_in_hand';
  $('calibration-mode').dispatchEvent(new Event('change'));
  $('scara-z').value=Number(z.toPrecision(14));
  $('scara-datum').value=datum.name+' · '+datum.id+' · 图案面 '+value('target-height')+' mm';
  $('scara-estimated').checked=true;
  $('scara-z').dispatchEvent(new Event('input',{bubbles:true}));
  $('scara-z').scrollIntoView({block:'center'});
  notify('已填入标定板 Z，请核对高度来源和估计标记后新建会话');
};
$('apply-height').onclick=()=>{
  const z=conversion();if(z===null)return;
  $('tip-z').value=z.toFixed(4);
  $('tip-source').value=datum.name+' · '+datum.id;
  $('tip-confirm').checked=false;changeTask('tip');
  notify('已填入针尖高度，请核对工作点与基准');
};
action('height-save',async()=>{
  requireBound(tipBound());
  const feedback=tcp.robot_state;
  const result=await api('center/height',{robot_id:ids().robot_id,setup_id:value('setup-id'),source:value('height-source'),
    flange_height_mm:$('flange-height').valueAsNumber,confirmed:$('height-confirm').checked,instance_id:feedback.instance_id,frames:feedback.frames});
  datum={id:result.id,name:result.name,robot:result.robot_id,setup:result.setup_id,height:result.base_height_mm};
  $('height-confirm').checked=false;$('flange-height').value='';
  return '基准记录已保存；仅用于高度换算';
});
function renderHeight(){
  const items=records.filter(r=>r.source==='height'&&r.robot===ids().robot_id&&r.setup===value('setup-id'));
  const mean=items.reduce((sum,r)=>sum+r.height,0)/items.length;
  const spread=Math.sqrt(items.reduce((sum,r)=>sum+(r.height-mean)**2,0)/items.length);
  $('data-caption').textContent='当前机器人 · '+value('setup-id');
  metrics(items.length?[['测量次数',items.length],['零面平均高度 / mm',mean.toFixed(3)],['重复性 RMS / mm',items.length>1?spread.toFixed(3):'待复测']]:[]);
  table(['测量来源','记录时间','零面高度 / mm','操作'],items.map(r=>[r.name,new Date(r.created*1000).toLocaleString('zh-CN',{hour12:false}),r.height.toFixed(3),
    operation(datum?.id===r.id?'已选中':'选作基准',()=>{datum=r;conversion();})]),'尚未测量。先连接 SCARA，测量当前法兰基准端面离台面的高度。');
  conversion();
}
let locOptions=null,locResult=null,locKey='',locModel=null;
let restoreLocation=true,sceneLocation=null,sceneKey='';
const locationKey=()=>JSON.stringify([ids(),value('setup-id')]);
const locationSource=({source,session_id,solution_id})=>({source,session_id,solution_id});
function locationScope(){
  const device=calibrationView().cameras[0]?.descriptor;
  return device?.station_id&&device.mode?'location:'+device.station_id+':'+device.mode:'';
}
function lastLocation(){
  try{return JSON.parse(sessionStorage.getItem(locationScope())||'null');}catch{return null;}
}
function rememberLocation(id){
  if(!locationScope())return;
  try{sessionStorage.setItem(locationScope(),JSON.stringify({...ids(),setup_id:value('setup-id'),id}));}catch{}
}
function matchesLocation(row){
  return row.source==='location'&&row.setup===value('setup-id')&&(!row.robot||row.robot===ids().robot_id);
}
async function readLocation(row){
  const response=await fetch('/center-records/location/'+encodeURIComponent(row.id)+'/record.json');
  if(!response.ok)throw Error('无法读取定位记录，请刷新来源');
  const record=await response.json(),s=record.session,r=record.solution;
  if(s.id!==row.id||s.camera_id!==row.camera||s.setup_id!==row.setup||s.robot_id!==row.robot||
     r.camera_id!==s.camera_id||r.setup_id!==s.setup_id||s.calibration_mode!=='fixed_pose'||
     s.acquisition_mode!==calibrationView().cameras[0]?.descriptor?.mode)
    throw Error('定位记录与设备、批次或模式不一致');
  return record;
}
function fillLocationHistory(){
  const choices=locOptions.records.map(r=>[r.id,new Date(r.created*1000).toLocaleString('zh-CN',{hour12:false})+
    (r.robot?' · 基座 + 标定板':' · 仅标定板')]);
  fill('locate-history',choices,choices.length?'选择历史定位':'暂无定位记录');
}
async function openLocation(row,token){
  const key=locKey;
  const record=await readLocation(row);
  if(token!==sequence||active!=='locate'||key!==locationKey()||!locOptions)return;
  const {session:s,solution:r}=record;
  const find=(items,ref)=>ref?items.findIndex(v=>v.source===ref.source&&v.session_id===ref.session_id&&v.solution_id===ref.solution_id):-1;
  const lens=find(locOptions.lenses,r.intrinsics),board=find(locOptions.boards,r.board_reference);
  if(lens>=0)$('locate-lens').value=String(lens);
  $('locate-board').value=board>=0?String(board):'custom';
  if(board<0)$('locate-pattern').value=JSON.stringify(s.pattern,null,2);
  $('locate-confirm').checked=false;
  displayLocation(record);
}
function clearLocation(keepSources=false){
  if(!keepSources){locOptions=null;locKey='';}
  locResult=null;
  if(locModel)locModel.visible=false;
  $('locate-confirm').checked=false;
  $('locate-history').value='';$('locate-view').textContent='';
  $('locate-count').textContent='一张原图';
  if(active==='locate'){
    $('record-list').replaceChildren();metrics();exportRecord('location',null);
    $('data-caption').textContent='';
    $('locate-capture').disabled=true;
  }
}
async function loadLocation(token){
  if(!locationScope()||!ids().camera_id){clearLocation();return;}
  let index=null;
  if(restoreLocation){
    index=await api('center/records');
    if(token!==sequence||active!=='locate')return;
    restoreLocation=false;
    const last=lastLocation(),view=calibrationView();
    const available=id=>view.cameras.some(c=>c.id===id);
    const rows=index.filter(r=>matchesLocation(r)&&available(r.camera));
    const sameRobot=last&&Array.from($('robot').options).some(o=>o.value===last.robot_id);
    if(!view.busy&&sameRobot&&available(last.camera_id)){
      $('robot').value=last.robot_id;$('camera').value=last.camera_id;$('setup-id').value=last.setup_id;
    }else if(!view.busy&&rows.length&&!rows.some(r=>r.camera===ids().camera_id)){
      $('camera').value=rows[0].camera;
    }
  }
  const key=locationKey(),{camera_id,robot_id}=ids(),setup=value('setup-id');
  if(key!==locKey)clearLocation();
  if(!camera_id||!setup)return;
  if(!locOptions){
    const [data,all]=await Promise.all([api('center/location/'+encodeURIComponent(camera_id)),index||api('center/records')]);
    if(token!==sequence||active!=='locate'||key!==locationKey())return;
    locOptions={
      lenses:data.lenses.filter(l=>l.setup_id===setup),
      boards:data.boards.filter(b=>b.robot_id===robot_id&&b.setup_id===setup),
      records:all.filter(r=>matchesLocation(r)&&r.camera===camera_id)
    };
    locKey=key;
    if(!$('locate-pattern').value)$('locate-pattern').value=$('pattern').value;
    fill('locate-lens',locOptions.lenses.map((l,i)=>[String(i),l.name+' · '+l.rms_px.toFixed(3)+' px'+(l.accepted?'':' · 候选')]),locOptions.lenses.length?'':'本批次无匹配内参');
    fill('locate-board',[...locOptions.boards.map((b,i)=>[String(i),b.board_frame+' · '+b.camera_id+' · '+new Date(b.created_unix*1000).toLocaleString('zh-CN',{hour12:false})]),['custom','自选标定板（仅板坐标系）']]);
    $('locate-board').selectedIndex=0;$('locate-lens').selectedIndex=0;
    fillLocationHistory();
    const last=lastLocation();
    const row=locOptions.records.find(r=>r.id===last?.id)||locOptions.records[0];
    if(row)await openLocation(row,token);
    else rememberLocation(null);
    if(token!==sequence||active!=='locate'||key!==locationKey())return;
  }
  const lens=locOptions.lenses[value('locate-lens')],board=locOptions.boards[value('locate-board')];
  $('locate-source').textContent=camera_id+' · '+setup+(lens?' · '+lens.image_size.join(' × ')+' · 请核对镜头与焦距':' · 请先标定该相机的内参');
  $('locate-base').hidden=!board;$('locate-custom').hidden=!!board;
  $('locate-note').textContent=(board?board.pattern_id+' · '+(board.accepted?'已验收':'候选')+'手眼结果。':'')+
    ($('locate-confirm').checked&&board?'新拍图像同时计算相机相对机器人基座的位姿。':'新拍图像只计算相机相对标定板的位姿。');
  gate('locate-capture',lens&&calibrationView().cameras.some(c=>c.id===camera_id)&&!calibrationView().busy);
  if(!locResult&&!$('record-list').firstChild)$('record-list').append(tag('p','拍摄后显示角点图、相机光心位置和位姿矩阵。','blank'));
}
function displayLocation(record){
  const {session:s,solution:r}=record,base=r.camera_to_base,pose=base||r.camera_to_board;
  locResult=record;
  if(base){sceneLocation=record;sceneKey=sceneLocationKey();}
  $('locate-history').value=s.id;rememberLocation(s.id);
  $('locate-view').textContent='已保存 · '+new Date(s.created_unix*1000).toLocaleString('zh-CN',{hour12:false})+
    (base?' · 含基座位姿。再次拍摄需重新确认板位。':' · 仅标定板位姿。');
  const url='/center-records/location/'+s.id+'/';
  const frame=base?'机器人基座':'标定板';
  $('data-caption').textContent=s.camera_id+' · '+s.setup_id+' · 未验收';
  $('locate-count').textContent=r.reprojection_rms_px.toFixed(3)+' px';
  metrics([['光心 XYZ / mm · '+frame,xyz(pose.slice(0,3).map(row=>row[3]))],['角点',r.corner_count],['重投影 RMS',r.reprojection_rms_px.toFixed(3)+' px']]);
  exportRecord('location',s);
  const box=tag('div','','location-view'),picture=link('',url+'corners.jpg');
  const image=tag('img');image.alt='本次定位的角点与标定板坐标轴';image.src=picture.href;picture.append(image);
  const info=tag('div');
  for(const [name,matrix] of [['相机 → 机器人基座',base],['相机 → 标定板',r.camera_to_board]]){
    if(!matrix)continue;
    info.append(tag('strong',name+' · 平移单位 m'),tag('pre',matrix.map(row=>row.map(v=>v.toFixed(6).padStart(10)).join(' ')).join('\n')));
  }
  info.append(link('原图 ↗',url+'original.png'),link('角点图 ↗',url+'corners.jpg'),link('标定板 JSON ↓',url+'pattern.json',true));
  box.append(picture,info);$('record-list').replaceChildren(box);
}
$('locate-history').onchange=async()=>{
  const row=locOptions?.records.find(r=>r.id===value('locate-history'));
  clearLocation(true);
  const token=++sequence;
  try{if(row)await openLocation(row,token);}
  catch(e){notify(e.message,true);}
  if(token===sequence)refresh();
};
for(const name of ['locate-board','locate-lens','locate-pattern'])$(name).addEventListener('input',()=>{clearLocation(true);refresh();});
$('locate-confirm').onchange=()=>{
  const checked=$('locate-confirm').checked;clearLocation(true);$('locate-confirm').checked=checked;refresh();
};
$('locate-reload').onclick=()=>{clearLocation();refresh();};
action('locate-capture',async()=>{
  if(!locOptions||locKey!==locationKey())throw Error('设备已变化，请刷新来源');
  const lens=locOptions.lenses[value('locate-lens')],ref=locOptions.boards[value('locate-board')];
  const key=locKey;
  const result=await api('center/location',{...ids(),setup_id:value('setup-id'),lens:locationSource(lens),
    reference:ref?locationSource(ref):null,board_unchanged:!!ref&&$('locate-confirm').checked,
    pattern:ref?null:JSON.parse(value('locate-pattern'))});
  if(key!==locationKey()||active!=='locate')return '设备已切换，本次定位已存入会话与报告';
  const s=result.session;
  locOptions.records.unshift({id:s.id,source:'location',camera:s.camera_id,robot:s.robot_id,setup:s.setup_id,created:s.created_unix});
  fillLocationHistory();displayLocation(result);
  $('locate-confirm').checked=false;
  return '已保存单图定位候选 · '+result.solution.corner_count+' 个角点';
});

function renderLibrary(){
  const query=value('search').toLowerCase();
  const items=records.filter(r=>r.source.endsWith(value('category'))&&[r.id,r.name,r.setup,r.robot,r.camera,r.tool].join(' ').toLowerCase().includes(query));
  $('record-count').textContent=items.length+' 条';
  $('data-caption').textContent=$('mode').textContent+' · '+items.length+' 条';
  table(['任务','会话 / 记录','设备','批次','样本','结果'],items.map(r=>{
    const url='/center-records/'+r.source+'/'+r.id+'/';
    const actions=[link('记录 JSON',url+'record.json',true)];
    if(r.source==='location'){
      actions.push(link('原图',url+'original.png'),link('角点图',url+'corners.jpg'));
      actions.push(operation('查看位姿',async()=>{
        const response=await fetch(url+'record.json');
        if(!response.ok)throw Error('读取定位记录失败');
        const {solution:s}=await response.json(),m=s.camera_to_base||s.camera_to_board;
        metrics([['光心 XYZ / mm · '+(s.camera_to_base?'机器人基座':'标定板'),xyz(m.slice(0,3).map(row=>row[3]))],['重投影 RMS',s.reprojection_rms_px.toFixed(3)+' px']]);
      }));
    }
    if(r.pattern_id){
      const board=link('标定板 JSON',url+'pattern.json',true);
      board.download=r.id+'-pattern.json';board.title=r.pattern_id;
      actions.push(board);
    }
    if(r.solution&&r.source.endsWith('camera')){
      actions.push(operation('查看报告',async()=>{
        const response=await fetch(url+'record.json');
        if(!response.ok)throw Error('无法读取报告');
        const {solution}=await response.json();
        const box=$('measurement');box.hidden=false;
        box.replaceChildren(tag('strong',r.name));
        for(const [type,report] of Object.entries(solution.reports||{})){
          box.append(link((type==='intrinsics'?'内参':'手眼')+'报告 ↗',url+r.solution+'/'+report.html));
        }
        if(solution.intrinsics&&r.camera===ids().camera_id){
          const copy=tag('button','用于平面去畸变','quiet');
          copy.onclick=()=>{
            if(ids().camera_id!==r.camera)return notify('请选择同一相机',true);
            const {camera_matrix,distortion_coefficients}=solution.intrinsics;
            $('plane-lens').value=JSON.stringify({camera_matrix,distortion:distortion_coefficients},null,2);
            $('plane-lens').closest('details').open=true;changeTask('surface');
            notify('已填入镜头参数，创建前请核对分辨率和镜头安装');
          };
          box.append(copy);
        }
      }));
    }
    const name=tag('div',r.name,'record-name');
    name.append(tag('small',(r.source.startsWith('old-')?'旧版 · 只读 · ':'')+new Date(r.created*1000).toLocaleString('zh-CN',{hour12:false})));
    return [types[r.kind]||types[r.source.replace('old-','')],name,[r.robot,r.camera].filter(Boolean).join(' / '),r.setup,r.samples,actions];
  }),'没有匹配的标定记录');
}
$('category').onchange=$('search').oninput=()=>{metrics();renderLibrary();};
action('reload-records',async()=>{metrics();return '已刷新记录';});

let catalogData=null,catalogDraft=null,catalogViewed=null;
const catalogKeys=()=>Array.from($('catalog-choices').querySelectorAll('select'),el=>el.value).filter(Boolean);
const catalogUrl=(s,v)=>'center/catalog/version/'+s+'/'+v;
function catalogGates(){
  const valid=catalogData?.setup===value('setup-id');
  const viewed=catalogViewed?.version===value('catalog-version')&&catalogViewed?.setup_id===value('setup-id');
  gate('catalog-preview',valid&&catalogKeys().length);
  gate('catalog-save',valid&&catalogDraft&&JSON.stringify(catalogDraft.keys)===JSON.stringify(catalogKeys()));
  gate('catalog-activate',valid&&viewed&&$('catalog-confirm').checked&&value('catalog-note')&&
    catalogViewed.version!==catalogData.status.active?.version);
}
function resetReview(){
  catalogViewed=catalogDraft=null;
  $('catalog-confirm').checked=false;$('catalog-note').value='';
  metrics();$('record-list').replaceChildren();$('export-data').hidden=true;
  $('data-caption').textContent='';
  catalogGates();
}
function resetCatalog(){
  catalogData=null;
  $('catalog-choices').replaceChildren();$('catalog-version').replaceChildren();
  $('catalog-active').textContent='正在读取生效版本…';
  resetReview();
}
function displayCatalog(snapshot,saved){
  const {manifest:m,cameras,robots,boards}=snapshot;
  const live=catalogData.status.active?.version===m.version;
  $('data-caption').textContent=m.setup_id+' · '+m.version+' · '+(saved?(live?'当前生效':'已保存'):'待保存预览');
  if(saved){
    catalogViewed=m;
    $('export-data').hidden=false;
    $('export-data').href='/api/'+catalogUrl(m.setup_id,m.version);
    $('export-data').download=m.setup_id+'_'+m.version+'.json';
  }
  metrics([['相机',m.cameras.length],['机器人',m.robots.length],['标定板',m.boards.length],['参数文件',Object.keys(m.files).length]]);
  const rows=[];
  const evidence=ref=>ref.session_id+' / '+ref.solution_id;
  for(const [name,cam] of Object.entries(cameras)){
    const i=cam.intrinsics,e=cam.extrinsics;
    rows.push([name,'内参',i.image_size.join(' × '),i.rms_px?.toFixed(3)??'—',evidence(i.source)]);
    if(e)rows.push([name,e.mount==='tcp'?'相机 → 采图 TCP':'相机 → 基座',e.robot_id+(e.capture_tcp?' / '+e.capture_tcp:''),e.rms_px.toFixed(3),evidence(e.source)]);
  }
  for(const [name,r] of Object.entries(robots)){
    rows.push([name,'基座零面',r.base.base_height_m==null?'尚无高度测量':units(r.base.base_height_m)+' mm','—',r.base.height_source?.name||'已保留坐标参考']);
    const tools=Object.keys(r.tcp.tools);
    rows.push([name,'TCP',tools.join('、')||'无独立对针结果','—',Object.keys(r.tcp.capture_frames).length+' 份采图坐标快照']);
  }
  for(const [name,b] of Object.entries(boards))rows.push([name,'标定板',b.pattern.pattern_id,'—',evidence(b.source)]);
  table(['设备','参数','说明','RMS / px','来源会话 / 结果'],rows,'无参数');
  catalogGates();
}
async function showVersion(){
  const version=value('catalog-version'),setup=value('setup-id'),binding=catalogData;
  resetReview();
  if(!version)return;
  const snapshot=await api(catalogUrl(setup,version));
  if(active==='catalog'&&binding===catalogData&&version===value('catalog-version')&&setup===value('setup-id'))displayCatalog(snapshot,true);
}
async function loadCatalog(token){
  const setup=value('setup-id');
  if(catalogData?.setup===setup){catalogGates();return;}
  resetCatalog();
  if(!setup){$('catalog-active').textContent='请先填写安装批次';return;}
  const data=await api('center/catalog/options/'+encodeURIComponent(setup));
  if(token!==sequence||setup!==value('setup-id')||active!=='catalog')return;
  catalogData={...data,setup};
  const current=data.status.active;
  $('catalog-active').textContent=current?'生效中：'+current.setup_id+' · '+current.version+' · '+current.note:'尚无生效版本。保存候选不会自动启用。';
  $('catalog-title').textContent=setup+' · 选择来源';
  const groups=new Map();
  for(const item of data.options){
    if(!groups.has(item.group))groups.set(item.group,[]);
    groups.get(item.group).push(item);
  }
  for(const [group,items] of groups){
    const label=tag('label',group.split(':').slice(1).join(' / ')),sel=tag('select');
    for(const item of items){
      const stamp=new Date(item.created*1000).toLocaleString('zh-CN',{hour12:false});
      sel.add(new Option((types[item.kind]||item.kind)+' · '+stamp+' · '+item.solution_id,item.key));
    }
    sel.add(new Option('不单独选择',''));sel.onchange=()=>{$('catalog-version').value='';resetReview();};
    label.append(sel);$('catalog-choices').append(label);
  }
  if(!groups.size)$('catalog-choices').append(tag('p','本批次尚无可整理的标定结果。','muted'));
  const versions=data.versions.filter(v=>v.setup_id===setup&&!v.invalid);
  if(data.versions.some(v=>v.invalid))$('catalog-active').textContent+=' 有版本校验失败，已禁止选择损坏版本。';
  $('catalog-badge').textContent=versions.length+' 个版本';
  const menu=$('catalog-version');
  menu.add(new Option(versions.length?'选择版本查看参数':'本批次尚未保存',''));
  for(const m of versions)menu.add(new Option((m.version===current?.version?'生效 · ':'')+
    new Date(m.created_unix*1000).toLocaleString('zh-CN',{hour12:false})+' · '+m.version,m.version));
  if(versions.length)menu.value=versions[0].version;
  await showVersion();
}
$('catalog-version').onchange=()=>showVersion().catch(e=>notify(e.message,true));
$('catalog-refresh').onclick=()=>{resetCatalog();refresh();};
$('catalog-confirm').onchange=$('catalog-note').oninput=catalogGates;
action('catalog-preview',async()=>{
  resetReview();$('catalog-version').value='';
  const setup_id=value('setup-id'),keys=catalogKeys();
  const result=await api('center/catalog/preview',{setup_id,keys});
  if(catalogData?.setup!==setup_id||JSON.stringify(keys)!==JSON.stringify(catalogKeys()))throw Error('来源已变更，请重新预览');
  catalogDraft={setup_id,keys,version:result.manifest.version};
  displayCatalog(result,false);return '已核对参数来源和坐标变换，请检查右侧预览';
});
action('catalog-save',async()=>{
  if(!catalogDraft||catalogDraft.setup_id!==value('setup-id'))throw Error('请重新预览');
  const saved=await api('center/catalog/save',catalogDraft);
  resetCatalog();return '已保存版本 '+saved.manifest.version+'，生效设置未改变';
});
action('catalog-activate',async()=>{
  if(!catalogViewed||catalogViewed.version!==value('catalog-version')||catalogViewed.setup_id!==value('setup-id'))throw Error('请先查看所选版本');
  await api('center/catalog/activate',{setup_id:catalogViewed.setup_id,version:catalogViewed.version,
    revision:catalogData.status.revision,confirmed:$('catalog-confirm').checked,note:value('catalog-note')});
  resetCatalog();return '已切换工位生效参数，机器人配置未改变';
});

let refreshing=false;
async function refresh(){
  if(pending)return;
  const token=++sequence;
  try{
    if(active==='catalog'){await loadCatalog(token);return;}
    if(active==='locate'){await loadLocation(token);return;}
    const [current,index]=await Promise.all([
      active==='tip'||active==='height'?api('tcp/state'):active==='surface'?api('plane/state'):null,
      active==='library'||active==='height'?api('center/records'):null
    ]);
    if(token!==sequence||pending)return;
    if(index)records=index;
    $('task-data').classList.remove('stale');
    for(const button of $(active).querySelectorAll('[data-lost]')){
      delete button.dataset.lost;button.disabled=false;
    }
    if(active==='library')renderLibrary();
    if(active==='tip'||active==='height'){
      if(tcp?.solution?.id!==current.solution?.id)$('tip-accept').checked=false;
      if(tcp?.selected?.id!==current.selected?.id)$('tip-aligned').checked=false;
      tcp=current;tipView=current;renderTcp();if(active==='height')renderHeight();
    }
    if(active==='surface'){
      if(!$('plane-pattern').value)$('plane-pattern').value=JSON.stringify(current.default_pattern,null,2);
      if(plane?.selected?.id!==current.selected?.id||(frozen&&frozen.session_id!==current.selected?.id)||
         (planeImage&&(!surfaceBound()||value('setup-id')!==current.selected?.setup_id)))resetPlane();
      plane=current;
      if(activePlane()&&plane.selected.reference&&!planeImage)await referenceImage(plane.selected);
      if(token===sequence)renderPlane();
    }
  }catch(e){
    if(token!==sequence)return;
    if(active==='tip'||active==='height')tipView=null;
    $('task-data').classList.add('stale');notify('任务数据暂不可用：'+e.message,true);
    if(active!=='library')for(const button of $(active).querySelectorAll('button:enabled')){
      button.dataset.lost='true';button.disabled=true;
    }
  }
}
function syncDevices(){
  const {robot,cameras,selected,busy}=calibrationView();
  const feedback=robot?.state;
  $('device-count').textContent=($('robot').value?$('robot').options.length:0)+' 台机器人 · '+cameras.length+' 台相机';
  $('tool-status').textContent=feedback?'当前工具：'+(feedback.frames?.tcp?.active||'默认工具')+' · 坐标版本 '+(feedback.frames?.revision??'—'):'等待机器人反馈 · 内参标定可单独使用相机';
  $('optics-count').textContent=(selected?.samples?.length||0)+' 张';
  $('stop').hidden=active!=='optics'&&!busy;
  if(active!=='optics')$('robot').disabled=false;
  if(active!=='locate'&&locationScope()&&sceneLocationKey()!==sceneKey)loadSceneLocation();
}
rail.addEventListener('input',event=>{
  if(event.target.closest('#tip,#height')&&tcp)renderTcp();
  if(event.target.closest('#surface')&&plane)renderPlane();
});
setInterval(async()=>{
  syncDevices();
  if(refreshing||pending||active==='optics'||active==='library'||active==='catalog')return;
  refreshing=true;try{await refresh();}finally{refreshing=false;}
},1000);
// History belongs to the robot base. Only the live candidate moves with the measured tool.
let tipView=null,overlay=null,overlayKey='',loadingOverlay=false,liveTip=null,livePoint=null;
changeTask(tasks.some(t=>'#'+t.id===location.hash)?location.hash.slice(1):'optics');
let checkingTip=false;
async function syncTipSolution(){
  // Other panels share the scene but do not normally fetch the TCP session.
  if(checkingTip||active==='tip'||active==='height')return;
  checkingTip=true;
  const before=tipView;
  let next=null;
  try{next=await api('tcp/state');}catch{next=null;}finally{checkingTip=false;}
  if(before===tipView&&active!=='tip'&&active!=='height')tipView=next;
}
syncTipSolution();
setInterval(syncTipSolution,3000);

function buildLiveTip(T,scene,tool,solution){
  if(!liveTip){
    liveTip=new T.Group();
    liveTip.matrixAutoUpdate=false;
    scene.tcp.add(liveTip);
  }
  scene.disposeModel(liveTip);liveTip.clear();livePoint=null;
  liveTip.visible=false;
  if(!solution)return;
  // scene.tcp is base <- configured TCP, updated by the same feedback as the URDF.
  // Undo that tool transform once to express the candidate in flange coordinates.
  liveTip.matrix.compose(new T.Vector3().fromArray(tool.position),
    new T.Quaternion().fromArray(tool.orientation),new T.Vector3(1,1,1)).invert();
  liveTip.matrixWorldNeedsUpdate=true;
  const offset=new T.Vector3().fromArray(solution.tcp_position_in_flange_m);
  const color=0xce89ff;
  livePoint=new T.Mesh(new T.SphereGeometry(.009,20,12),
    new T.MeshBasicMaterial({color,depthTest:false,depthWrite:false}));
  livePoint.name='calibrated-tcp-preview';
  livePoint.renderOrder=11;
  livePoint.position.copy(offset);
  const stem=new T.Line(new T.BufferGeometry().setFromPoints([new T.Vector3(),offset]),
    new T.LineBasicMaterial({color,depthTest:false,depthWrite:false}));
  stem.renderOrder=10;
  liveTip.add(stem,livePoint);
}
async function drawTip(){
  const {scene,robot}=calibrationView();
  const s=tipView?.selected,state=robot?.state;
  const visible=!!(s&&scene?.last&&scene.tcp.visible&&scene.last.view_robot_id===s.robot_id&&
    robot?.id===s.robot_id&&tipView.connection.robot_id===s.robot_id&&s.setup_id===value('setup-id')&&
    state?.connected&&state.tcp_pose&&!state.feedback_frozen&&!state.errors?.length&&
    !state.stop_unconfirmed&&!state.recovery_required&&
    (!s.binding?.controller_instance||s.binding.controller_instance===state.instance_id)&&
    state.frames?.tool&&JSON.stringify(s.frames)===JSON.stringify(state.frames));
  if(overlay)overlay.visible=visible&&active==='tip';
  if(!visible){
    if(liveTip)liveTip.visible=false;
    liveTipLabel.hidden=true;
    return;
  }
  const solution=tipView.solution?.id===s.current_solution?tipView.solution:null;
  const key=JSON.stringify([s.id,solution?.id,s.samples.map(p=>[p.id,p.excluded])]);
  if(key===overlayKey){
    liveTip.visible=!!livePoint;
    liveTipLabel.hidden=!livePoint;
    if(livePoint){
      const point=livePoint.getWorldPosition(livePoint.position.clone());
      liveTipLabel.textContent=`● ${s.tool_id} · 候选 TCP / 基座 mm   ${xyz(point.toArray())}`;
    }
    return;
  }
  if(liveTip)liveTip.visible=false;
  liveTipLabel.hidden=true;
  if(loadingOverlay)return;
  loadingOverlay=true;
  try{
    const T=await import('three');
    if(s.id!==tipView?.selected?.id||solution?.id!==tipView.solution?.id)return;
    if(!overlay){overlay=new T.Group();scene.scene.add(overlay);}
    overlay.visible=active==='tip';
    buildLiveTip(T,scene,s.frames.tool,solution);
    scene.disposeModel(overlay);overlay.clear();
    const dot=(point,color,size)=>{
      const mesh=new T.Mesh(new T.SphereGeometry(size,12,8),new T.MeshBasicMaterial({color}));
      mesh.position.copy(point);overlay.add(mesh);
    };
    const reference=solution?new T.Vector3(...solution.reference_position_in_base_m):null;
    if(reference)dot(reference,0xffdf62,.005);
    for(const sample of s.samples){
      if(sample.excluded||(sample.role==='validation'&&sample.solution_id!==solution?.id))continue;
      const pose=new T.Matrix4().set(...sample.flange_to_base.flat());
      const point=new T.Vector3(...(solution?.tcp_position_in_flange_m||[0,0,0])).applyMatrix4(pose);
      const color=sample.role==='fit'?0xffae65:0x62e0c1;
      dot(point,color,.0035);
      if(reference)overlay.add(new T.Line(new T.BufferGeometry().setFromPoints([point,reference]),new T.LineBasicMaterial({color})));
    }
    overlayKey=key;
  }finally{loadingOverlay=false;}
}
setInterval(drawTip,80);

// Keep the last compatible base pose visible outside the capture panel. The
// archive is read only; a displayed candidate never changes the active catalog.
function sceneLocationKey(){
  return JSON.stringify([locationScope(),ids().robot_id,value('setup-id'),calibrationView().cameras.map(c=>c.id).sort()]);
}
async function loadSceneLocation(){
  const key=sceneLocationKey();
  sceneKey=key;sceneLocation=null;
  try{
    const rows=(await api('center/records')).filter(r=>matchesLocation(r)&&r.robot&&
      calibrationView().cameras.some(c=>c.id===r.camera));
    const row=rows.find(r=>r.id===lastLocation()?.id)||rows[0];
    if(!row)return;
    const record=await readLocation(row);
    if(key===sceneLocationKey()&&active!=='locate')sceneLocation=record;
  }catch{if(sceneKey===key)sceneKey='';}
}
setInterval(()=>{
  const {scene,robot}=calibrationView();
  const record=active==='locate'?(locationKey()===locKey&&locResult):(sceneKey===sceneLocationKey()&&sceneLocation);
  const s=record?.session,r=record?.solution;
  const base=scene?.poses?.get('robot/'+s?.robot_id+'/base');
  const visible=base&&r?.camera_to_base&&r.board_unchanged_confirmed&&s.robot_id===robot?.id&&
    s.setup_id===value('setup-id')&&robot.state?.frames?.model_sha256&&
    robot.state.frames.model_sha256===r.board_reference?.frames?.model_sha256;
  if(locModel)locModel.visible=!!visible;
  $('scene').dataset.fixedLocation=visible?s.id:'';
  if(!visible)return;
  if(!locModel){
    locModel=scene.cameraGroup.clone();locModel.matrixAutoUpdate=false;scene.scene.add(locModel);
  }
  locModel.visible=true;
  locModel.matrix.copy(base).multiply(base.clone().set(...r.camera_to_base.flat()));
  locModel.matrixWorldNeedsUpdate=true;
},200);
