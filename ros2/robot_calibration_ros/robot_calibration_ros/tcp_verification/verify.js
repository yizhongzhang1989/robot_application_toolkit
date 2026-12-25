'use strict';
const $ = id => document.getElementById(id);
const api = '/api/verify/';
const bindings = {setup:'安装批次',robot:'机器人',tool:'工具 TCP',camera:'顶视相机',wrist:'腕部相机'};
const titles = {checking_stop:'正在核实停点',reviewed_stop:'已核实停止，请重新预览',idle:'待预览',previewing:'正在准备路线',blocked:'预检未通过',ready:'路线待确认',
  executing:'验证进行中',stopping:'正在停止，等待收尾',interrupted:'任务已中断',failed:'验证失败',
  cancelled:'预览已取消',completed:'验证完成',expired:'预览已过期',rehearsed:'路线演练结束'};
let state, token, reviewed, draftKey, connected=false, posting=false, localError='';
let rateCheck=null, rateError='', inspecting=false;
let customPattern=false, patternError='';
function patternValue(){
  patternError='';
  if(!customPattern)return null;
  try{
    const pattern=JSON.parse($('pattern').value);
    if(!pattern||typeof pattern!=='object'||!pattern.pattern_id||!pattern.parameters)throw Error('缺少 pattern_id 或 parameters');
    return pattern;
  }catch(error){patternError='标定板 JSON 无效：'+error.message;return null;}
}
function displayPattern(){
  if(!customPattern){
    const active=equipment?.active, frame=active?.cameras[$('camera').value]?.extrinsics?.board_frame;
    const pattern=active?.boards[frame]?.pattern;
    const text=pattern?JSON.stringify(pattern,null,2):'';
    if($('pattern').value!==text)$('pattern').value=text;
  }
  setText('pattern-source',customPattern?'本次指定的验证板':state.mode==='sim'?'未指定标定板时使用合成演练点':'沿用所选固定相机标定时的板参数');
}
// Assigning textContent replaces the browser's selection even for identical text.
function setText(id,value) {
  const el=$(id), next=String(value??'');
  if(el.textContent!==next)el.textContent=next;
}
function showError(message) {
  setText('error',message);
  $('error').hidden=!message;
}
async function request(name, body) {
  const response=await fetchChecked(api+name,body ? {method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify(body),...(name==='heartbeat'?{signal:AbortSignal.timeout(900)}:{})}
    : {cache:'no-store',signal:AbortSignal.timeout(2500)});
  let data;
  try{data=await response.json();}
  catch{throw Error(name+'：节点返回了无效的 JSON 响应');}
  return data;
}
async function fetchChecked(url,options){
  let response;
  try{response=await fetch(url,options);}
  catch(e){throw Error(url+'：'+(e.name==='TimeoutError'?'请求超时，未收到节点响应':
    e.name==='AbortError'?'请求已中断':e.message||'网络连接失败'));}
  if(!response.ok){
    let detail='';
    try{const data=await response.json();detail=data.error||data.message||'';}catch{}
    throw Error(url+'：'+(detail||'服务端未返回详细原因')+'（HTTP '+response.status+' '+response.statusText+'）');
  }
  return response;
}
let equipment=null, stopKey=null, devicesError='', displayKey='';
const phaseLabel={lift:'抬升',traverse:'转移',position:'到位',return:'返回',probe:'探测'};
function selectChoices(key,items,preferred){
  const field=$(key), signature=JSON.stringify(items);
  if (signature!==field.dataset.list) {
    const before=field.value;
    field.replaceChildren(...items.map(([id,label])=>new Option(label||id,id)));
    if(!items.length)field.add(new Option('暂无可用项',''));
    field.dataset.list=signature;
    if(items.some(([id])=>id===before))field.value=before;
    else if(items.some(([id])=>id===preferred))field.value=preferred;
  }
}
function configureDevices(){
  if(!equipment)return;
  const {robots,cameras,setups,active}=equipment;
  const old=JSON.stringify(config());
  const ids=items=>items.map(x=>[x,x]);
  selectChoices('setup',ids(setups),active?.manifest.setup_id);
  selectChoices('robot',robots.map(r=>[r.id,r.id+(r.bound?'':' · 仅查看')]),state.config.robot);
  const selected=robots.find(r=>r.id===$('robot').value);
  const setup=$('setup').value;
  const matches=active?.manifest.setup_id===setup;
  const eligible=Object.entries(selected?.tools||{}).filter(([,batch])=>batch===setup).map(([name])=>name);
  selectChoices('tool',ids(eligible),state.config.tool);
  const ext=id=>matches?active.cameras[id]?.extrinsics:null;
  const fixed=id=>ext(id)?.mount==='base' && ext(id).robot_id===selected?.id;
  const options=cameras.map(id=>[id,id+(fixed(id)?' · 固定':ext(id)?.mount==='tcp'?' · 腕部':'')]);
  selectChoices('camera',options,cameras.find(fixed));
  selectChoices('wrist',options.filter(([id])=>id!==$('camera').value),cameras.find(c=>ext(c)?.mount==='tcp'));
  const images=cameras.map(c=>['live:'+c,'实时 · '+c]);
  if(state.preview)images.push(['route','访问路线'],['wrist','腕部快照'],['overview','总览快照']);
  selectChoices('image-source',images,state.preview?'route':'live:'+$('camera').value);
  setText('online',robots.length+' 台机器人 · '+cameras.length+' 台相机');
  displayPattern();
  if(old!==JSON.stringify(config())){reviewed=null;$('confirmed').checked=false;}
}
function pendingStop(){
  return equipment?.pending[$('robot').value];
}
function safetyPanel(running){
  const pending=pendingStop();
  const key=pending?.sha || null;
  if(key!==stopKey){$('stop-reviewed').checked=false;stopKey=key;}
  $('recovery').hidden=!pending || state.status==='executing';
  $('acknowledge').disabled=running || !connected || posting || !pending || !$('stop-reviewed').checked;
  if(!pending)return;
  setText('release',pending.released?'记录：已停止并释放':'未确认停止，请先现场核实');
  const xyz=pending.tcp?.map(x=>(1000*x).toFixed(2)).join(' / ');
  const error=pending.error==='Stale measurement without live duplicate packets'?'测量反馈超时':pending.error;
  setText('last-run',[pending.count+' / '+(pending.total||'—')+' 点',error,
    pending.index!=null?'最后记录 ID '+pending.index+' · '+(phaseLabel[pending.phase]||pending.phase):'',
    xyz?'停点 TCP / mm：'+xyz:'','本操作只核实停止，不会续跑。'].filter(Boolean).join(' · '));
}
let reading=false;
async function equipmentPoll(){
  if(reading || !state || state.mode!=='hardware')return;
  reading=true;
  try{
    equipment=await request('equipment');
    devicesError='';
    if(!runningState(state.status))configureDevices();
  }catch(e){devicesError='设备目录不可用：'+e.message;}
  finally{reading=false;render();}
}
function updateImage(p,sim,pr){
  const image=$('frame'),canvas=$('route-canvas');
  const choice=$('image-source').value;
  const live=choice.startsWith('live:');
  const key=live?choice:(p?state.sha+choice:'');
  if(displayKey!==key){
    displayKey=key;
    image.hidden=true;
    image.removeAttribute('src');
    setText('image-status','');
    if(!live && !sim && p && choice){
      image.src='/'+choice+(choice==='wrist'?'.png':'.jpg')+'?plan='+state.sha;
      image.hidden=false;
      setText('image-status','预检快照');
    }
  }
  canvas.hidden=!p||!sim;
  $('empty').hidden=!!p||live;
  if(sim && p)route(p.points,pr);
}
let frameURL;
async function stream(){
  const tag=displayKey;
  try{
    if(!document.hidden && tag.startsWith('live:')){
      const res=await fetchChecked('/api/calibration/cameras/'+encodeURIComponent(tag.slice(5))+'/preview.jpg',
        {cache:'no-store',signal:AbortSignal.timeout(900)});
      const data=await res.blob();
      if(tag!==displayKey)return;
      if(frameURL)URL.revokeObjectURL(frameURL);
      frameURL=URL.createObjectURL(data);
      $('frame').src=frameURL;$('frame').hidden=false;
      setText('image-status','实时 · '+tag.slice(5));
    }
  }catch(e){
    if(tag===displayKey){$('frame').hidden=true;setText('image-status','相机图像不可用：'+e.message);}
  }finally{setTimeout(stream,state?.status==='executing'?220:145);}
}
function controls(s) {
  for (const [k,label] of Object.entries(bindings)) {
    const l=document.createElement('label'), field=document.createElement('select');
    field.id=k; field.add(new Option(s.config[k],s.config[k]));
    l.append(label,field); $('bindings').append(l);
  }
  $('point-distance').value=s.config.point_distance_mm;
  $('path-mode').value=s.config.path_mode || 'straight';
  customPattern=!!s.config.pattern;
  $('pattern').value=customPattern?JSON.stringify(s.config.pattern,null,2):'';
  for (const [k,label] of Object.entries(s.phases)) {
    const row=document.createElement('div');
    row.className='row'; row.id='row-'+k;
    const heading=document.createElement('strong');heading.textContent=label;row.append(heading);
    for(const [name,group,title] of [['speed','speeds','速度'],['acceleration','accelerations','加速度']]){
      const caption=document.createElement('label');caption.textContent=title;caption.htmlFor=name+'-'+k;
      const slider=document.createElement('input'), n=document.createElement('input');
      slider.type='range';n.type='number';n.id=name+'-'+k;
      for(const input of [slider,n]){
        input.setAttribute('aria-label',label+title+'百分比');
        input.setAttribute('aria-describedby','range-'+k);
        input.min=1;input.max=100;input.step=1;input.value=s.config[group][k];
      }
      slider.oninput=()=>{n.value=slider.value;};
      n.oninput=()=>{slider.value=n.value;};
      row.append(caption,slider,n);
    }
    const note=document.createElement('small');
    note.id='range-'+k;note.className='rate-range';note.hidden=true;
    row.append(note);$('speeds').append(row);
  }
  $('settings').oninput=event=>{
    if(event.target.id==='pattern')customPattern=true;
    if(event.target.id==='robot'){rateCheck=null;rateError='';}
    if(event.target.tagName==='SELECT'){
      configureDevices();
      if(event.target.id==='camera')$('image-source').value='live:'+$('camera').value;
    }
    reviewed=null; $('confirmed').checked=false; localError=''; render();
  };
}
function renderRates(chosen,device,running,preview) {
  const button=$('inspect-rates');
  button.hidden=state.mode!=='hardware';
  button.disabled=inspecting||running||!device?.bound||!connected;
  setText('inspect-rates',inspecting?'读取中…':'读取控制器速度与加速度范围');
  if(rateCheck && (rateCheck.robot!==chosen.robot || rateCheck.expires<=performance.now() ||
        (device?.instance && rateCheck.instance!==device.instance))){
    rateCheck=null;rateError='速度与加速度信息已失效，请重新读取。';
  }
  const profile=rateCheck?.path;
  for(const [key,value] of Object.entries(chosen.speeds)){
    const limit=profile?.limits[key], accLimit=profile?.acceleration_limits?.[key], note=$('range-'+key);
    const over=(limit!=null && value>limit) || (accLimit!=null && chosen.accelerations[key]>accLimit);
    $('row-'+key).classList.toggle('over',over);
    note.hidden=limit==null && accLimit==null;
    if(!note.hidden){
      const range='上限 · 速度 '+(limit??'—')+'% / 加速度 '+(accLimit??'—')+'%';
      setText(note.id,range+(over?' · 请求超限':''));
    }
  }
  let message=rateError;
  if(rateCheck && !profile)message='该控制器没有声明所选运动方式。';
  if(profile){
    const sources=Object.entries(profile.sources).map(([k,v])=>k+' '+v+'%').join('，');
    message=profile.advertised ? sources+'。实际以整条路径预检为准。'+(rateCheck.sequence?.rate_basis?.source ? ' 倍率基准：'+rateCheck.sequence.rate_basis.source : '') :
      '控制器未公布该模式的速度范围。预览时会按输入值请求整条路径预检。';
  }
  setText('rate-source',message);
  const capabilities=rateCheck?.capabilities||preview?.capabilities;
  $('sequence-capabilities').hidden=!capabilities;
  const values=$('capability-values');
  const stamp=JSON.stringify(capabilities||{});
  if(values.dataset.stamp!==stamp){
    values.replaceChildren();values.dataset.stamp=stamp;
    const labels={implementation:'规划与执行',paths:'路径类型',capacity:'容量',blending:'连续连接',timing:'时间语义',collision:'碰撞检查',feedback:'实测来源',stopping:'停止与收尾',rate_basis:'倍率基准',rate_units:'倍率单位'};
    for(const [key,label] of Object.entries(labels)){
      if(!capabilities?.[key])continue;
      const term=document.createElement('dt'),value=document.createElement('dd');
      term.textContent=label;value.textContent=capabilities[key];values.append(term,value);
    }
  }
}

function rateFeedback(progress){
  if(progress.rate_feedback?.length){
    return ' · 控制器反馈 '+progress.rate_feedback.map(field=>field.label+' '+
      (field.values.length===1?field.values[0]:'{'+field.values.join(', ')+'}')+field.unit).join(' / ');
  }
  // Compatibility for records from the retired model-specific adapter.
  return progress.speed_l!=null||progress.acc_l!=null ? ' · 固件实测 SpeedL '+
    (progress.speed_l==null?'—':progress.speed_l+'%')+' / AccL '+
    (progress.acc_l==null?'—':progress.acc_l+'%') : '';
}
function config() {
  const data={point_distance_mm:$('point-distance').valueAsNumber,path_mode:$('path-mode').value,pattern:patternValue(),speeds:{},accelerations:{}};
  for (const k of Object.keys(bindings)) data[k]=$(k).value.trim();
  for (const k of Object.keys(state.phases)){
    data.speeds[k]=$('speed-'+k).valueAsNumber;
    data.accelerations[k]=$('acceleration-'+k).valueAsNumber;
  }
  return data;
}
function route(points,progress) {
  const canvas=$('route-canvas'), ctx=canvas.getContext('2d');
  canvas.width=1040;canvas.height=484;
  const xy=points.map(p=>p.xyz);
  const xs=xy.map(p=>p[0]),ys=xy.map(p=>p[1]);
  const mx=(Math.max(...xs)+Math.min(...xs))/2,my=(Math.max(...ys)+Math.min(...ys))/2;
  const scale=Math.min(910/(Math.max(...xs)-Math.min(...xs)),375/(Math.max(...ys)-Math.min(...ys)));
  const path=xy.map(([x,y])=>[520+(x-mx)*scale,242-(y-my)*scale]);
  ctx.beginPath();path.forEach(([x,y])=>ctx.lineTo(x,y));
  ctx.lineWidth=3;ctx.strokeStyle='#5f9baf';ctx.stroke();
  ctx.textAlign='center';ctx.textBaseline='middle';ctx.font='bold 16px system-ui';
  path.forEach(([x,y],i)=>{
    ctx.fillStyle=points[i].index===progress.index?'#ffca6f':i<progress.count?'#7fe0bf':'#d8ecf3';
    ctx.beginPath();ctx.arc(x,y,18,0,Math.PI*2);ctx.fill();
    ctx.fillStyle='#0e2a36';ctx.fillText(i+1,x,y);
  });
}
function render() {
  if (!state) return;
  const s=state, sim=s.mode==='sim', p=s.preview, running=runningState(s.status);
  const pr=s.progress, n=pr.count||0;
  const chosen=config();
  displayPattern();
  if(running && $('pattern-picker')?.matches(':popover-open'))$('pattern-picker').hidePopover();
  const same=JSON.stringify(chosen)===draftKey;
  const matchesPreview=p && same && Object.keys(bindings).every(k=>chosen[k]===s.config[k]);
  const device=equipment?.robots.find(r=>r.id===chosen.robot);
  renderRates(chosen,device,running,matchesPreview?p:null);
  const active=equipment?.active;
  const mount=active?.cameras[chosen.camera]?.extrinsics;
  const blocked=patternError || (!Number.isFinite(chosen.point_distance_mm)?'请输入有效的特征点距离（mm）':sim?'':devicesError || (!equipment?'等待设备目录':
      !device?.bound?'机器人未绑定执行控制器':
      !chosen.tool?'该安装批次没有匹配的 TCP':
      !chosen.wrist?'缺少独立监测相机':
      !active || active.manifest.setup_id!==chosen.setup?'请先在标定中心启用这个安装批次':
      !active.robots[chosen.robot]?'当前版本未标定所选机器人':
      mount?.mount!=='base'||mount.robot_id!==chosen.robot?'请选择已在该机器人基座下标定的固定相机':''));
  const ready=!blocked && !pendingStop() && s.status==='ready' && reviewed===s.sha && same && connected && !posting;
  setText('station',s.station+' / '+chosen.robot);
  setText('mode',connected?(sim?'仿真演练':'真机'):'连接中断');
  $('mode').classList.toggle('live',!sim);
  $('settings').disabled=running||posting||!connected;
  $('preview').disabled=running||posting||!connected||!!blocked;
  setText('binding-note',blocked);
  safetyPanel(running);
  setText('preview',sim?'生成演练路线':'识别特征点并预览');
  $('confirmed').disabled=!ready;
  $('execute').disabled=!ready||!$('confirmed').checked;
  setText('execute',sim?'开始路线演练':'执行验证');
  setText('reviewText',sim?'已核对演练路线、距离、速度和加速度':'已核对路线、距离、速度、加速度和现场全程间隙');
  setText('active',sim?'合成板面 · 不连接机器人和相机':active?
    '已启用 '+active.manifest.setup_id+' · '+active.manifest.version.slice(0,12):'请先在标定中心启用参数版本');
  const finishedMotionFailure=!sim && ['failed','interrupted'].includes(s.status) && pr.motion_completed;
  setText('status',!connected?'节点连接中断':finishedMotionFailure?'运动完成，后续检查失败':
    sim&&s.status==='executing'?'演练进行中':titles[s.status]);
  setText('hint',sim?'演练仅展示访问顺序，时长不代表实际节拍。':
    finishedMotionFailure?'全部点位和返回已有运动反馈；整体验证尚未通过，请检查下方错误及停止状态。':
    s.status==='completed'?'已到达设定距离并完成抬升、返回、停止与释放':
    '预检图像在执行前冻结，运行中请保持板面固定。');
  const caps=Object.values(p?.limits||{});
  const uniformPath=p && caps.length && caps.every(v=>v===caps[0]);
  const speedNote=uniformPath?'控制器声明的路径速度上限为 '+caps[0]+'%。':
    '控制器声明上限 · '+Object.entries(p?.limits||{}).map(([k,v])=>s.phases[k]+' '+v+'%').join(' / ');
  const sameRobot=p && s.config.robot===chosen.robot;
  setText('speedNote',sameRobot && !sim && caps.length ? speedNote : '速度与加速度分别可设 1–100%，按原值预检。');
  setText('done',n); setText('total',' / '+(p?.points.length||0)+' 点');
  const bar=document.querySelector('progress');bar.max=p?.points.length||1;bar.value=n;
  const stale=p && !posting && (!matchesPreview || (s.status==='ready' && !ready));
  showError([localError,s.error,...(matchesPreview?p.blockers:[]),stale?'参数或预览已变化，请重新预览。':'',
    pr.pending?'保留中断记录。请核对停点和控制权，按中断流程恢复。':''].filter(Boolean).join('\n'));
  setText('quality',p?p.legs+' 步 · 距离 '+p.point_distance_mm+' mm · 倾角 '+p.tilt+'°'+(p.rms!=null?' · RMS '+p.rms.toFixed(3)+' px':'')+(p.correspondence==='native_order'?' · 原生完整点序':p.correspondence==='native_ids'?' · 原生编码编号':''):'');
  const key=({probe_limit:'probe',position:'approach'})[pr.phase]||pr.phase;
  setText('phase',(s.phases[key]||({preflight:'执行前复核',path:'连续路径',held:'保持接触'})[key]||'路线预览')+
    (pr.index!=null?' · ID '+pr.index:'')+(s.phases[key]?' · 请求速度 '+s.config.speeds[key]+'% / 加速度 '+s.config.accelerations[key]+'%':'')+
    (!sim?rateFeedback(pr):''));
  setText('source',sim?'模拟数据':pr.run||p?.source||'');
  for(const k of Object.keys(s.phases)) $('row-'+k).classList.toggle('active',running&&k===key);
  setText('meaning',sim?'合成基座坐标；没有实测偏差。':
    '目标 Z = 特征点 Z + 设置距离。Δ 为反馈推算的 TCP 与偏移后目标之差（mm）；不测量接触力或实际压缩量。');

  updateImage(matchesPreview?p:null,sim,pr);
  $('csv').hidden=!matchesPreview||sim;
  $('pattern-download').hidden=!matchesPreview||!p?.pattern;
  const table=$('points');
  if(!matchesPreview){
    if(table.rows.length)table.replaceChildren();
    delete table.dataset.stamp;
    return;
  }
  // Keep existing coordinate cells as progress and measurements arrive.
  const stamp=[s.sha,n,pr.index,pr.rows?.length].join('.');
  if(table.dataset.stamp===stamp)return;
  table.dataset.stamp=stamp;
  const rows=new Map((pr.rows||[]).map(r=>[r.index,r.delta]));
  while(table.rows.length>p.points.length)table.deleteRow(-1);
  p.points.forEach((pt,i)=>{
    const tr=table.rows[i]||table.insertRow();
    tr.className=i<n?'visited':pt.index===pr.index?'current':'';
    [i+1,pt.index,...pt.xyz,pt.target_xyz[2],...(rows.get(pt.index)||['—','—','—'])].forEach((val,j)=>{
      const td=tr.cells[j]||tr.insertCell();
      if(td.textContent!==String(val))td.textContent=val;
    });
  });
}
let seq=0;
async function refresh() {
  const id=++seq;
  try {
    const s=await request('state');
    if(id!==seq)return;
    if(!state) {controls(s);state={...s,status:'loading'};draftKey=JSON.stringify(config());}
    if(s.sha!==state.sha){ $('confirmed').checked=false; reviewed=null; }
    if(s.status==='ready' && (state.status!=='ready' || s.sha!==state.sha) && draftKey===JSON.stringify(config())
          && Object.entries(s.config).every(([k,v])=>['speeds','accelerations'].includes(k)?
              Object.entries(v).every(([phase,value])=>config()[k][phase]===value):
              k==='pattern'?JSON.stringify(config()[k])===JSON.stringify(v):config()[k]===v)) reviewed=s.sha;
    if (s.status!=="executing") token=null;
    const changed=state.status!==s.status;
    state=s;connected=true;
    if(changed && !runningState(s.status)){
      configureDevices();
      if(s.preview && ['ready','blocked'].includes(s.status))$('image-source').value='route';
      equipmentPoll();
    }
    render();
  } catch(e) {
    connected=false; reviewed=null; localError=e.message; render(); showError('无法读取节点状态：'+e.message);
  }
}
async function send(name) {
  const data=config(), body={config:data,sha:reviewed,confirmed:$('confirmed').checked};
  if(name==='preview')draftKey=JSON.stringify(data);
  if(name==='acknowledge'){
    body.confirmed=$('stop-reviewed').checked;
    body.interruption=stopKey;
    $('stop-reviewed').checked=false;
  }
  posting=true;localError='';reviewed=null;$('confirmed').checked=false;render();
  try {
    const res=await request(name,body);
    if(res.token) token=res.token;
    seq++;
  } catch(e) {localError=e.message;}
  finally {posting=false;await refresh();}
}
$('preview').onclick=()=>send('preview');
$('use-calibration-pattern').onclick=()=>{
  customPattern=false;reviewed=null;$('confirmed').checked=false;localError='';displayPattern();render();
};
import('/calibration-assets/web/pattern-picker.js').then(({bindPatternPicker})=>{
  bindPatternPicker($('choose-pattern'),$('pattern'),{
    patternsURL:api+'patterns',previewURL:api+'pattern_preview',
    canApply:()=>!!state && connected && !posting && !runningState(state.status),
    notice:message=>{setText('pattern-source',message);}
  });
}).catch(error=>{localError='标定板选择器加载失败：'+error.message;render();});
$('inspect-rates').onclick=async()=>{
  const robot=$('robot').value;
  rateCheck=null;rateError='';inspecting=true;render();
  try{
    const profile=await request('rates',{robot});
    if(robot===$('robot').value)rateCheck={...profile,expires:performance.now()+60000};
  }catch(e){rateError=e.message;}
  finally{inspecting=false;render();}
};
$('confirmed').onchange=render;
$('execute').onclick=()=>send('execute');
$('stop').onclick=async()=>{
  token=null;
  try{await request('stop',{});await refresh();}catch(e){localError='停止未确认：'+e.message;render();}
};
$('image-source').onchange=render;
$('stop-reviewed').onchange=render;
$('acknowledge').onclick=()=>send('acknowledge');
function runningState(status){return ['previewing','executing','stopping','checking_stop'].includes(status);}
setInterval(equipmentPoll,3000);
stream();
import('/views.js').then(module=>module.start(()=>({state,equipment,choice:state?config():null,
    reviewed:state&&JSON.stringify(config())===draftKey}),setText,fetchChecked)).catch(e=>{
  setText('model-status','3D 暂不可用：'+e.message);
});
let heartbeatPending=null;
function heartbeatSessionEnded(snapshot,sha){
  if(!sha || snapshot.sha!==sha)return false;
  if(snapshot.status==='completed')return snapshot.progress?.stop_confirmed===true &&
    snapshot.progress?.pending!==true;
  if(snapshot.status==='rehearsed')return snapshot.mode==='sim';
  return ['failed','interrupted','stopping'].includes(snapshot.status);
}
async function heartbeat(){
  const owner=token;
  const sha=state?.sha;
  if(!owner || heartbeatPending===owner)return;
  heartbeatPending=owner;
  try {await request('heartbeat',{token:owner});}
  catch(e){
    if(token!==owner)return;
    let snapshot,lookupError='';
    try{snapshot=await request('state');}catch(failure){lookupError='；终态核对失败：'+failure.message;}
    // A normal completion can invalidate a heartbeat before the next state poll.
    // Check the same reviewed task, and never let an old reply retire a new owner.
    if(token!==owner)return;
    token=null;
    if(snapshot && heartbeatSessionEnded(snapshot,sha)){
      await refresh();
      return;
    }
    localError='执行心跳失败，未能确认本次任务已结束；请核实停止状态：'+e.message+lookupError;
    render();
  }finally{if(heartbeatPending===owner)heartbeatPending=null;}
}
setInterval(heartbeat,300);
window.addEventListener('pagehide',()=>{if(token)navigator.sendBeacon(api+'stop',new Blob(['{}'],{type:'application/json'}));});
async function poll(){await refresh();setTimeout(poll,450);}
poll();
