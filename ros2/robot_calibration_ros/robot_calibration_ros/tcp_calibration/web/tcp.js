'use strict';
const $ = id => document.getElementById(id);
let state = null, busy = false, polling = false, previewBusy = false;
const mm = value => (value * 1000).toFixed(3);
const escapeText = text => String(text ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
function error(message) { $('error').textContent = message || ''; $('error').hidden = !message; }
async function request(path, body) {
  const response = await fetch('/api/tcp/' + path, body === undefined ? {} : {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({request_id:crypto.randomUUID(), session_id:state?.selected?.id, ...body})});
  const value = await response.json();
  if (!response.ok) throw Error(value.error || '请求失败');
  return value;
}
function options(id, items, empty) {
  const select = $(id), previous = select.value;
  const html = `<option value="">${empty}</option>` + items.map(v => `<option value="${escapeText(v.id)}">${escapeText(v.name || v.id)}</option>`).join('');
  if (select.innerHTML !== html) { select.innerHTML = html; select.value = previous; }
}
const yaw = matrix => (Math.atan2(matrix[1][0], matrix[0][0])*180/Math.PI).toFixed(1);
let lastSelection, lastConnection;
function showScaraFeedback(view) {
  const m = view?.flange_to_base;
  const reason = view?.stationary_error || view?.error;
  $('scara-feedback').textContent = m && view.scara ?
    `法兰 Z ${mm(m[2][3])} mm · 总腕角 ${yaw(m)}° · ${reason || '可对针采样'}` : reason || '请先连接机器人';
  $('scara-feedback').className = m && !reason ? 'good' : 'muted';
}
function render() {
  const s = state.selected, solution = state.solution, validation = s?.validation;
  $('mode').textContent = state.mode === 'hardware' ? '硬件反馈 · 手动对针' : '仿真反馈 · 软件验证';
  options('robot', state.robots, '选择机器人'); options('camera', state.cameras, '不使用观察相机'); options('sessions', state.sessions, '选择历史会话');
  if (lastConnection !== state.connection.robot_id || lastSelection !== s?.id) {
    lastConnection = state.connection.robot_id;
    lastSelection = s?.id;
    $('aligned').checked = false;
    if (lastConnection) $('robot').value = lastConnection;
    if (s?.scara) {
      $('pin-z').value = s.scara.reference_z_m * 1000;
      $('height-source').value = s.scara.height_source;
      $('tool').value = s.tool_id;
      $('setup').value = s.setup_id;
      $('name').value = s.name;
    }
  }
  if (!$('robot').value && state.robots.length === 1) $('robot').value = state.robots[0].id;
  const chosen = state.robots.find(r=>r.id===$('robot').value);
  const connected = !!chosen && chosen.id===state.connection.robot_id;
  const scara = connected ? state.view.scara : !!chosen?.scara;
  $('method').value = scara ? 'scara' : 'spatial';
  for(const id of ['scara-height','scara-guide','scara-limits']) $(id).hidden = !scara;
  $('spatial-guide').hidden = $('capture-help').hidden = scara;
  $('sampling-mode').textContent = scara ? 'SCARA 使用固定针尖，退出拖动并停稳后记录。' : '多轴可以在拖动时记录，无需退出拖动或释放控制权。';
  $('flange-heading').textContent = s?.scara ? '法兰 XYZ (mm) / R (°)' : '法兰位置 mm';
  if(scara) showScaraFeedback(connected ? state.view : null);
  const feedback = state.robot_state;
  $('feedback').textContent = state.error || (feedback ? `${state.connection.robot_id} · ${feedback.mode} · 实测 TCP：${feedback.tcp_pose.position.map(mm).join(', ')} mm` : '尚未连接');
  $('session').textContent = s ? `${s.name} · 工具 ${s.tool_id} · 针尖批次 ${s.setup_id}` : '请选择会话';
  if(s?.scara) $('session').textContent += ` · 针尖 Z ${mm(s.scara.reference_z_m)} mm · ${s.scara.height_source}`;
  const fits = s?.samples.filter(v => v.role === 'fit' && !v.excluded) || [];
  const checks = s?.samples.filter(v => v.role === 'validation' && !v.excluded && v.solution_id === solution?.id) || [];
  $('count').textContent = `${fits.length} 拟合 / ${checks.length} 当前解验证`;
  for (const id of ['connect','camera-connect','create','open']) $(id).disabled = busy;
  $('create').disabled = busy || !connected || !feedback || !$('setup-confirm').checked ||
    !$('tool').value.trim() || !$('setup').value.trim() ||
    (scara && (!$('pin-z').value || !$('pin-z').validity.valid || !$('height-source').value.trim()));
  $('capture-fit').disabled = busy || !connected || !s || !feedback || !!state.error ||
    !!state.view.stationary_error || !$('aligned').checked;
  $('capture-validation').disabled = $('capture-fit').disabled || !solution;
  $('solve').disabled = busy || fits.length < (s?.scara ? 3 : 4);
  $('validate').disabled = busy || !solution || checks.length < 3;
  $('export').disabled = busy || !s;
  const errors = new Map();
  for (const result of [solution, validation]) result?.sample_ids.forEach((id, i) => errors.set(id, result.errors_m[i]));
  $('samples').innerHTML = (s?.samples || []).map((sample, index) => `<tr class="${sample.excluded?'excluded':''}"><td>${index+1} · ${sample.role==='fit'?'拟合':'验证'}${sample.excluded?'（已排除）':''}</td><td>${sample.flange_to_base.slice(0,3).map(row=>mm(row[3])).join('<br>')}${s.scara?'<br>R '+yaw(sample.flange_to_base)+'°':''}</td><td>${errors.has(sample.id)?mm(errors.get(sample.id)):'—'}</td><td>${escapeText(sample.exclusion_reason || sample.note)}${sample.preview?`<br><a target="_blank" rel="noopener" href="/tcp-records/${encodeURIComponent(s.id)}/${encodeURIComponent(sample.preview.image)}">观察原图</a>`:''}</td><td>${sample.excluded?'':`<button data-exclude="${escapeText(sample.id)}" ${busy?'disabled':''}>排除</button>`}</td></tr>`).join('');
  if (!solution) { $('result').innerHTML = scara ? '<p>SCARA：至少三个分散的拟合腕角，针尖高度取自创建会话时的实测基准。</p>' : '<p class="muted">至少四个有效拟合姿态，且需要充分的多轴旋转。新增或排除拟合记录后需要重新求解。</p>'; return; }
  $('result').innerHTML = `<p><strong>TCP 相对法兰位置：</strong><br>${solution.tcp_position_in_flange_m.map(mm).join(', ')} mm</p><p>拟合 RMS ${mm(solution.rms_m)} mm · 最大 ${mm(solution.max_m)} mm<br>${s.scara ? 'XY 秩 2/2 · 针尖 Z '+mm(s.scara.reference_z_m)+' mm · '+escapeText(solution.height_source) : '条件数 '+solution.condition_number.toFixed(2)+' · 位置秩 '+solution.rank+'/3'}</p><p class="muted">${validation?`独立验证误差：RMS ${mm(validation.rms_m)} mm，最大 ${mm(validation.max_m)} mm`:'尚未完成当前解的独立验证'}</p><p>是否接受以上误差，由你根据使用要求判断。</p><p><strong>工具方向未标定；候选未写入控制器。</strong></p><details><summary>查看候选工具坐标（m / xyzw）</summary><pre>${escapeText(JSON.stringify(solution.candidate_tool,null,2))}</pre></details>`;
}
async function refresh() { if (polling) return; polling=true; try { state=await request('state'); render(); } catch(e) { error(e.message); } finally { polling=false; } }
async function perform(action, payload) { if(busy)return; busy=true; error(''); if(state)render(); try { await request(action,payload); } catch(e) { error(e.message); } finally { busy=false; await refresh(); } }
$('connect').onclick = () => perform('connect',{robot_id:$('robot').value});
$('camera-connect').onclick = () => { $('preview').hidden=true; perform('camera',{camera_id:$('camera').value || null}); };
$('robot').onchange = () => {
  $('aligned').checked = $('setup-confirm').checked = false;
  $('pin-z').value = $('height-source').value = '';
  if(state) render();
};
for(const id of ['setup-confirm','tool','setup','pin-z','height-source']) $(id).oninput = () => state && render();
$('create').onclick = () => perform('create',{scara:$('method').value==='scara'?{reference_z_m:$('pin-z').valueAsNumber/1000,height_source:$('height-source').value}:null,robot_id:$('robot').value,name:$('name').value,tool_id:$('tool').value,setup_id:$('setup').value,setup_confirmed:$('setup-confirm').checked});
$('open').onclick = () => perform('select',{id:$('sessions').value,setup_confirmed:$('setup-confirm').checked});
$('aligned').onchange = () => state && render();
for (const role of ['fit','validation']) $('capture-'+role).onclick = async () => { const confirmed=$('aligned').checked; $('aligned').checked=false; await perform('capture',{role,alignment_confirmed:confirmed,note:$('note').value}); };
$('solve').onclick = () => perform('solve',{}); $('validate').onclick = () => perform('validate',{});
$('samples').onclick = event => { const id=event.target.dataset.exclude; if(!id)return; const reason=prompt('记录排除原因（原始数据仍保留）'); if(reason)perform('exclude',{sample_id:id,reason}); };
$('export').onclick = async () => { try { const result=await request('export'), blob=new Blob([JSON.stringify(result,null,2)],{type:'application/json'}), url=URL.createObjectURL(blob), a=document.createElement('a'); a.href=url; a.download=`tcp-${result.session.id}.json`; a.click(); setTimeout(()=>URL.revokeObjectURL(url),1000); } catch(e) { error(e.message); } };
setInterval(refresh,1000);
setInterval(async()=>{if(previewBusy || !state?.connection.camera_id)return; previewBusy=true; try { const frame=await request('live'); $('preview').src=frame.image; $('preview').hidden=false; $('camera-status').textContent=`${frame.camera_id} · ${new Date(frame.timestamp*1000).toLocaleTimeString()} · 仅作对准观察`; } catch(e) { $('preview').hidden=true; $('camera-status').textContent=e.message; } finally { previewBusy=false; }},600);
refresh();

let scene = null, sceneLoading = false, viewBusy = false;
async function refreshView() {
  if(viewBusy || !state?.connection.robot_id)return;
  viewBusy=true;
  try {
    const response=await fetch('/api/tcp/view',{signal:AbortSignal.timeout(2000)});
    if(!response.ok)throw Error('3D 状态暂时不可用');
    const view=await response.json();
    if(view.robot.id!==state.connection.robot_id)return;
    if(view.scara && view.robot.id===$('robot').value) showScaraFeedback(view);
    if(!scene && !sceneLoading && view.robot.model_url) {
      sceneLoading=true;
      try {
        const {TcpScene}=await import('/tcp-assets/tcp_scene.js');
        scene=new TcpScene($('tcp-canvas'),$('tcp-scene'),message=>$('scene-status').textContent=message);
        $('reset-view').onclick=()=>scene.reset();
        $('focus-tcp').onclick=()=>scene.focusTcp();
      } finally { sceneLoading=false; }
    }
    if(scene)scene.updateTcp(view,state.selected,state.solution);
    else $('scene-status').textContent=view.model_error || '该机器人未提供 3D 模型，仍可记录标定姿态';
  } catch(e) { scene?.invalidate(); $('scene-status').textContent='3D 显示不可用：'+e.message; }
  finally { viewBusy=false; }
}
setInterval(refreshView,200);
