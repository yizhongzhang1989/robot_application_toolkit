/** Named TCP editing uses the same leased coordinate transaction as external clients. */
export function setupTcpEditor({request,feedback,quaternion,rpy}) {
  const panel=document.createElement('section'); panel.className='tcp-config-panel';
  panel.innerHTML=`<h3>TCP 配置</h3><p data-status>等待 TCP 配置</p>
    <div class="tcp-row"><select data-select aria-label="已定义 TCP"></select><button type="button" data-action="activate">选用 TCP</button><button type="button" data-action="read">读取配置</button></div>
    <label>名称<input data-name placeholder="例如 suction_tip" maxlength="64"></label>
    <div class="tcp-fields">${['X mm','Y mm','Z mm','Roll °','Pitch °','Yaw °'].map((label,i)=>`<label>${label}<input data-value="${i}" type="number" step="any" value="0"></label>`).join('')}</div>
    <div class="tcp-row"><button type="button" data-action="save">保存并选用</button><button type="button" data-action="export">导出 TCP 配置</button></div>
    <p>相对法兰定义。切换前停止运动；切换不会移动关节。flange 为保留的默认项。运行时修改需导出并写入启动配置才能在重启后保留。</p>`;
  const host=document.getElementById('frames')||document.querySelector('main');host.append(panel);
  const style=document.createElement('style');style.textContent='.tcp-config-panel{padding:20px;margin:18px 0;border:1px solid #d5dfe6;border-radius:12px;background:#fff;color:#203044;grid-column:1/-1}.tcp-config-panel h3{margin:0 0 10px}.tcp-config-panel p{font-size:13px;color:#617083}.tcp-row{display:flex;gap:8px;flex-wrap:wrap;margin:12px 0}.tcp-fields{display:grid;grid-template-columns:repeat(3,minmax(80px,1fr));gap:10px;margin-top:12px}.tcp-config-panel label{display:block;font-size:13px}.tcp-config-panel input{display:block;width:100%;margin-top:5px}.tcp-config-panel input,.tcp-config-panel select,.tcp-config-panel button{font:inherit;padding:8px;border:1px solid #bacbd8;border-radius:6px}.tcp-config-panel button{cursor:pointer;background:#eff5fa}.tcp-config-panel button:disabled{opacity:.45;cursor:default}';document.head.append(style);
  const select=panel.querySelector('[data-select]'), name=panel.querySelector('[data-name]'), values=[...panel.querySelectorAll('[data-value]')];
  const buttons=Object.fromEntries([...panel.querySelectorAll('[data-action]')].map(b=>[b.dataset.action,b]));
  let snapshot=null, current=null, pending=false, topology='';
  function fill(id) {
    const tool=snapshot?.tcp.definitions[id]; if(!tool)return;
    select.value=id; name.value=id==='flange'?'':id;
    const numbers=[...tool.position.map(v=>v*1000),...rpy(tool.orientation).map(v=>v*180/Math.PI)];
    values.forEach((input,i)=>input.value=Number(numbers[i].toFixed(6)));
  }
  async function run(action) {
    if(pending)return; pending=true;
    try { await action(); } catch(e) { feedback(e.message,'error'); }
    finally { pending=false; if(current)update(current); }
  }
  async function read() { snapshot=await request('/api/frames');fill(snapshot.tcp.active); }
  buttons.read.onclick=()=>run(read);
  select.onchange=()=>fill(select.value);
  buttons.activate.onclick=()=>run(async()=>{
    const result=await request('/api/frames',{tcp:{active:select.value},revision:snapshot.revision});
    snapshot=result;fill(result.tcp.active);feedback('已切换 TCP，关节保持目标未改变','success');
  });
  buttons.save.onclick=()=>run(async()=>{
    if(!/^[A-Za-z][A-Za-z0-9_-]{0,63}$/.test(name.value)||name.value==='flange')throw Error('请输入有效名称；flange 不可覆盖');
    if(values.some(v=>!v.value.trim()||!Number.isFinite(Number(v.value))))throw Error('请填写六个有限数值');
    const nums=values.map(v=>Number(v.value));
    const definition={position:nums.slice(0,3).map(v=>v/1000),orientation:quaternion(nums.slice(3).map(v=>v*Math.PI/180)),source:'operator_configuration'};
    const definitions={...snapshot.tcp.definitions,[name.value]:definition};
    snapshot=await request('/api/frames',{tcp:{mount_frame:snapshot.tcp.mount_frame,definitions,active:name.value},revision:snapshot.revision});
    fill(snapshot.tcp.active);feedback('TCP 配置已生效；可导出保存','success');
  });
  buttons.export.onclick=()=>run(async()=>{
    const frames=await request('/api/frames'),blob=new Blob([JSON.stringify({tcp:frames.tcp},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');
    a.href=url;a.download='tcp-configuration.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
  });
  function update(state) {
    current=state;const frames=state.frames;
    if(frames?.tcp) {
      const key=JSON.stringify(Object.keys(frames.tcp.definitions));
      if(key!==topology){topology=key;const previous=select.value;select.replaceChildren(...Object.keys(frames.tcp.definitions).map(id=>new Option(id,id)));select.value=previous||frames.tcp.active;}
      if(!snapshot){snapshot=structuredClone(frames);fill(frames.tcp.active);}
      panel.querySelector('[data-status]').textContent=`当前 ${frames.tcp.active} · 法兰 ${frames.tcp.mount_frame} · 坐标版本 ${frames.revision}${snapshot.revision!==frames.revision?' · 配置已改变，请重新读取':''}`;
    } else panel.querySelector('[data-status]').textContent='当前服务尚未提供命名 TCP 配置';
    const active=state.motion?.status==='running'||state.mode?.startsWith('servo_')||state.freedrive?.active||state.physical_teach?.active||state.ros2_control?.armed||state.ros2_control?.claimed||state.ros2_control?.stopping||state.operation?.active;
    for(const button of Object.values(buttons))button.disabled=pending||!frames?.tcp||!state.connected;
    buttons.save.disabled ||= active||snapshot?.revision!==frames?.revision;
    buttons.activate.disabled ||= active||snapshot?.revision!==frames?.revision;
  }
  return update;
}
