// Gesture-driven production of the existing leased servo commands. There is at
// most one sample in flight; mouse events replace a target, never form a queue.
export function createRealtimeControls({session, getState, feedback}) {
  const panel = document.createElement('section');
  panel.id = 'realtime-panel';
  panel.className = 'realtime-panel';
  panel.hidden = true;
  panel.setAttribute('aria-label', '实时运动控制');
  panel.innerHTML = `
    <div class="realtime-heading"><strong>实时控制</strong>
      <label>操作 <select id="realtime-mode" aria-label="实时控制方式">
        <option value="off">关闭</option><option value="joints">关节滑块</option>
        <option value="translate">TCP 平移</option><option value="rotate">TCP 旋转</option>
        <option value="spacemouse" disabled>SpaceMouse（等待输入）</option>
      </select></label>
      <label>滑块范围 <select id="realtime-range" aria-label="实时关节滑块范围"><option value="10">当前位置 ±10°</option><option value="full">全行程</option></select></label>
      <label>发送频率 <input id="realtime-rate" type="number" min="10" max="100" step="1" value="30" aria-label="实时控制发送频率"> Hz</label>
    </div>
    <p id="realtime-status" role="status">使能后选择操作方式，按住拖动；松开保持。</p>
    <button id="realtime-spacemouse" hidden>开始 SpaceMouse</button>
    <span id="realtime-spacemouse-status"></span>
    <div id="realtime-joints" class="realtime-joints" hidden></div>
    <div class="realtime-footer"><span id="realtime-measured-rate">已确认 0 Hz</span><span>TCP 使用基座坐标系 · 平移箭头 / 旋转圆环 · Esc 停止</span></div>`;
  document.querySelector('.viewer-card').append(panel);
  const mode = panel.querySelector('#realtime-mode');
  const rate = panel.querySelector('#realtime-rate');
  const range = panel.querySelector('#realtime-range');
  const status = panel.querySelector('#realtime-status');
  const jointPanel = panel.querySelector('#realtime-joints');
  const measuredRate = panel.querySelector('#realtime-measured-rate');
  const spaceButton = panel.querySelector('#realtime-spacemouse');
  const spaceStatus = panel.querySelector('#realtime-spacemouse-status');
  const spaceOption = mode.querySelector('[value="spacemouse"]');
  let spaceAvailable = false;
  let viewer, transform, target;
  let information, names = [], sliders = [];
  let gesture = null, stopping = false, lastFeedback = 0;
  let acknowledged = [];
  let frequency = 30;

  // Reassigning even an unchanged option attribute/text can rebuild an open
  // native select popup (particularly in Firefox). Feedback is not a render
  // event: commit DOM changes only when the represented value changes.
  function display(element, property, value) {
    if (element[property] !== value) element[property] = value;
  }

  function healthy() {
    const s = getState();
    return s?.connected && s.enabled && !s.errors?.length && !s.physical_teach?.active &&
      !s.physical_teach?.pending && !s.freedrive?.active && !s.operation?.active &&
      performance.now() - lastFeedback < 300 && (s.feedback_age || 0) < .2;
  }
  function available() {
    const s = getState();
    return healthy() && !stopping && !s.motion?.status?.match(/^running$/) &&
      (!s.mode?.startsWith('servo_') || Boolean(gesture));
  }
  function resetTarget() {
    const s = getState();
    if (!s || gesture) return;
    sliders.forEach((input, i) => {
      const q = s.positions[i] * 180 / Math.PI;
      const limit = information.joint_limits[i];
      input.min = String(Math.max(limit.lower * 180 / Math.PI, range.value === 'full' ? -Infinity : q - 10));
      input.max = String(Math.min(limit.upper * 180 / Math.PI, range.value === 'full' ? Infinity : q + 10));
      input.value = String(q);
      input.nextElementSibling.textContent = `${(s.positions[i] * 180 / Math.PI).toFixed(2)}°`;
    });
    if (target && s.tcp_pose) {
      target.position.fromArray(s.tcp_pose.position);
      target.quaternion.fromArray(s.tcp_pose.orientation);
      target.updateMatrixWorld();
    }
  }
  function refresh() {
    const ready = available();
    display(mode, 'disabled', !information || stopping || Boolean(gesture));
    display(range, 'disabled', mode.disabled);
    display(spaceOption, 'disabled', !spaceAvailable || !information?.capabilities?.includes('servo_twist'));
    display(spaceButton, 'hidden', mode.value !== 'spacemouse');
    display(spaceButton, 'disabled', stopping || (!gesture && (!ready || spaceOption.disabled)));
    display(spaceButton, 'textContent', gesture?.kind === 'spacemouse' ? '停止 SpaceMouse' : '开始 SpaceMouse');
    sliders.forEach(input => display(input, 'disabled', !ready || mode.value !== 'joints'));
    display(jointPanel, 'hidden', mode.value !== 'joints');
    if (viewer) viewer.renderer.shadowMap.enabled = mode.value === 'off';
    if (transform) {
      const active = ['translate', 'rotate'].includes(mode.value);
      transform.enabled = active && ready;
      transform.getHelper().visible = active && healthy();
      if (active && transform.mode !== mode.value) transform.setMode(mode.value);
    }
  }
  async function finish(message = '已停止实时控制并保持') {
    const current = gesture;
    if (!current) return;
    gesture = null;
    stopping = true;
    if (viewer) viewer.controls.enabled = true;
    if (transform) { transform.dragging = false; transform.axis = null; }
    refresh();
    try {
      const lease = current.lease || await current.opening;
      // Stop immediately, without waiting behind a slow sample. The revoked
      // token fences that sample. Do not start a new gesture until it settles.
      await lease.end();
      status.textContent = message;
    } catch (error) {
      status.textContent = `保持确认失败：${error.message}`;
      feedback(status.textContent, 'error');
    } finally {
      stopping = false;
      acknowledged = [];
      resetTarget();
      refresh();
    }
  }
  async function begin(kind) {
    if (gesture || !available() || mode.value === 'off') return false;
    const s = getState();
    const current = {kind, positions: [...s.positions], pose: structuredClone(s.tcp_pose),
      frameRevision: s.frames?.revision, readySeen: false, changed: false};
    gesture = current;
    acknowledged = [];
    refresh();
    current.opening = session.beginStream({frequency,
      onInput(armed) {
        if (gesture === current) status.textContent = armed ? 'SpaceMouse 控制中 · 回中保持 · Esc 停止' : '请将 SpaceMouse 回中后操作';
      },
      onAck(at) { if (gesture === current) acknowledged.push(at); },
      onEnd(error) {
        if (gesture === current) {
          if (error) feedback(error, 'error');
          void finish(error || '实时控制已结束');
        }
      },
    });
    try {
      current.lease = await current.opening;
      if (gesture !== current) return false;
      status.textContent = kind === 'spacemouse' ? '请将 SpaceMouse 回中后操作' : '正在实时控制 · 松开保持';
      if (kind === 'spacemouse') current.lease.target('/api/input/spacemouse', {});
      if (current.changed) updateTarget(current);
      return true;
    } catch (error) {
      if (gesture === current) {
        gesture = null;
        feedback(error.message, 'error');
        status.textContent = error.message;
        if (transform) transform.dragging = false;
        if (viewer) viewer.controls.enabled = true;
        resetTarget(); refresh();
      }
      return false;
    }
  }
  function updateTarget(current) {
    if (!current.lease || gesture !== current) return;
    const path = current.kind === 'joints' ? '/api/stream/joints' : '/api/stream/tcp';
    const body = current.kind === 'joints' ? {positions: [...current.positions]} : {pose: structuredClone(current.pose), frame: 'base'};
    current.lease.target(path, body);
  }
  function configure(info) {
    information = info;
    const supported = info?.capabilities?.includes('servo_joints') && info?.capabilities?.includes('servo_pose');
    panel.hidden = !supported;
    if (!supported) return;
    const minimum = Math.max(10, Math.ceil(2 / (info.stream_timeout || .2)));
    rate.min = String(minimum);
    frequency = Math.max(minimum, frequency); rate.value = String(frequency);
    if (JSON.stringify(names) === JSON.stringify(info.joint_names)) return;
    names = [...info.joint_names];
    jointPanel.replaceChildren(); sliders = [];
    names.forEach((name, i) => {
      const label = document.createElement('label'); label.className = 'realtime-joint';
      const caption = document.createElement('span'); caption.textContent = `J${i + 1}`;
      const input = document.createElement('input'); input.type = 'range'; input.id = `realtime-joint-${i}`;
      input.min = String(info.joint_limits[i].lower * 180 / Math.PI);
      input.max = String(info.joint_limits[i].upper * 180 / Math.PI);
      input.step = '0.01'; input.setAttribute('aria-label', `${name} 实时目标角度，度`);
      const value = document.createElement('output');
      input.addEventListener('pointerdown', event => {
        if (event.button !== 0 || !available()) return;
        input.setPointerCapture(event.pointerId);
        void begin('joints');
      });
      input.addEventListener('keydown', event => {
        if (!['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'Home', 'End', 'PageUp', 'PageDown'].includes(event.key)) return;
        // A held key may keep generating events after an external stop. Only
        // a fresh physical press can start a new gesture and acquire control.
        if (event.repeat) { if (!gesture) event.preventDefault(); return; }
        void begin('joints');
      });
      input.addEventListener('keyup', () => void finish());
      input.addEventListener('blur', () => void finish());
      input.addEventListener('input', () => {
        if (!gesture || gesture.kind !== 'joints') return;
        gesture.positions[i] = Number(input.value) * Math.PI / 180;
        gesture.changed = true;
        updateTarget(gesture);
        value.textContent = `${Number(input.value).toFixed(2)}°`;
      });
      input.addEventListener('lostpointercapture', () => void finish());
      label.append(caption, input, value); jointPanel.append(label); sliders.push(input);
    });
    resetTarget(); refresh();
  }
  async function setViewer(v) {
    // Keep joint controls and feedback independent of missing 3D assets.
    const THREE = await import('three');
    const {TransformControls} = await import('./TransformControls.js');
    viewer = v;
    target = new THREE.Object3D(); viewer.scene.add(target);
    transform = new TransformControls(viewer.camera, viewer.renderer.domElement);
    transform.setSpace('world'); transform.setSize(.75); transform.attach(target);
    viewer.scene.add(transform.getHelper());
    transform.addEventListener('dragging-changed', event => {
      viewer.controls.enabled = !event.value;
      if (event.value) {
        if (!available() || !['translate', 'rotate'].includes(mode.value)) { transform.dragging = false; return; }
        void begin('tcp');
      } else void finish();
    });
    transform.addEventListener('objectChange', () => {
      if (gesture?.kind !== 'tcp') return;
      gesture.pose = {position: target.position.toArray(), orientation: target.quaternion.toArray()};
      gesture.changed = true;
      updateTarget(gesture);
    });
    // Expose the semantic target as a diagnostic, not a second command path.
    viewer.realtimeTarget = target;
    viewer.realtimeTransform = transform;
    resetTarget(); refresh();
  }
  mode.addEventListener('change', () => { void finish(); resetTarget(); refresh(); });
  spaceButton.addEventListener('click', () => {
    if (gesture?.kind === 'spacemouse') void finish();
    else if (spaceAvailable && mode.value === 'spacemouse') void begin('spacemouse');
  });
  async function pollSpaceMouse() {
    try {
      const response = await fetch('/api/input/spacemouse', {cache: 'no-store', signal: AbortSignal.timeout(1000)});
      if (response.status === 404) { display(spaceOption, 'hidden', true); return; }
      const input = await response.json();
      spaceAvailable = response.ok && input.available;
      display(spaceOption, 'textContent', spaceAvailable ? 'SpaceMouse' : 'SpaceMouse（等待输入）');
      display(spaceStatus, 'textContent', `${input.topic || '/spacenav/joy'} · ${spaceAvailable ? 'SpaceMouse 已连接' : '等待 SpaceMouse 输入'}`);
    } catch { spaceAvailable = false; display(spaceStatus, 'textContent', 'SpaceMouse 输入连接中断'); }
    refresh();
    setTimeout(pollSpaceMouse, 500);
  }
  void pollSpaceMouse();
  range.addEventListener('change', resetTarget);
  rate.addEventListener('change', () => {
    const next = Number(rate.value);
    if (!Number.isInteger(next) || next < Number(rate.min) || next > 100) {
      rate.value = String(frequency);
      status.textContent = `频率须为 ${rate.min}–100 Hz 的整数`; return;
    }
    frequency = next;
    gesture?.lease?.rate(next);
  });
  window.addEventListener('pointerup', () => { if (gesture?.kind !== 'spacemouse') void finish(); });
  window.addEventListener('pointercancel', () => { if (gesture?.kind !== 'spacemouse') void finish('拖动已取消并保持'); });
  window.addEventListener('blur', () => void finish('窗口失焦，已停止实时控制'));
  window.addEventListener('pagehide', () => void finish());
  document.addEventListener('visibilitychange', () => { if (document.hidden) void finish('页面隐藏，已停止实时控制'); });
  document.addEventListener('keydown', event => { if (event.key === 'Escape') void finish(); });
  document.addEventListener('click', event => {
    if (event.target.closest('#stop, #disable, #enable, #freedrive-toggle, [data-workspace], [data-tab], #execute-joints, #execute-tcp, #execute-arc')) void finish();
  }, true);
  setInterval(() => {
    if (gesture && (!healthy() || (gesture.lease && !gesture.lease.valid()))) void finish('反馈或控制权失效，实时控制已停止');
    if (gesture && healthy()) gesture.lease?.heartbeat();
    acknowledged = acknowledged.filter(t => t > Date.now() - 1500);
    const recent = acknowledged;
    const hz = recent.length > 1 ? (recent.length - 1) * 1000 / (recent.at(-1) - recent[0]) : 0;
    display(measuredRate, 'textContent', `已确认 ${hz.toFixed(1)} Hz / 设置 ${frequency} Hz`);
  }, 50);
  return {
    configure, setViewer,
    disconnected() { lastFeedback = 0; void finish('连接中断，实时控制已停止'); refresh(); },
    observe(next) {
      lastFeedback = performance.now();
      if (gesture) {
        if (next.command_ready) gesture.readySeen = true;
        if (!healthy() || next.frames?.revision !== gesture.frameRevision ||
          (gesture.readySeen && next.command_ready === false)) void finish('机器人状态变化，实时控制已停止');
      } else resetTarget();
      refresh();
    },
  };
}
