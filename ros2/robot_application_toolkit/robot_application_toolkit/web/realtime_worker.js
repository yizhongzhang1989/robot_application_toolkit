// A dedicated producer keeps network cadence independent of WebGL painting.
// A frozen/hidden UI cannot keep it alive: the gesture heartbeat expires in 500 ms.
let token, target, frequency = 30, lastHeartbeat = 0;
let timer, pending, ended = false, closing;
let inputSource, inputSequence, inputArmed = false;
async function spacemouseTarget() {
  const started = performance.now();
  const response = await fetch('/api/input/spacemouse', {cache: 'no-store', signal: AbortSignal.timeout(500)});
  const input = await response.json();
  if (ended) return null;
  if (!response.ok || !input.available || !Number.isFinite(input.age_s) ||
      input.age_s + (performance.now() - started) / 1000 >= input.timeout_s) {
    throw new Error('SpaceMouse 输入失效，请检查话题后重新开始');
  }
  if (inputSource === undefined) {
    inputSource = input.source;
    inputSequence = input.sequence;
    postMessage({type: 'input', armed: false});
    return null; // Require a new centered ROS sample after this explicit start.
  }
  if (input.source !== inputSource) throw new Error('SpaceMouse 输入中断或来源变化，请重新开始');
  if (!inputArmed) {
    if (input.sequence <= inputSequence || !input.neutral) return null;
    inputArmed = true;
    postMessage({type: 'input', armed: true});
  }
  return {path: '/api/stream/twist', body: {linear: input.linear, angular: input.angular, frame: 'base'}};
}
async function request(path, body) {
  const response = await fetch(path, {method: 'POST', headers: {'Content-Type': 'application/json', 'X-Control-Token': token},
    body: JSON.stringify(body), signal: AbortSignal.timeout(1500)});
  const data = await response.json();
  if (!response.ok) throw new Error(data.detail || data.error || response.statusText);
  return data;
}
async function end(stop = true, error = '') {
  if (closing) return closing;
  ended = true; clearTimeout(timer);
  closing = (async () => {
    let stopError;
    try {
      // Release is scoped to this token and atomically stops + invalidates it.
      // It cannot stop a new owner, and late packets using this token are refused.
      if (stop) await request('/api/control/release', {});
    } catch (e) { stopError = e.message; }
    if (pending) await pending.catch(() => {});
    postMessage({type: 'ended', error, stopError});
    close();
  })();
  return closing;
}
async function tick() {
  if (ended) return;
  if (performance.now() - lastHeartbeat > 500) { void end(true, '页面响应超时，实时控制已停止'); return; }
  const started = performance.now();
  if (target) {
    try {
      pending = (async () => {
        const sample = target.path === '/api/input/spacemouse' ? await spacemouseTarget() : target;
        if (!sample || ended) return null;
        return request(sample.path, sample.body);
      })();
      const result = await pending;
      if (result && !result.accepted) throw new Error(result.error || '实时目标被拒绝');
      if (ended) return;
      if (result) postMessage({type: 'ack', at: performance.timeOrigin + performance.now()});
    } catch (error) { if (!ended) void end(true, error.message); return; }
    finally { pending = null; }
  }
  if (!ended) timer = setTimeout(tick, Math.max(0, 1000 / frequency - (performance.now() - started)));
}
onmessage = ({data}) => {
  if (data.type === 'init') { token = data.token; frequency = data.frequency; lastHeartbeat = performance.now(); void tick(); }
  if (ended) return;
  if (data.type === 'target') target = data.target;
  if (data.type === 'rate') frequency = data.frequency;
  if (data.type === 'heartbeat') lastHeartbeat = performance.now();
  if (data.type === 'end') void end(data.stop);
};
