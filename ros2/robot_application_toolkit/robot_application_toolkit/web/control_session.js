// Browser control sessions shared by robot dashboards. Opening a page is read-only.
// A failed command is never replayed; a new user action is required after recovery.
export function createControlSession(feedback) {
  let controlToken = null;
  let acquiring = null;
  let renewing = false;
  let observedOwnedLease = false;
  let physicalGeneration = null;
  const controlOwner = `dashboard-${Array.from(crypto.getRandomValues(new Uint8Array(16)), b => b.toString(16).padStart(2, '0')).join('')}`;

  async function rawRequest(path, body, token = controlToken, keepalive = false) {
    const response = await fetch(path, {
      method: body === undefined ? 'GET' : 'POST',
      headers: {...(body === undefined ? {} : {'Content-Type': 'application/json'}),
        ...(token ? {'X-Control-Token': token} : {})},
      keepalive,
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    const data = await response.json().catch(() => ({}));
    if (!response.ok) {
      const detail = data.detail || data.error || response.statusText;
      throw new Error(typeof detail === 'string' ? detail : JSON.stringify(detail));
    }
    return data;
  }

  async function request(path, body) {
    if (body !== undefined && path === '/api/stop') {
      // A user stop relinquishes this page's ownership as well as motion.
      // Sending the owner's token would keep its lease alive in the controller.
      controlToken = null;
      return rawRequest(path, body, null);
    }
    if (body !== undefined && path !== '/api/stop' && !path.startsWith('/api/control/')) {
      if (!controlToken) {
        acquiring ||= rawRequest('/api/control/acquire', {owner: controlOwner, ttl_s: 3}, null)
          .then(lease => { controlToken = lease.token; }).finally(() => { acquiring = null; });
        await acquiring;
      }
    }
    return rawRequest(path, body);
  }

  async function beginStream({frequency, onAck, onEnd, onInput}) {
    // Only an explicit new gesture can acquire a lease. Neither a worker nor a
    // later sample is permitted to reacquire control after interruption.
    if (!controlToken) {
      acquiring ||= rawRequest('/api/control/acquire', {owner: controlOwner, ttl_s: 3}, null)
        .then(lease => { controlToken = lease.token; }).finally(() => { acquiring = null; });
      await acquiring;
    }
    const token = controlToken;
    let ended = false, resolve;
    const closed = new Promise(done => { resolve = done; });
    const workerURL = new URL('./realtime_worker.js', import.meta.url);
    workerURL.search = new URL(import.meta.url).search;
    const worker = new Worker(workerURL, {type: 'module'});
    worker.onmessage = ({data}) => {
      if (data.type === 'input' && !ended) onInput?.(data.armed);
      if (data.type === 'ack' && !ended) onAck(data.at);
      if (data.type === 'ended') {
        ended = true;
        if (controlToken === token) controlToken = null;
        resolve(data.stopError);
        onEnd(data.error || data.stopError);
        worker.terminate();
      }
    };
    worker.onerror = () => {
      ended = true;
      if (controlToken === token) controlToken = null;
      const finish = stopError => {
        resolve(stopError);
        onEnd(stopError || '实时发送线程异常，已结束本次控制');
        worker.terminate();
      };
      rawRequest('/api/control/release', {}, token, true).then(() => finish(), error => finish(error.message));
    };
    worker.postMessage({type: 'init', token, frequency});
    return {
      valid: () => !ended && controlToken === token,
      target(path, body) { if (!ended) worker.postMessage({type: 'target', target: {path, body}}); },
      rate(frequency) { if (!ended) worker.postMessage({type: 'rate', frequency}); },
      heartbeat() { if (!ended) worker.postMessage({type: 'heartbeat'}); },
      async end() {
        if (!ended) {
          ended = true;
          const stop = controlToken === token;
          if (stop) { controlToken = null; observedOwnedLease = false; }
          worker.postMessage({type: 'end', stop});
        }
        const error = await closed;
        if (error) throw new Error(error);
      },
    };
  }

  setInterval(async () => {
    if (!controlToken || renewing) return;
    renewing = true;
    const token = controlToken;
    try { await rawRequest('/api/control/renew', {ttl_s: 3}, token); }
    catch (error) {
      if (controlToken === token) {
        controlToken = null;
        feedback(`控制权已失效：${error.message}。检查状态后重新操作。`, 'error');
      }
    } finally { renewing = false; }
  }, 1000);

  window.addEventListener('pagehide', () => {
    if (controlToken) {
      rawRequest('/api/control/release', {}, controlToken, true).catch(() => {});
      controlToken = null;
    }
  });

  function observe(next) {
    // A button takeover or an external stop revokes the browser's token before
    // the next periodic renewal. A subsequent click must acquire a new session.
    const lease = next.control_lease;
    if (observedOwnedLease && lease && lease.owner !== controlOwner) controlToken = null;
    observedOwnedLease = Boolean(lease?.active && lease.owner === controlOwner);
    if (next.physical_teach?.pending && next.physical_teach.generation !== physicalGeneration) controlToken = null;
    physicalGeneration = next.physical_teach?.generation ?? null;
  }
  return {request, observe, beginStream};
}
