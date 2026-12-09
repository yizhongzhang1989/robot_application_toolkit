// Optional live gain editor. Metadata, axis count and units come from the driver.
// It neither enables the arm nor replays a rejected update.
export function createImpedanceSettings(container, request, notice) {
  let snapshot = null;
  const form = document.createElement('form');
  form.id = 'impedance-form';
  const fields = document.createElement('div');
  const status = document.createElement('p');
  status.id = 'impedance-status';
  const refresh = document.createElement('button');
  refresh.id = 'impedance-refresh'; refresh.type = 'button'; refresh.textContent = '读取参数';
  const apply = document.createElement('button');
  apply.id = 'impedance-apply'; apply.type = 'submit'; apply.textContent = '应用阻抗参数';
  form.append(fields, status, refresh, apply);
  container.append(form);

  async function load() {
    snapshot = await request('/api/settings');
    fields.replaceChildren();
    for (const [name, spec] of Object.entries(snapshot.fields)) {
      if (!name.startsWith('driver.impedance.')) continue;
      const section = document.createElement('fieldset');
      const legend = document.createElement('legend');
      legend.textContent = `${spec.label} · ${spec.unit}`;
      section.append(legend);
      snapshot.values[name].forEach((value, i) => {
        const label = document.createElement('label'); label.textContent = `J${i + 1} `;
        const input = document.createElement('input');
        input.type = 'number'; input.step = 'any'; input.required = true;
        input.min = String(spec.min); input.max = String(spec.max); input.value = String(value);
        input.dataset.parameter = name; input.dataset.axis = String(i);
        input.id = `impedance-${name.split('.').at(-1)}-${i}`;
        label.append(input); section.append(label);
      });
      fields.append(section);
    }
    status.textContent = `已读取修订 ${snapshot.revision}`;
  }
  refresh.onclick = () => load().catch(error => notice(error.message));
  form.onsubmit = async event => {
    event.preventDefault();
    if (!snapshot) return;
    const changes = {};
    fields.querySelectorAll('input').forEach(input => {
      (changes[input.dataset.parameter] ||= [])[Number(input.dataset.axis)] = Number(input.value);
    });
    apply.disabled = true;
    try {
      const result = await request('/api/settings', {changes, revision: snapshot.revision});
      snapshot = result;
      status.textContent = `已接受修订 ${result.revision}`;
    } catch (error) { notice(error.message); }
    finally { apply.disabled = false; }
  };
  return {
    load,
    observe(state) {
      if (!snapshot || !state.impedance) return;
      const data = state.impedance;
      status.textContent = `编辑修订 ${snapshot.revision} · 当前 ${data.revision} · 控制循环已应用 ${data.applied_revision ?? '—'}`;
    },
  };
}
