import { elem, factors, fixed } from './common.js';

export function paintRange(input) {
  const span = Number(input.max) - Number(input.min);
  if (span > 0) {
    const percent = (100 * (input.valueAsNumber - Number(input.min))) / span;
    input.style.setProperty('--fill', Math.max(0, Math.min(100, percent)) + '%');
  }
}

export function ratioControl(parent, id, label, description, max, initial, change) {
  const row = elem('div', undefined, 'ptp-speed');
  const input = elem('input'), output = elem('output');
  input.type = 'range';
  input.id = id;
  input.setAttribute('aria-label', description);
  input.min = 1;
  input.max = max;
  input.step = 1;
  function set(value) {
    input.value = value;
    paintRange(input);
    output.textContent = input.value + '%';
  }
  input.oninput = () => {
    set(input.value);
    change();
  };
  set(initial);
  row.append(elem('strong', label), input, output);
  parent.append(row);
  return { row, input, set };
}

// Keep the original per-direction defaults until the operator sets a ratio.
export function jointAcceleration(ui, parent, id, label, change = () => {}) {
  let chosen = false;
  const control = ratioControl(parent, id, label, label + ' AccJ', 100, 1, () => {
    chosen = true;
    change();
  });
  control.row.hidden = true;
  return {
    value: () => ui.has('joint_acceleration') && chosen ? control.input.valueAsNumber : undefined,
    update(defaultValue, busy) {
      control.row.hidden = !ui.has('joint_acceleration');
      control.input.disabled = !!busy;
      if (!chosen && Number.isFinite(defaultValue)) control.set(defaultValue);
    },
  };
}

// Editing always uses the model's nominal units. Workspace and path checks
// remain on the controller; never silently turn a typed value into a limit.
export function bounds(ui, tcp, i) {
  if (!tcp) {
    const { lower, upper } = ui.info.joint_limits[i];
    return [lower, upper].map(v => Number((v / factors[i]).toFixed(6)));
  }
  const tool = ui.state.frames?.tool?.position ?? [0, 0, 0];
  const radius = Math.ceil(400 + 1000 * Math.hypot(tool[0], tool[1]));
  if (i < 2) return [-radius, radius];
  if (i === 3) return [-360, 360];
  return bounds(ui, false, 2).map(z => z + tool[2] * 1000);
}

export function targetRow(parent, label, unit, id, rangeId) {
  const row = elem('div', undefined, 'point-row');
  const field = elem('input'), range = elem('input'), current = elem('output');
  const low = elem('small'), high = elem('small');
  field.type = 'number';
  field.step = 'any';
  field.required = true;
  field.id = id;
  field.autocomplete = 'off';
  field.setAttribute('aria-label', label + ' 目标 ' + unit);
  range.type = 'range';
  range.step = 'any';
  range.id = rangeId;
  range.setAttribute('aria-label', label + ' 目标滑块');
  row.append(elem('strong', label), current, field, elem('small', unit), low, range, high);
  parent.append(row);
  function limits([min, max]) {
    field.min = range.min = min;
    field.max = range.max = max;
    low.textContent = min + unit;
    high.textContent = max + unit;
  }
  function set(value) {
    range.value = field.value = fixed(value, 5);
    paintRange(range);
  }
  return { field, range, current, unit, limits, set };
}
