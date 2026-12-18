export const $ = (id) => document.getElementById(id);
export const $$ = (selector) => [...document.querySelectorAll(selector)];
export const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
export const rad = Math.PI / 180;
export const factors = [rad, rad, 0.001, rad];
export const axisLabels = ['J1', 'J2', 'J3', 'J4'];
export const cartLabels = ['X', 'Y', 'Z', 'R'];
export const round = (n) => Math.round(n * 1e6) / 1e6;
export const roundDisplay = value => Number(value.toFixed(4));
export const native = (q) => q.map((v, i) => round(v / factors[i]));
export const si = (v) => v.map((x, i) => x * factors[i]);
export const yaw = (p) => {
  const [, , z, w] = p.orientation;
  return 2 * Math.atan2(z, w);
};
export const xyzr = (p) => [...p.position.map((x) => round(x * 1000)), round(yaw(p) / rad)];
export const pose = (v) => ({
  position: v.slice(0, 3).map((x) => x / 1000),
  orientation: [0, 0, Math.sin((v[3] * rad) / 2), Math.cos((v[3] * rad) / 2)],
});
export const fixed = (n, precision = 3) => (Number.isFinite(n) ? n.toFixed(precision) : '—');

export function alarmText(alarm) {
  const text = alarm?.message || '控制器报警 · 正在读取报警码';
  // The web process may be connected to a driver that only reports raw codes.
  return alarm?.groups?.[0]?.includes(18) && !text.includes('目标位置触发关节限位')
    ? text + '：目标位置触发关节限位，请重新选取运动点位' : text;
}

export function extensionHint(start, end) {
  if (!Number.isFinite(start?.[1]) || !Number.isFinite(end?.[1])) return '';
  // Two 200 mm links. The greatest radial reach on a straight line is
  // at one of its endpoints. This is guidance, not a motion restriction.
  const atStart = Math.abs(start[1]) <= Math.abs(end[1]);
  const bend = Math.abs(atStart ? start[1] : end[1]);
  const margin = 400 * (1 - Math.cos(bend / 2));
  if (margin > 1) return '';
  const tip = atStart ? '可先用关节定位收肘，再重新核对 TCP 目标。' : '建议将终点向内调整。';
  return (atStart ? '起点' : '终点') + '距完全伸直仅 ' + fixed(margin, 2) + ' mm。' + tip;
}

export function driverFailure(state) {
  const fault = state?.last_fault;
  if (!fault) return null;
  if (!fault.motion_id) {
    const jog = fault.driver_failure ?? state.firmware_motion;
    return jog?.jog_axis && jog.id === fault.firmware_id && jog.status === 'aborted' ? jog : null;
  }
  if (fault.driver_failure) return fault.driver_failure;
  const task = state.firmware_motion;
  const ticket = fault.firmware_id ?? fault.feedback?.firmware_motion?.id;
  return ticket && task?.id === ticket && task.status === 'aborted' &&
    state.last_motion?.id === fault.motion_id ? task : null;
}

// Keep exact driver evidence in the diagnostics export. Main controls need an
// actionable explanation, not a pybind traceback or local filesystem paths.
export function faultSummary(reason) {
  if (/source_timestamp_frozen|source_timestamp_gap|source_timestamp_reversed/.test(String(reason)))
    return '设备反馈时间戳冻结或跳变，请核对诊断页的设备间隔和接收间隔';
  const message = String(reason || '');
  const rejected = message.match(/(DisableRobot|ResetRobot|EnableRobot|ClearError) rejected: ErrorID=(-?\d+)/i);
  if (rejected) {
    const action = { disablerobot: '失能', resetrobot: '停止', enablerobot: '使能', clearerror: '清除报警' }[rejected[1].toLowerCase()];
    return '控制器拒绝' + action + '（ErrorID=' + rejected[2] + '），请核对实际状态和报警码';
  }
  if (/outside the permitted travel path/i.test(message)) return '起点变化，当前路径超出允许范围，请同步关节位置';
  if (/feedback timestamp|backlog|feedback age|source stamp|time discontinuity|time jump/i.test(message))
    return '反馈时间异常或积压';
  if (/identity|takeover|physical control|manual control/i.test(message)) return '设备身份变化或现场接管';
  if (/Healthy fresh feedback required before tuning/i.test(message)) return '底层故障锁定，尚未接受恢复请求';
  if (/connection|feedback (closed|lost)|stale|disconnect/i.test(message)) return '反馈中断或过期';
  if (/heartbeat/i.test(message)) return '后台心跳已失效';
  if (/outside.*envelope/i.test(message)) return '目标超出当前可用的调试范围';
  if (/arrival tolerance|settling tolerance/i.test(message)) return '目标距离未超出到位容差，请调整步长';
  return (
    message
      .split(/\r?\n|\s+At:|\s+File "/, 1)[0]
      .trim()
      .slice(0, 150) || '未取得有效回复'
  );
}

// feedback_issue may refer to a different burst, even a previous connection.
// Only use the measurement that actually triggered this fault.
export function frozenAtFault(fault) {
  const frame = fault?.feedback, issue = frame?.feedback_issue;
  if (issue?.reason === 'source_timestamp_frozen' &&
      fault.reason?.includes('source_timestamp_frozen') &&
      issue.source_ms === frame.timestamp_ms && Number.isFinite(issue.freeze_ms) && issue.freeze_ms > 0)
    return issue;
  return null;
}

export function elem(tag, text, className) {
  const node = document.createElement(tag);
  if (text !== undefined) node.textContent = text;
  if (className) node.className = className;
  return node;
}

export function download(name, content, type = 'application/json') {
  const blob = new Blob([typeof content === 'string' ? content : JSON.stringify(content, null, 2)], { type });
  const a = elem('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1500);
}

export function number(field) {
  if (!field.value.trim() || !Number.isFinite(field.valueAsNumber) || !field.reportValidity())
    throw Error('请填写完整且在允许范围内的数值');
  return field.valueAsNumber;
}
export function fields(id, labels = cartLabels) {
  const inputs = labels.map((name, i) => {
    const unit = labels === axisLabels ? (i === 2 ? 'mm' : '°') : i === 3 ? '°' : 'mm';
    const label = elem('label', name + ' / ' + unit),
      input = elem('input');
    input.id = id + '-' + i;
    input.type = 'number';
    input.step = 'any';
    input.required = true;
    input.autocomplete = 'off';
    input.setAttribute('aria-label', name + ' ' + unit);
    label.append(input);
    return label;
  });
  $(id).replaceChildren(...inputs);
  return inputs.map((l) => l.lastElementChild);
}
export function fill(fields, values) {
  fields.forEach((el, i) => {
    el.value = values ? round(values[i]) : '';
  });
}
export function details(pairs) {
  const dl = elem('dl');
  for (const [name, value] of pairs) {
    const row = elem('div');
    row.append(elem('dt', name), elem('dd', value ?? '—'));
    dl.append(row);
  }
  return dl;
}
export async function request(path, body) {
  const options = {
    method: body === undefined ? 'GET' : 'POST',
    cache: 'no-store',
    signal: AbortSignal.timeout(body === undefined ? 4000 : 8000),
  };
  if (body !== undefined) {
    options.headers = { 'Content-Type': 'application/json' };
    options.body = JSON.stringify(body);
  }
  const response = await fetch('/api/' + path, options);
  const data = await response.json().catch(() => null);
  if (!response.ok) throw Error(data?.detail || data?.error || response.statusText);
  return data;
}

// Local UI invalidation only. Closing a page never sends a command.
export class Session {
  generation = 0;
  modeChange = false;
  drop() {
    this.generation++;
  }
  async hardwarePower(enable, confirm) {
    this.drop();
    this.modeChange = true;
    try {
      const result = enable ? await this.post('enable', { workspace_confirmed: true })
        : await this.post('disable');
      await confirm(result);
      return result;
    } finally {
      this.modeChange = false;
    }
  }
  post(path, data = {}) {
    return request(path, data);
  }
  stop() {
    this.drop();
    return request('stop', {});
  }
}
