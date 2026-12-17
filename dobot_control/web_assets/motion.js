import {
  $,
  $$,
  axisLabels,
  cartLabels,
  elem,
  factors,
  fields,
  fill,
  fixed,
  native,
  number,
  pose,
  rad,
  request,
  si,
  sleep,
  xyzr,
  yaw,
} from './common.js';
import { setupRehearsal } from './rehearsal.js';

function relative(p, ref, inverse = false) {
  const a = yaw(ref),
    c = Math.cos(a),
    s = Math.sin(a);
  const [x, y, z, r] = xyzr(p),
    [dx, dy, dz, dr] = xyzr(ref);
  return pose(
    inverse
      ? [c * (x - dx) + s * (y - dy), -s * (x - dx) + c * (y - dy), z - dz, r - dr]
      : [c * x - s * y + dx, s * x + c * y + dy, z + dz, r + dr],
  );
}

// A wide stroke is a single absolute endpoint. Never bind slider movement to
// send, and never turn a retained preview into a new request after recovery.
function setupWide(ui, preview) {
  const editor = $('wide-target'),
    slider = $('wide-slider'),
    speedSelect = $('wide-speed'),
    send = $('wide-execute');
  const axes = $$('#wide-axes button');
  let i = 2,
    draft = null,
    stale = false,
    pending = false;
  // Keep the draft on a short measurement pause. Sending still requires
  // a fresh, confirmed start and a writable, ready application.
  const ready = () => ui.info?.backend === 'hardware' && ui.info.dashboard_writable === true &&
    !ui.state?.read_only && ui.has('shared_commands') && ui.has('wide_joint');
  const vector = (value) => Array.isArray(value) && value.length === 4 && value.every(Number.isFinite);
  const unit = () => (i === 2 ? ' mm' : '°');
  const display = (v) => fixed(v / factors[i], 3) + unit();
  const step = () => Number($('wide-step').value);
  const requestedSpeed = () =>
    ui.has('wide_joint_speed') && speedSelect.value !== '' ? Number(speedSelect.value) : null;
  const moving = () => pending || ui.stopping || !!ui.state?.motion || !!ui.state?.streaming;
  const coordinate = (s) =>
    [s.instance_id, s.frames?.revision, s.feedback_generation, ui.session.generation].join(':');

  function bounds(s) {
    const axis = s.wide_joint?.axes?.[i],
      limit = ui.info.joint_limits[i];
    if (!axis || !Number.isFinite(axis.lower) || !Number.isFinite(axis.upper)) return null;
    // Round the editable display interval inward in degrees / millimetres.
    // Keep a small margin for encoder quantization between the preview and
    // admission; do not silently edit a typed endpoint to make it pass.
    const inset = i === 2 ? 0.005 : 0.002;
    const speed = requestedSpeed();
    const held = s.wide_joint.held?.[i] ?? s.positions[i];
    let lower = Math.max(axis.lower, limit.lower), upper = Math.min(axis.upper, limit.upper);
    if (speed !== null) {
      lower = Math.max(lower, held - axis.max_step * speed / axis.speed_j_negative);
      upper = Math.min(upper, held + axis.max_step * speed / axis.speed_j);
    }
    const lo = Math.ceil((lower / factors[i] + inset) * 1e4) / 1e4;
    const hi = Math.floor((upper / factors[i] - inset) * 1e4) / 1e4;
    return hi > lo ? { axis, lo, hi } : null;
  }
  function frozen(s) {
    return (
      !s?.connected || !ui.writable ||
      !(ui.feedbackAge >= 0 && ui.feedbackAge < 0.12) ||
      !(s.feedback_clock?.device_delta_ms > 0) ||
      s.stop_unconfirmed ||
      s.recovery_required ||
      s.errors?.length ||
      s.drag ||
      s.jog ||
      s.paused
    );
  }
  function parse(s, range) {
    const anchor = s.wide_joint?.anchor,
      tol = ui.info.joint_goal_tolerances;
    const value = editor.valueAsNumber,
      position = value * factors[i];
    if (!range || !vector(anchor) || !vector(tol))
      return { issue: s.wide_joint?.axes?.[i]?.reason || '等待本轴的有效运动范围' };
    if (s.feedback_frozen) return { issue: '' };
    if (frozen(s)) return { issue: '反馈未更新或保护已触发，等待新的有效状态。' };
    if (s.frames?.tcp?.active !== 'flange')
      return { issue: '大行程只适用于默认法兰，请停止后核对工具坐标。' };
    if (!draft) return { issue: range.axis.available ? '' : range.axis.reason || '本轴暂不可用' };
    if (
      !moving() &&
      (coordinate(s) !== draft.source ||
        draft.start.some((q, j) => Math.abs(q - s.positions[j]) > tol[j]) ||
        draft.anchor.some((q, j) => Math.abs(q - anchor[j]) > tol[j]))
    )
      stale = true;
    if (stale) return { issue: '起点或反馈已改变，请先同步当前位置。' };
    const speed = requestedSpeed();
    const cap = position < s.positions[i] ? range.axis.speed_j_negative : range.axis.speed_j;
    if (speed !== null && (!Number.isInteger(speed) || speed < 1 || speed > cap))
      return { issue: '当前方向速度上限为 ' + cap + '%，请重新选择速度。' };
    if (!Number.isFinite(value) || value < range.lo || value > range.hi)
      return { issue: '目标超出当前范围，请重新填写。', invalid: true };
    if (!range.axis.available) return { issue: range.axis.reason || '本轴暂不可用' };
    if (
      !vector(s.target_positions) ||
      [s.positions, s.target_positions].some((q) => Math.abs(position - q[i]) <= tol[i] + 1e-12)
    )
      return { issue: '目标与当前或保持位置过近，请增大位移。' };
    return { position };
  }
  function capture() {
    const s = ui.state;
    if (draft || !s || !vector(s.wide_joint?.anchor)) return;
    draft = { source: coordinate(s), start: s.positions.slice(), anchor: s.wide_joint.anchor.slice() };
  }
  function reset() {
    draft = null;
    stale = false;
    preview();
    if (ui.state) editor.value = roundDisplay(ui.state.positions[i] / factors[i]);
  }
  function setValue(value) {
    const range = ui.state && bounds(ui.state);
    if (moving() || !range || !Number.isFinite(value)) return;
    capture();
    editor.value = roundDisplay(Math.max(range.lo, Math.min(range.hi, value)));
    update();
  }
  function update() {
    const s = ui.state;
    if (!s || !ready()) return;
    const range = bounds(s),
      axis = s.wide_joint?.axes?.[i],
      anchor = s.wide_joint?.anchor;
    const x = s.positions[i],
      busy = !!(ui.busy || moving());
    const editable =
      !!range && !busy && !frozen(s) && !!axis.available && !stale && s.frames?.tcp?.active === 'flange';
    if (!draft && document.activeElement !== editor) editor.value = roundDisplay(x / factors[i]);
    const value = editor.valueAsNumber,
      delta = value - x / factors[i];
    const result = parse(s, range);
    const positive = !draft || delta >= 0;
    axes.forEach((button, j) => {
      button.setAttribute('aria-pressed', String(i === j));
      button.disabled = busy;
    });
    $('wide-live').textContent = display(x);
    $('wide-origin-label').textContent = s.wide_anchor ? '工作区起点' : '预览基准';
    $('wide-workspace').textContent = s.wide_joint?.workspace_revision
      ? '现场工作区 · ' + s.wide_joint.workspace_revision
      : '调试范围 · 相对首次使能位置';
    $('wide-origin').textContent = vector(anchor) ? display(anchor[i]) : '—';
    $('wide-distance').textContent = Number.isFinite(delta)
      ? (delta > 0 ? '+' : '') + fixed(delta, 2) + unit()
      : '—';
    $('wide-label').textContent = axisLabels[i] + ' 目标 / ' + unit().trim();
    const available = range && axis.available;
    $('wide-lower').textContent = available ? range.lo + unit() : '范围不可用';
    $('wide-upper').textContent = available ? range.hi + unit() : '—';
    if (range) {
      slider.min = editor.min = range.lo;
      slider.max = editor.max = range.hi;
      if (Number.isFinite(value)) {
        if (slider.valueAsNumber !== value) slider.value = value;
        const fraction = (slider.valueAsNumber - range.lo) / (range.hi - range.lo);
        slider.style.setProperty('--fill', 100 * fraction + '%');
      }
    }
    const cap = positive ? axis?.speed_j : (axis?.speed_j_negative ?? axis?.speed_j);
    const speed = requestedSpeed() ?? cap;
    const accel = positive ? axis?.acc_j : (axis?.acc_j_negative ?? axis?.acc_j);
    const ratio = Number.isFinite(speed) && Number.isFinite(accel);
    const adjustable = ui.has('wide_joint_speed');
    $('wide-speed-field').hidden = !adjustable;
    if (adjustable && axis) {
      const max = Math.max(...s.wide_joint.axes.flatMap(a => [a.speed_j, a.speed_j_negative]));
      if (Number.isInteger(max) && max > 0 && max <= 100 && speedSelect.options.length !== max + 1) {
        speedSelect.length = 1;
        for (let n = 1; n <= max; n++) speedSelect.add(new Option(n + '%', String(n)));
      }
      const ceiling = draft ? cap : Math.max(axis.speed_j, axis.speed_j_negative);
      for (const option of speedSelect.options) option.disabled = Number(option.value) > ceiling;
      speedSelect.disabled = busy || frozen(s) || !axis.available;
    }
    $('wide-speed-note').textContent = ratio
      ? (requestedSpeed() === null ? '速度 ' + speed : '上限 ' + cap) + '% · 加速度 ' + accel + '%'
      : '暂无本方向的速度配置';
    slider.disabled = editor.disabled = $('wide-step').disabled = !editable || stale;
    $('wide-minus').disabled = !editable || stale || !(value > range?.lo);
    $('wide-plus').disabled = !editable || stale || !(value < range?.hi);
    $('wide-anchor').disabled =
      !editable ||
      stale ||
      !vector(anchor) ||
      anchor[i] / factors[i] < range.lo - 0.0001 ||
      anchor[i] / factors[i] > range.hi + 0.0001;
    $('wide-current').disabled = busy || frozen(s);
    editor.setAttribute('aria-invalid', String(!!result.invalid));
    const issue = moving() ? '' : result.issue || (!s.enabled ? '当前仅预览，请使能后再执行。' : '');
    $('wide-issue').textContent = issue;
    $('wide-issue').hidden = !issue;
    const trace = ui.trace.records[0];
    const labels = { submitting: '提交中', admitted: '已受理，等待终态', rejected: '已拒绝',
      unknown: '结果未知，请核对原动作', aborted: '已中止', cancelled: '已取消', succeeded: '已到位' };
    $('wide-outcome').textContent = trace?.instance_id === s.instance_id
      ? `本页最近请求 · ${labels[trace.status] || '未知'} · ${trace.id?.slice(0, 12) || '无动作编号'}`
      : '本页暂无运动请求';
    const last = s.last_motion;
    const observed = last?.measured_speeds;
    const measured = last?.status === 'succeeded' && typeof last.id === 'string' &&
      last.axis === i + 1 && Number.isFinite(last.speed_j) &&
      observed?.source === '30004' && observed.samples > 0 && vector(observed.robust_peak_si);
    $('wide-measured').textContent = measured
      ? `上段 ${axisLabels[i]} · 指令 ${last.speed_j}% · 实测稳健峰值 ${fixed(observed.robust_peak_si[i] / factors[i], 2)}${unit()}/s · ${last.id.slice(0, 12)}`
      : `上段 ${axisLabels[i]} 实测稳健峰值 · —`;
    send.querySelector('span').textContent = '执行 ' + axisLabels[i] + ' 目标';
    send.disabled = busy || !ratio || !Number.isFinite(result.position) || !canSubmit(s);
    const progress = s.motion?.progress;
    $('wide-tracking').hidden = !s.motion && !pending;
    $('wide-phase').textContent = !s.motion
      ? '正在确认'
      : s.motion.firmware_status === 'running'
        ? '运动中'
        : '等待固件确认';
    if (Number.isFinite(progress)) $('wide-progress').value = Math.max(0, Math.min(100, progress * 100));
    else $('wide-progress').removeAttribute('value');
    $('wide-percent').textContent = Number.isFinite(progress)
      ? fixed($('wide-progress').value, 0) + '%'
      : '—';
    if (ui.tab !== 'control') return;
    if (Number.isFinite(result.position) && !busy) {
      const q = s.positions.slice();
      q[i] = result.position;
      preview(q);
    } else preview();
  }
  function canSubmit(s) {
    return (
      ready() &&
      ui.authorized &&
      s.enabled &&
      s.command_ready &&
      !moving() &&
      Number.isInteger(s.frames?.revision) &&
      Number.isInteger(s.feedback_generation) &&
      !frozen(s)
    );
  }
  axes.forEach(
    (button, j) =>
      (button.onclick = () => {
        if (moving() || !ready()) return;
        i = j;
        reset();
        update();
      }),
  );
  editor.oninput = () => {
    capture();
    update();
  };
  slider.oninput = () => setValue(slider.valueAsNumber);
  speedSelect.onchange = update;
  $('wide-plus').onclick = () => setValue(editor.valueAsNumber + step());
  $('wide-minus').onclick = () => setValue(editor.valueAsNumber - step());
  $('wide-current').onclick = () => {
    reset();
    update();
  };
  $('wide-anchor').onclick = () => setValue(ui.state?.wide_joint?.anchor?.[i] / factors[i]);
  // Disabled controls receive pointerdown but no click. Never queue the press
  // if fresh feedback happens to re-enable the button before pointerup.
  let blockedPress = false;
  send.onpointerdown = (event) => {
    if (!event.isPrimary || event.button !== 0) return;
    blockedPress = send.disabled;
    if (blockedPress && !ui.busy && !ui.stopping && !moving() && draft && frozen(ui.state)) {
      if (ui.state?.feedback_frozen) ui.report('正在等待新测量，目标未发送。');
      else ui.report('反馈未更新或保护已触发，目标未发送。请核对新反馈后重新操作。', 'error');
    }
  };
  send.addEventListener('click', (event) => {
    if (event.detail && blockedPress) event.stopImmediatePropagation();
  }, true);
  send.onclick = () =>
    ui.run(async () => {
      const initial = ui.state, original = draft, axis = i, selected = requestedSpeed();
      const typed = editor.value, generation = ui.session.generation;
      if (!initial || !original || !ui.authorized || moving()) throw Error('请先核对使能状态和起点');
      // Recheck a borderline display sample against a new measurement.
      // No command is sent while checking, and there is no retry after POST.
      if (ui.feedbackAge >= 0.075) {
        const deadline = performance.now() + 100;
        while (ui.state?.timestamp_ms === initial.timestamp_ms && ui.authorized &&
               !moving() && generation === ui.session.generation && performance.now() < deadline)
          await sleep(5);
        if (performance.now() >= deadline || !(ui.state?.timestamp_ms > initial.timestamp_ms))
          throw Error('没有取得新的位置反馈，目标未发送');
      }
      const s = ui.state;
      if (!s || !canSubmit(s) || draft !== original || axis !== i || editor.value !== typed ||
          generation !== ui.session.generation || selected !== requestedSpeed() ||
          coordinate(initial) !== coordinate(s) || s.takeover_generation !== initial.takeover_generation ||
          s.last_motion?.id !== initial.last_motion?.id || ui.tab !== 'control' ||
          send.closest('[data-action-panel]').hidden)
        throw Error('起点、使能状态或目标发生变化，目标未发送');
      const { position, issue } = parse(s, bounds(s));
      if (!Number.isFinite(position)) throw Error(issue || '请先选择目标');
      const payload = {
        axis: i + 1,
        position,
        anchor: s.wide_joint.anchor.slice(),
        start: draft.start.slice(),
        frames_revision: s.frames.revision,
        feedback_generation: s.feedback_generation,
      };
      if (requestedSpeed() !== null) payload.speed_j = requestedSpeed();
      pending = true;
      update();
      try {
        await ui.motion('wide-joint', payload);
      } finally {
        pending = false;
        reset();
        update();
      }
    });
  return {
    ready,
    update,
    reset,
    disconnect() {
      if (draft) stale = true;
      preview();
    },
  };
}

export function setupMotion(ui) {
  const inputs = fields('joint-target', axisLabels);
  const cart = fields('cart-target'),
    via = fields('via');
  const rows = [],
    points = [];
  let draft = false,
    cartDraft = false,
    tab = 'joint',
    revision = null,
    stream = null;
  const preview = (joints, target) => ui.viewer?.preview(joints, target);
  const wide = setupWide(ui, preview);
  const rehearsal = setupRehearsal(ui);
  let wideMode = false;
  const physical = () => ui.info?.backend === 'hardware';
  const ref = () => ui.state?.frames?.reference || ui.frames?.reference;
  const reference = () => $('cart-frame').value === 'reference' && ref();
  const currentPose = () => (reference() ? relative(ui.state.tcp_pose, ref(), true) : ui.state.tcp_pose);
  const canMove = () => ui.authorized && ui.state?.command_ready && !ui.busy && !ui.state?.streaming;
  const available = (cap) => canMove() && ui.has(cap);
  // Keep stationary joints at the verified setpoint, not the latest encoder
  // quantization. The controller publishes measured values on any real drift.
  const held = () => ui.outsideControl ? ui.state.positions :
    (ui.state.wide_joint?.held ?? ui.state.positions);
  const jointBounds = (i) => {
    const limits = ui.info.joint_limits[i],
      step = ui.state.hardware_step_limit?.[i] ?? ui.info.hardware_step_limit?.[i],
      anchor = ui.outsideControl ? null : ui.state.hardware_anchor?.[i];
    let lo = limits.lower,
      hi = limits.upper;
    if (physical()) {
      // Before first enable use a provisional range around the measured pose.
      if (!Number.isFinite(step) || step <= 0 || (ui.state.command_ready && !Number.isFinite(anchor)))
        return [NaN, NaN];
      const actual = held()[i],
        origin = Number.isFinite(anchor) ? anchor : actual;
      const axis = ui.outsideControl ? null : ui.state.wide_joint?.axes?.[i];
      lo = Math.max(lo, origin - step, actual - step, axis?.fine_lower ?? -Infinity);
      hi = Math.min(hi, origin + step, actual + step, axis?.fine_upper ?? Infinity);
    }
    return [lo, hi];
  };
  const inBounds = (v, i) => {
    const [lo, hi] = jointBounds(i);
    return Number.isFinite(v) && v >= lo - 1e-12 && v <= hi + 1e-12;
  };
  function issue(q) {
    const invalid = q.findIndex((v, i) => !inBounds(v, i));
    if (invalid !== -1) return 'J' + (invalid + 1) + ' 目标无效或超出当前范围，请修改后再执行。';
    if (physical()) {
      const tolerances = ui.info.joint_goal_tolerances;
      if (!Array.isArray(tolerances) || tolerances.length !== 4 || !tolerances.every(Number.isFinite))
        return '缺少有效的到位容差，请核对控制器状态。';
      if (
        [ui.state.positions, ui.state.target_positions].some(
          (values) =>
            values?.length === 4 && q.every((v, i) => Math.abs(v - values[i]) <= tolerances[i] + 1e-12),
        )
      )
        return '目标与当前位置或保持目标之差未超出到位容差，请调整目标。';
    }
    return '';
  }
  function jointDraft() {
    return inputs.map((el,i) => {
      const x = el.valueAsNumber;
      const ref = held()[i];
      // Display rounding must not turn a held axis into an out-of-range command.
      if (physical() && Math.abs(x - ref / factors[i]) <= 0.00005001) return ref;
      return x * factors[i];
    });
  }
  function checkDraft() {
    if (!ui.state || !rows.length) return;
    const q = jointDraft();
    const problem = issue(q);
    inputs.forEach((el, i) => el.setAttribute('aria-invalid', String(draft && !inBounds(q[i], i))));
    $('target-issue').hidden = !draft || !problem;
    $('target-issue').textContent = draft ? problem : '';
    $('movej').disabled = !available('movej') || !!problem;
    $('movej').title = problem;
    return !problem;
  }
  function refreshDraft() {
    if (!ui.state || ui.tab !== 'control') return;
    if (tab === 'rehearsal') return;
    if (wideMode && tab === 'joint' && wide.ready()) return wide.update();
    if (draft && tab === 'joint' && checkDraft())
      preview(jointDraft());
    else if (cartDraft && tab === 'tcp' && cart.every((i) => i.value !== '' && i.validity.valid)) {
      const tcp = pose(cart.map(number));
      preview(null, reference() ? relative(tcp, ref()) : tcp);
    } else preview();
  }
  function syncJoints() {
    if (!ui.state) return;
    draft = false;
    fill(inputs, native(held()));
    checkDraft();
    refreshDraft();
    rows.forEach((row, i) => updateRange(row, ui.state.positions[i], i));
  }
  function syncPose() {
    cartDraft = false;
    if (ui.state?.tcp_pose) fill(cart, xyzr(currentPose()));
    refreshDraft();
  }
  function updateRange(row, x, i) {
    const value = x / factors[i];
    row.range.value = value;
    const span = row.range.max - row.range.min;
    const w = span > 0 ? (100 * (value - Number(row.range.min))) / span : 0;
    row.range.style.setProperty('--fill', Math.min(100, Math.max(0, w)) + '%');
  }
  function buildRows() {
    $('rows').replaceChildren();
    rows.length = 0;
    const labels = ['大臂', '小臂', '升降', '腕部'];
    ui.info.joint_limits.forEach((limits, i) => {
      const group = elem('div', undefined, 'joint'),
        line = elem('div', undefined, 'line'),
        badge = elem('span', 'J' + (i + 1), 'label');
      const down = elem('button', '−', 'jog'),
        up = elem('button', '+', 'jog'),
        out = elem('output');
      const unit = i === 2 ? 'mm' : '°';
      down.id = i === 2 ? 'minus' : 'minus-' + i;
      up.id = i === 2 ? 'plus' : 'plus-' + i;
      for (const [button, sign] of [
        [down, -1],
        [up, 1],
      ]) {
        button.setAttribute('aria-label', 'J' + (i + 1) + (sign < 0 ? ' 负向点动' : ' 正向点动'));
        button.onclick = () =>
          ui.run(async () => {
            if (!availableNow('movej')) throw Error('当前不可点动');
            const q = held().slice();
            q[i] += stepValue(i) * sign;
            await executeJoints(q, null);
          });
      }
      out.id = 'actual-j' + (i + 1);
      line.append(
        badge,
        elem('strong', labels[i]),
        elem('span', undefined, 'spacer'),
        out,
        elem('small', unit),
        down,
        up,
      );
      const limitsBar = elem('div', undefined, 'limits'),
        range = elem('input');
      range.type = 'range';
      range.step = 'any';
      range.min = limits.lower / factors[i];
      range.max = limits.upper / factors[i];
      range.setAttribute('aria-label', 'J' + (i + 1) + ' 预览目标');
      range.oninput = () => {
        draft = true;
        inputs[i].value = fixed(range.valueAsNumber, 4);
        updateRange(rows[i], range.valueAsNumber * factors[i], i);
        refreshDraft();
      };
      inputs[i].min = range.min;
      inputs[i].max = range.max;
      inputs[i].oninput = () => {
        draft = true;
        if (inputs[i].value !== '') updateRange(rows[i], inputs[i].valueAsNumber * factors[i], i);
        refreshDraft();
      };
      const lower = elem('span'),
        upper = elem('span');
      limitsBar.append(lower, range, upper);
      group.append(line, limitsBar);
      $('rows').append(group);
      rows.push({ down, up, out, range, lower, upper, unit });
    });
  }
  function availableNow(cap) {
    return ui.authorized && ui.state?.command_ready && !ui.state?.streaming && ui.has(cap);
  }
  const stepValue = (i) => Number($('step').value) * factors[i];
  async function executeJoints(q, duration) {
    if (!availableNow('movej')) throw Error('请先使能');
    const problem = issue(q);
    if (problem) throw Error(problem);
    const body = { positions: q };
    if (!physical() && duration != null) body.duration = duration;
    await ui.motion('movej', body);
    syncJoints();
  }
  $('copy-joints').onclick = syncJoints;
  $('copy-pose').onclick = syncPose;
  $('copy-via').onclick = () => {
    if (ui.state?.tcp_pose) fill(via, xyzr(currentPose()));
  };
  $('cart-mode').onchange = () => {
    $('arc').hidden = $('cart-mode').value !== 'movec';
    update();
  };
  $('cart-frame').onchange = () => {
    syncPose();
    fill(via, null);
  };
  $('cart-preview').onclick = () =>
    ui.run(async () => {
      if (!ui.has('cartesian_path_preview') || physical() || $('cart-mode').value !== 'movel') return;
      const id = ui.state.instance_id,
        rev = ui.state.frames.revision;
      const target = pose(cart.map(number));
      const endpoint = reference() ? relative(target, ref()) : target;
      const result = await request('preview', { poses: [endpoint], speed: 0.005, angular_speed: 0.05 });
      if (ui.state?.instance_id !== id || ui.state.frames.revision !== rev || result.frames.revision !== rev)
        throw Error('控制器或坐标已更改，请重新预检');
      const q = result.segments?.[0]?.end_positions;
      if (!q || q.length !== 4) throw Error('预检未返回四轴目标');
      preview(q, endpoint);
      ui.report('直线路径可达 · 按预检速度估算 ' + fixed(result.duration, 2) + ' s，未检查碰撞', 'success');
    });
  $('step').onchange = () => update();
  $('movej').onclick = () =>
    ui.run(() => executeJoints(jointDraft(), physical() ? null : number($('duration'))));
  for (const field of cart)
    field.oninput = () => {
      cartDraft = true;
      refreshDraft();
    };
  $('execute-cart').onclick = () =>
    ui.run(async () => {
      const kind = $('cart-mode').value;
      if (!availableNow(kind) || physical()) throw Error('当前不支持笛卡尔运动');
      const data = {
        pose: pose(cart.map(number)),
        frame: $('cart-frame').value,
        duration: number($('cart-duration')),
      };
      if (kind === 'movec') data.via = pose(via.map(number));
      await ui.motion(kind, data);
      syncPose();
    });

  function renderPoints() {
    const list = $('waypoints');
    list.replaceChildren();
    if (!points.length) list.append(elem('div', '还未添加路点', 'empty'));
    points.forEach((p, i) => {
      const row = elem('div', undefined, 'waypoint'),
        remove = elem('button', '移除', 'link');
      remove.onclick = () => {
        points.splice(i, 1);
        renderPoints();
      };
      row.append(
        elem('b', 'P' + (i + 1)),
        elem(
          'small',
          native(p.positions)
            .map((v, j) => fixed(v, 2) + (j === 2 ? ' mm' : '°'))
            .join(' / '),
        ),
        elem('small', p.duration + ' s'),
        remove,
      );
      list.append(row);
    });
    update();
  }
  function addPoint(actual) {
    try {
      if (!ui.state) return;
      points.push({
        positions: actual ? ui.state.positions.slice() : si(inputs.map(number)),
        duration: number($('segment-time')),
      });
      renderPoints();
    } catch (e) {
      ui.report(e.message, 'error');
    }
  }
  $('record').onclick = () => addPoint(true);
  $('record-draft').onclick = () => addPoint(false);
  $('clear-points').onclick = () => {
    points.length = 0;
    renderPoints();
  };
  $('execute-path').onclick = () =>
    ui.run(async () => {
      if (!availableNow('trajectory') || !points.length || physical()) throw Error('轨迹执行尚未就绪');
      let total = 0;
      const data = points.map((p) => ({ positions: p.positions, time_from_start: (total += p.duration) }));
      if (total > 120) throw Error('总时长超过 120 秒');
      await ui.motion('trajectory', { joint_names: ui.info.joint_names, points: data });
    });

  async function hold(i, sign, button, event) {
    if (!available('servo_twist') || stream || physical() || event.button !== 0) return;
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    const current = {};
    stream = current;
    const frame = $('twist-frame').value;
    const cmd = { linear: [0, 0, 0], angular: [0, 0, 0], frame };
    if (i === 3)
      cmd.angular[2] = sign * Math.min(3 * rad, ui.settings?.values?.['motion.angular_speed'] ?? 0.5);
    else cmd.linear[i] = sign * Math.min(0.005, ui.settings?.values?.['motion.linear_speed'] ?? 0.04);
    try {
      while (stream === current && ui.authorized && ui.state?.enabled && !document.hidden) {
        const start = performance.now();
        await ui.session.post('stream/twist', cmd);
        if (performance.now() - start > 150) throw Error('实时命令延迟过高，已结束点动');
        await sleep(34);
      }
    } catch (e) {
      ui.report(e.message, 'error');
    } finally {
      if (stream === current) stream = null;
      if (ui.authorized && ui.state?.streaming && !stream) {
        try {
          await ui.session.post('stream/twist', { linear: [0, 0, 0], angular: [0, 0, 0], frame });
        } catch (e) {
          ui.report(e.message, 'error');
        }
      }
    }
  }
  const endJog = () => {
    stream = null;
  };
  window.addEventListener('blur', endJog);
  document.addEventListener('visibilitychange', endJog);
  cartLabels.forEach((label, i) => {
    const row = elem('div', undefined, 'line');
    row.append(elem('strong', label));
    for (const sign of [-1, 1]) {
      const b = elem('button', sign < 0 ? '−' : '+', 'jog');
      b.setAttribute('aria-label', label + (sign < 0 ? ' 负向' : ' 正向') + '按住点动');
      b.onpointerdown = (e) => hold(i, sign, b, e);
      b.onpointerup = b.onpointercancel = b.onlostpointercapture = endJog;
      row.append(b);
    }
    $('twists').append(row);
  });

  function update() {
    const s = ui.state;
    if (!s || !ui.info) {
      rehearsal.suspend();
      wide.disconnect();
      $$('#control button, #control input, #control select').forEach((b) => (b.disabled = true));
      return;
    }
    const rev = [
      s.instance_id, s.frames?.revision, s.feedback_generation, s.last_adoption?.adopted_ms,
      s.external_power, s.takeover_generation,
      ...(physical() ? [ui.session.generation, s.enabled, s.ros2_control?.armed] : []),
    ].join(':');
    if (rev !== revision) {
      revision = rev;
      wide.reset();
      draft = cartDraft = false;
      points.length = 0;
      buildRows();
      syncJoints();
      syncPose();
      fill(via, null);
      renderPoints();
    }
    $$('#control input,#control select,#control button').forEach((b) => {
      if (!b.closest('#twists, [data-action-panel="wide"]')) b.disabled = false;
    });
    if (!wide.ready()) wideMode = false;
    $('joint-mode').hidden = tab !== 'joint' || !wide.ready();
    $('wide-guide').hidden = !wide.ready();
    for (const [id, active] of [
      ['joint-fine', !wideMode],
      ['joint-wide', wideMode],
    ]) {
      $(id).setAttribute('aria-pressed', String(active));
      $(id).disabled = !!(ui.busy || ui.stopping || s.motion || s.streaming);
    }
    const panel = tab === 'joint' && wideMode ? 'wide' : tab;
    $('rehearsal-tab').hidden = !ui.info.joint_preview;
    $$('[data-action-panel]').forEach((p) => (p.hidden = p.dataset.actionPanel !== panel));
    if (panel === 'rehearsal') return rehearsal.update();
    if (panel === 'wide') return wide.update();
    const smallSteps = [];
    rows.forEach((r, i) => {
      r.out.textContent = fixed(s.positions[i] / factors[i]);
      const [lo, hi] = jointBounds(i);
      // Keep the displayed, editable and enforced ranges consistent. Do not
      // round an endpoint beyond the safe range when moving the slider.
      const min = Math.ceil((lo * 1e4) / factors[i]) / 1e4;
      const max = Math.floor((hi * 1e4) / factors[i]) / 1e4;
      const valid = Number.isFinite(min) && Number.isFinite(max) && max > min;
      r.range.disabled = inputs[i].disabled = !valid || ui.outsideControl;
      if (valid) {
        r.range.min = inputs[i].min = min;
        r.range.max = inputs[i].max = max;
      }
      r.lower.textContent = valid ? fixed(min, physical() ? 2 : 0) + r.unit : '—';
      r.upper.textContent = valid ? fixed(max, physical() ? 2 : 0) + r.unit : '—';
      const small = physical() && stepValue(i) <= ui.info.joint_goal_tolerances?.[i] + 1e-12;
      if (small) smallSteps.push(axisLabels[i]);
      for (const [button, sign] of [
        [r.up, 1],
        [r.down, -1],
      ]) {
        const target = held().slice();
        target[i] += sign * stepValue(i);
        const reason = small ? '步长须大于到位容差' : issue(target);
        button.title = reason;
        button.disabled = !available('movej') || !valid || !!reason;
      }
      if (!draft && document.activeElement !== inputs[i]) {
        inputs[i].value = roundDisplay(held()[i] / factors[i]);
        updateRange(r, held()[i], i);
      } else if (Number.isFinite(inputs[i].valueAsNumber)) {
        updateRange(r, inputs[i].valueAsNumber * factors[i], i);
      }
    });
    if (!cartDraft && s.tcp_pose && !cart.includes(document.activeElement)) fill(cart, xyzr(currentPose()));
    if (!checkDraft() && draft && tab === 'joint') preview();
    $('duration').closest('.duration').hidden = physical();
    $('execute-cart').disabled = !available($('cart-mode').value) || physical();
    const graph = s.ros2_control;
    $('cart-preview').hidden =
      !ui.has('cartesian_path_preview') || physical() || $('cart-mode').value !== 'movel';
    $('cart-preview').disabled = !!(
      ui.busy ||
      s.motion ||
      s.streaming ||
      graph?.armed ||
      graph?.claimed ||
      s.errors?.length
    );
    $('cart-availability').textContent = physical() ? '此硬件只接受有限范围的关节目标。' : '';
    $('jog-tcp').hidden = physical() || !ui.has('servo_twist');
    $$('#twists button').forEach((b) => (b.disabled = !stream && !available('servo_twist')));
    $('execute-path').disabled = !available('trajectory') || physical() || !points.length;
    $('path-availability').textContent = physical() ? '真机不支持时间轨迹。' : '';
    const clearance = s.wide_joint?.axes?.slice(0, 2).find((a) => !a.available)?.reason;
    $('limits-note').textContent = ui.outsideControl ? '仅显示实测关节，未使用上次会话的点动位置。' : smallSteps.length
      ? smallSteps.join('、') + ' 步长未超出到位容差，请选择更大步长。'
      : physical()
        ? (s.hardware_anchor ? '± 点动一次，到位后更新范围。' : '使能前仅预览。') +
          (clearance ? '大行程：' + clearance : '')
        : '± 立即点动一次；滑块和输入框只修改预览。';
  }
  function choose(name) {
    if (tab === 'rehearsal' && name !== tab) rehearsal.leave();
    tab = name;
    endJog();
    $$('[data-motion]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.motion === name)));
    update();
    refreshDraft();
  }
  $('joint-wide').onclick = () => {
    if (!wide.ready()) return;
    if (!wideMode) wide.reset();
    wideMode = true;
    draft = false;
    update();
  };
  $('joint-fine').onclick = () => {
    wideMode = false;
    wide.reset();
    syncJoints();
    update();
  };
  $$('[data-motion]').forEach((b) => (b.onclick = () => choose(b.dataset.motion)));
  return {
    update,
    endJog,
    leave() {
      endJog();
      rehearsal.leave();
      if (wideMode) wide.reset();
      preview();
    },
  };
}
function roundDisplay(value) {
  return Number(value.toFixed(4));
}
