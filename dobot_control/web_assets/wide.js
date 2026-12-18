import { $, $$, axisLabels, factors, fixed, roundDisplay, sleep } from './common.js';
import { jointAcceleration } from './targets.js';

// A wide stroke is a single absolute endpoint. Never bind slider movement to
// send, and never turn a retained preview into a new request after recovery.
export function setupWide(ui, preview) {
  const editor = $('wide-target'),
    slider = $('wide-slider'),
    speedSelect = $('wide-speed'),
    send = $('wide-execute');
  const axes = $$('#wide-axes button');
  const acceleration = jointAcceleration(ui, $('wide-options'), 'wide-acc', '单轴加速度', update);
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
    // A fixed model endpoint does not drift with the encoder.
    const lo = lower === limit.lower ? roundDisplay(lower / factors[i])
      : Math.ceil((lower / factors[i] + inset) * 1e4) / 1e4;
    const hi = upper === limit.upper ? roundDisplay(upper / factors[i])
      : Math.floor((upper / factors[i] - inset) * 1e4) / 1e4;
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
    const held = s.wide_joint?.held?.[i] ?? s.control_positions?.[i] ?? x;
    if (!draft && document.activeElement !== editor) editor.value = roundDisplay(held / factors[i]);
    const value = editor.valueAsNumber,
      delta = value - x / factors[i];
    const result = parse(s, range);
    const positive = !draft || delta >= 0;
    axes.forEach((button, j) => {
      button.setAttribute('aria-pressed', String(i === j));
      button.disabled = busy;
    });
    $('wide-live').textContent = display(x);
    $('wide-origin-label').textContent = s.wide_anchor ? '首次使能位置' : '预览基准';
    $('wide-workspace').textContent = s.wide_joint?.workspace_revision
      ? s.wide_joint.workspace_revision
      : '单次行程 · 相对当前位置';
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
    const defaultAcc = positive ? axis?.acc_j : (axis?.acc_j_negative ?? axis?.acc_j);
    acceleration.update(defaultAcc, busy || frozen(s) || !axis?.available);
    const accel = acceleration.value() ?? defaultAcc;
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
      const q = (s.wide_joint?.held ?? s.control_positions ?? s.positions).slice();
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
      const acc = acceleration.value();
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
          generation !== ui.session.generation || selected !== requestedSpeed() || acc !== acceleration.value() ||
          coordinate(initial) !== coordinate(s) || s.takeover_generation !== initial.takeover_generation ||
          s.last_motion?.id !== initial.last_motion?.id || ui.tab !== 'control' ||
          send.closest('[data-action-panel]').hidden)
        throw Error('起点、使能状态或目标发生变化，目标未发送');
      const { position, issue } = parse(s, bounds(s));
      if (!Number.isFinite(position)) throw Error(issue || '请先选择目标');
      const payload = {
        acc_j: acc,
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
