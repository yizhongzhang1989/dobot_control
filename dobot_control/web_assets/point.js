import { bounds, jointAcceleration, paintRange, ratioControl, targetRow } from './targets.js';
import {
  $,
  axisLabels,
  cartLabels,
  elem,
  extensionHint,
  factors,
  fixed,
  native,
  number,
  pose,
  request,
  si,
} from './common.js';

const joints = (q) =>
  native(q)
    .map((x, i) => fixed(x, 2) + (i === 2 ? ' mm' : '°'))
    .join(' / ');
const identity = (s) =>
  [
    s.instance_id,
    s.command_generation,
    s.feedback_generation,
    s.takeover_generation,
    s.frames.revision,
    s.settings_revision,
  ].join(':');

export function setupPoint(ui, cart, preview) {
  const inputs = [],
    controls = {};
  let source = null,
    review = null,
    editTimer,
    dirty = false,
    version = 0;
  const enabled = () => ui.has('point_motion') && ui.info?.dashboard_writable === true;
  function canReview(s) {
    return s?.connected && ['disabled', 'idle'].includes(s.mode) &&
      !s.motion && !s.streaming && !s.running && !s.jog && !s.drag && !s.paused &&
      !s.errors?.length && !s.stop_unconfirmed && !s.recovery_required && !s.controller_alarm;
  }
  const actual = () => ui.state.wide_joint?.held ?? ui.state.positions;
  const sliders = axisLabels.map((name, i) => {
    const id = 'point-j' + (i + 1);
    const row = targetRow($('point-joints'), name, i === 2 ? 'mm' : '°', id, id + '-range');
    const { field, range } = row;
    function edit() {
      dirty = true;
      range.value = field.value;
      paintRange(range);
      invalidate();
      if (inputs.every((x) => x.validity.valid)) preview(si(inputs.map((x) => x.valueAsNumber)));
    }
    range.oninput = () => {
      field.value = fixed(range.valueAsNumber, 3);
      edit();
    };
    range.onchange = reviewJointEdit;
    field.oninput = () => {
      edit();
      editTimer = setTimeout(reviewJointEdit, 300);
    };
    inputs.push(field);
    return row;
  });
  function sync() {
    if (!ui.state) return;
    dirty = false;
    invalidate();
    native(actual()).forEach((x, i) => {
      sliders[i].range.value = sliders[i].field.value = fixed(x, 4);
      paintRange(sliders[i].range);
    });
  }
  $('point-sync').onclick = sync;

  for (const kind of ['point', 'tcp']) {
    const tcp = kind === 'tcp';
    const { input: speed } = ratioControl(
      $(kind + '-options'), kind + '-speed', tcp ? '直线速度' : '联动速度',
      tcp ? '直线指令速度 SpeedL' : '关节指令速度 SpeedJ', tcp ? 20 : 100, 10, invalidate,
    );
    controls[kind] = {
      speed,
      summary: $(kind + '-summary'),
      check: $(kind === 'point' ? 'point-preview' : 'cart-preview'),
      run: $(kind === 'point' ? 'point-execute' : 'execute-cart'),
    };
  }
  const acceleration = jointAcceleration(ui, $('point-options'), 'point-acc', '联动加速度', invalidate);
  $('point-options').onchange = reviewJointEdit;

  const increments = $('tcp-increments');
  const step = elem('select');
  step.id = 'tcp-step';
  step.setAttribute('aria-label', 'TCP 目标步长');
  for (const n of [0.5, 1, 5, 10, 25, 50]) step.add(new Option(n + ' mm / °', n, false, n === 5));
  const head = elem('div', undefined, 'line');
  head.append(elem('strong', '目标偏移'), elem('span', undefined, 'spacer'), step);
  increments.append(head);
  for (const sign of [1, -1]) {
    const row = elem('div', undefined, 'tcp-step-row');
    cartLabels.forEach((label, i) => {
      const btn = elem('button', label + (sign > 0 ? ' +' : ' −'));
      btn.onclick = () => {
        if (!cart[i].reportValidity()) return;
        cart[i].value = cart[i].valueAsNumber + sign * Number(step.value);
        cart[i].dispatchEvent(new Event('input'));
      };
      row.append(btn);
    });
    increments.append(row);
  }
  function invalidate(message = '') {
    clearTimeout(editTimer);
    version++;
    const last = review;
    review = null;
    for (const key of ['point', 'tcp']) {
      controls[key].summary.replaceChildren();
      if (key === 'point' || enabled()) controls[key].run.disabled = true;
    }
    if (last && message) controls[last.kind].summary.textContent = message;
    if (last) ui.viewer?.rehearse(null);
    preview();
  }
  function matches(plan) {
    const s = ui.state;
    return (
      !!s &&
      identity(s) === plan.identity.join(':') &&
      plan.start.every((x, i) => Math.abs(x - (s.control_positions ?? s.positions)[i]) <= ui.info.joint_goal_tolerances[i]) &&
      performance.now() < plan.expires
    );
  }
  // Background checks must not lock the inputs while the operator is still editing.
  async function reviewJointEdit() {
    if (!enabled() || !dirty || ui.busy || ui.stopping || ui.disabling || !canReview(ui.state) ||
        !inputs.every((x) => x.validity.valid)) return;
    const seq = version;
    try {
      await loadReview('point', seq);
      if (seq === version) update('point');
    } catch (error) {
      if (seq === version && canReview(ui.state)) ui.report(error.message, 'error');
    }
  }
  function check(kind) {
    invalidate();
    if (canReview(ui.state)) return loadReview(kind, version);
  }
  async function loadReview(kind, seq) {
    const { speed, summary } = controls[kind];
    const payload =
      kind === 'point'
        ? { positions: si(inputs.map(number)), acc_j: acceleration.value() }
        : { pose: pose(cart.map(number)), frame: $('cart-frame').value };
    const started = performance.now();
    const plan = await request('point-preview', { ...payload, speed_j: speed.valueAsNumber });
    if (seq !== version || !canReview(ui.state)) return;
    plan.expires = started + plan.valid_s * 1000;
    if (plan.motion_authorized !== false || !matches(plan)) throw Error('实测起点已改变，请重新检查');
    const expected = kind === 'tcp' ? 'MovL' : 'JointMovJ';
    if (plan.interpolation !== expected || plan.segments?.length !== 1 ||
        (kind === 'tcp' && !plan.path?.length)) {
      throw Error('预检未返回单一目标，请刷新后重新检查');
    }
    review = { ...plan, kind };
    const acc = plan.acc_j == null ? '' : ' · 加速度 ' + plan.acc_j + '%';
    summary.append(elem('strong', expected + ' · 速度 ' + plan.speed_j + '%' + acc));
    summary.append(elem('div', '终点  ' + joints(plan.positions)));
    if (kind === 'tcp') {
      const tip = extensionHint(plan.start, plan.positions);
      if (tip) summary.append(elem('div', tip, 'hint'));
    }
    // Draw the path locally. Only the reviewed goal ID is submitted.
    const path = plan.path ?? Array.from({ length: 17 }, (_, k) =>
      plan.start.map((v, i) => v + ((plan.positions[i] - v) * k) / 16));
    ui.viewer?.rehearsalPath(path);
    ui.viewer?.rehearse(plan.positions);
    ui.report('已核对目标 · 未检查自碰撞');
  }
  async function execute(kind) {
    const plan = review;
    if (!plan || plan.kind !== kind || !matches(plan) || !ui.authorized || !ui.state.command_ready)
      throw Error('需要重新预检当前目标');
    invalidate();
    await ui.motion(kind === 'point' ? 'movej' : 'movel', { point_id: plan.plan_id });
    if (ui.state) sync();
  }
  controls.point.check.onclick = () => ui.run(() => check('point'));
  controls.point.run.onclick = () => ui.run(() => execute('point'));
  function update(panel) {
    const s = ui.state,
      limits = ui.info?.point_limits;
    $('joint-point').hidden = !enabled();
    increments.hidden = $('tcp-options').hidden = !enabled();
    $('cart-duration').closest('.duration').hidden = enabled();
    $('cart-mode').closest('label').hidden = enabled();
    if (!enabled() || !s || !limits) return;
    if (source !== s.instance_id) {
      source = s.instance_id;
      sliders.forEach((row, i) => row.limits(bounds(ui, false, i)));
      $('point-bounds').textContent = limits.revision + '：' + sliders.map(({ unit }, i) =>
        axisLabels[i] + ' ' + fixed(limits.lower[i] / factors[i], 1) + '…' +
        fixed(limits.upper[i] / factors[i], 1) + unit).join(' · ');
      controls.point.speed.max = limits.max_speed;
      controls.tcp.speed.max = limits.max_linear_speed ?? 20;
      for (const { speed } of Object.values(controls)) paintRange(speed);
      sync();
    }
    if (review && !matches(review)) invalidate('预检已失效，请重新检查');
    if (panel !== 'tcp' && panel !== 'point') return;
    for (const el of [
      ...inputs,
      ...sliders.map((x) => x.range),
      ...cart,
      $('point-sync'),
      $('copy-pose'),
      $('cart-frame'),
      ...increments.querySelectorAll('button,select'),
      controls[panel].speed,
    ]) {
      el.disabled = !!(ui.busy || s.motion || s.streaming);
    }
    if (panel === 'point') {
      const now = native(s.positions);
      const held = native(actual());
      const down = inputs[2].valueAsNumber < held[2] - 0.005;
      const vertical = s.wide_joint?.axes?.[2];
      acceleration.update(down ? vertical?.acc_j_negative ?? 3 : vertical?.acc_j ?? 5,
        ui.busy || s.motion || s.streaming);
      sliders.forEach(({ field, range, current, unit }, i) => {
        current.textContent = fixed(now[i], 2) + unit;
        if (!dirty && !review && document.activeElement !== field)
          field.value = range.value = fixed(held[i], 4);
        paintRange(range);
      });
    }
    const { check, run, summary } = controls[panel];
    check.hidden = false;
    check.textContent = '核对目标';
    check.disabled = ui.busy || !canReview(s);
    run.disabled = !!(check.disabled || !ui.authorized || !s.command_ready || s.feedback_frozen ||
      s.feedback_age >= 0.12 || review?.kind !== panel);
    if (s.motion?.kind === 'point')
      summary.textContent = '执行中 · ' + s.motion.interpolation;
    else if (!review && summary.textContent.startsWith('执行中')) summary.replaceChildren();
    if (panel === 'tcp') {
      $('cart-availability').textContent = 'MovL 直线插补 · 偏移按钮只修改目标。';
      $('jog-tcp').hidden = !ui.has('native_jog');
    }
  }
  return { enabled, update, invalidate, check, execute, sync };
}
