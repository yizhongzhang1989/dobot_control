import { bounds, jointAcceleration, paintRange, ratioControl, targetRow } from './targets.js';
import { executeTcp, queryLastTcp } from './tcp_sequence.js';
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

export function setupPoint(ui, cart, preview, via) {
  const inputs = [],
    controls = {};
  let source = null,
    review = null,
    editTimer,
    dirty = false,
    version = 0;
  const enabled = () => ui.has('point_motion') && ui.info?.dashboard_writable === true;
  const tcpEnabled = () => ui.has('moveit_sequence') && ui.info?.dashboard_writable === true &&
    ui.info?.dashboard_tcp_transport === 'moveit_sequence';
  const tcpLimits = () => ui.info?.tcp_sequence_limits ?? ui.info?.point_limits;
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
    const { input: speed, set: setSpeed } = ratioControl(
      $(kind + '-options'), kind + '-speed', tcp ? '直线速度' : '联动速度',
      tcp ? '直线指令速度 SpeedL' : '关节指令速度 SpeedJ', 1, 1, invalidate,
    );
    controls[kind] = {
      speed, setSpeed,
      summary: $(kind + '-summary'),
      check: $(kind === 'point' ? 'point-preview' : 'cart-preview'),
      run: $(kind === 'point' ? 'point-execute' : 'execute-cart'),
    };
  }
  const acceleration = jointAcceleration(ui, $('point-options'), 'point-acc', '联动加速度', invalidate);
  $('point-options').onchange = reviewJointEdit;
  let manualAccL = false;
  const linearAcc = ratioControl(
    $('tcp-options'), 'tcp-acc', '直线加速度', '直线加速度 AccL', 1, 1, () => {
      manualAccL = true;
      resetAcc.hidden = false;
      invalidate();
    },
  );
  const resetAcc = elem('button', '恢复自动', 'link');
  resetAcc.type = 'button';
  resetAcc.id = 'tcp-acc-auto';
  resetAcc.hidden = linearAcc.row.hidden = true;
  resetAcc.onclick = () => {
    manualAccL = false;
    resetAcc.hidden = true;
    invalidate();
    update('tcp');
  };
  linearAcc.row.append(resetAcc);
  const automaticLabel = linearAcc.row.querySelector('output');
  const query = elem('button', '查询上次 TCP 结果', 'link');
  query.type = 'button';
  query.id = 'tcp-result-query';
  query.onclick = () => ui.run(() => queryLastTcp(ui, controls.tcp.summary));
  $('tcp-options').append(query);
  const canSetAccL = () => tcpEnabled() &&
    Number.isInteger(tcpLimits()?.max_linear_acceleration) &&
    tcpLimits().max_linear_acceleration >= 1 && tcpLimits().max_linear_acceleration <= 100;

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
      if (key === 'point' || tcpEnabled()) controls[key].run.disabled = true;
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
        : { pose: pose(cart.map(number)), frame: $('cart-frame').value,
            via: $('cart-mode').value === 'movec' ? pose(via.map(number)) : undefined,
            acc_l: manualAccL && canSetAccL() ? linearAcc.input.valueAsNumber : undefined };
    const started = performance.now();
    const plan = await request('point-preview', { ...payload, speed_j: speed.valueAsNumber });
    if (seq !== version || !canReview(ui.state)) return;
    plan.expires = started + plan.valid_s * 1000;
    if (plan.motion_authorized !== false || !matches(plan)) throw Error('实测起点已改变，请重新检查');
    const expected = kind === 'tcp' ? (payload.via ? 'Arc' : 'MovL') : 'JointMovJ';
    if (plan.interpolation !== expected || plan.segments?.length !== 1 ||
        (kind === 'tcp' && !plan.path?.length)) {
      throw Error('预检未返回单一目标，请刷新后重新检查');
    }
    if (kind === 'tcp' && (
      plan.speed_j !== speed.valueAsNumber ||
      (plan.speed_l != null && plan.speed_l !== speed.valueAsNumber) ||
      (payload.acc_l != null && plan.acc_l !== payload.acc_l) ||
      (canSetAccL() && (!Number.isInteger(plan.acc_l) || plan.acc_l < 1 ||
        plan.acc_l > tcpLimits().max_linear_acceleration))
    )) throw Error('控制器返回的直线速度或加速度与请求不符，请核对目标。');
    review = { ...plan, kind };
    const acc = kind === 'tcp' ? plan.acc_l : plan.acc_j;
    const suffix = acc == null ? '' : ' · 加速度 ' + acc + '%';
    summary.append(elem('strong', expected + ' · 速度 ' + plan.speed_j + '%' + suffix));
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
    if (!plan || plan.kind !== kind || !matches(plan) || !ui.authorized ||
        !(ui.motionReady || (kind === 'tcp' && ui.info.backend === 'sim' && ui.state.enabled)))
      throw Error('需要重新预检当前目标');
    invalidate();
    if (kind === 'tcp') await executeTcp(ui, plan, controls.tcp.summary);
    else await ui.motion('movej', { point_id: plan.plan_id });
    if (kind === 'point' && ui.state) sync();
  }
  controls.point.check.onclick = () => ui.run(() => check('point'));
  controls.point.run.onclick = () => ui.run(() => execute('point'));
  function update(panel) {
    const s = ui.state,
      limits = ui.info?.point_limits, tcp = tcpLimits();
    $('joint-point').hidden = !enabled();
    increments.hidden = $('tcp-options').hidden = !tcpEnabled();
    $('cart-duration').closest('.duration').hidden = true;
    const circular = ui.info?.moveit_sequence?.single_item_planners?.includes('CIRC');
    $('cart-mode').closest('label').hidden = !circular;
    if (!circular) $('cart-mode').value = 'movel';
    $('arc').hidden = !circular || $('cart-mode').value !== 'movec';
    if ((!enabled() && !tcpEnabled()) || !s || !tcp) return;
    if (source !== s.instance_id) {
      source = s.instance_id;
      manualAccL = false;
      resetAcc.hidden = true;
      if (enabled()) {
        sliders.forEach((row, i) => row.limits(bounds(ui, false, i)));
        $('point-bounds').textContent = limits.revision + '：' + sliders.map(({ unit }, i) =>
          axisLabels[i] + ' ' + fixed(limits.lower[i] / factors[i], 1) + '…' +
          fixed(limits.upper[i] / factors[i], 1) + unit).join(' · ');
      }
      for (const [kind, cap] of [['point', limits?.max_speed], ['tcp', tcp.max_linear_speed]]) {
        const { speed, setSpeed } = controls[kind];
        const initial = speed.max === '1' ? (ui.info.backend === 'sim' ? 100 : 10) : speed.valueAsNumber;
        speed.max = Number.isInteger(cap) && cap > 0 ? cap : 1;
        setSpeed(Math.min(initial, Number(speed.max)));
      }
      sync();
    }
    if (review && !matches(review)) invalidate('预检已失效，请重新检查');
    const adjustable = canSetAccL();
    if (manualAccL && (!adjustable || linearAcc.input.valueAsNumber > tcp.max_linear_acceleration)) {
      manualAccL = false;
      resetAcc.hidden = true;
      invalidate('加速度范围已变化，请重新检查');
    }
    linearAcc.row.hidden = !adjustable;
    if (adjustable) {
      linearAcc.input.max = tcp.max_linear_acceleration;
      linearAcc.input.disabled = resetAcc.disabled = !!(ui.busy || s.motion || s.streaming);
      if (!manualAccL) {
        const planned = review?.kind === 'tcp' ? review.acc_l : null;
        linearAcc.set(planned ?? (ui.info.backend === 'sim' ? 100 : 5));
        automaticLabel.textContent = planned == null ? '自动' : '自动 ' + planned + '%';
      }
    }
    if (panel !== 'tcp' && panel !== 'point') return;
    for (const el of [
      ...inputs,
      ...sliders.map((x) => x.range),
      ...cart,
      ...via,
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
    const ready = ui.motionReady || (panel === 'tcp' && ui.info.backend === 'sim' && s.enabled);
    run.disabled = !!(check.disabled || !ui.authorized || !ready || s.feedback_frozen ||
      s.feedback_age >= 0.12 || review?.kind !== panel);
    if (s.motion?.kind === 'point')
      summary.textContent = '执行中 · ' + s.motion.interpolation;
    else if (!review && summary.textContent.startsWith('执行中')) summary.replaceChildren();
    if (panel === 'tcp') {
      $('cart-availability').textContent = ui.info.backend === 'sim'
        ? '仿真序列 · 速度和加速度按仿真规划基准设置。'
        : adjustable
        ? 'MovL · 直线加速度自动按方向选取，也可手动调节。'
        : 'MovL · 当前控制器自动设置直线加速度。';
      $('jog-tcp').hidden = !ui.has('native_jog');
    }
  }
  return { enabled, tcpEnabled, update, invalidate, check, execute, sync };
}
