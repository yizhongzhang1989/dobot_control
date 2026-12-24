import { $, $$, request, Session, sleep, fixed, native, xyzr, faultSummary, driverFailure, frozenAtFault, alarmText, extensionHint } from './common.js';
import { Telemetry } from './telemetry.js';
import { setupMotion } from './motion.js';
import { MotionTrace } from './motion_trace.js';
import { setupInspector } from './inspector.js';
import { setupCalibration } from './calibration.js';

const sections = {
  control: '运动控制',
  frames: '工具坐标',
  parameters: '参数设置',
  calibration: '标定工作台',
  diagnostics: '诊断调试',
};
const statusText = {
  disabled: '未使能',
  idle: '已使能 · 空闲',
  running: '运动中',
  offline: '离线',
  fault: '故障',
  drag: '拖动中',
  jog: '点动中',
  paused: '已暂停',
};
const events = [];
function report(message, kind = 'info') {
  $('result').textContent = kind === 'error' ? faultSummary(message) : message;
  $('result').dataset.kind = kind;
  events.unshift({ time: Date.now() / 1000, level: kind, message });
  if (events.length > 60) events.length = 60;
}

const trace = new MotionTrace();
function packetAge(s, age) {
  const ms = s?.feedback_clock?.freeze_ms;
  return s?.feedback_frozen && ms > 0 && ms <= 500 ? Math.max(0, age - ms / 1000) : age;
}
let lastPageMotion = null;
const ui = {
  state: null,
  info: null,
  settings: null,
  frames: null,
  viewer: null,
  tab: 'control',
  busy: false,
  stopping: false,
  disabling: false,
  clearing: false,
  session: new Session(),
  trace,
  report,
  events,
  has(capability) {
    return this.info?.capabilities?.includes(capability) ?? false;
  },
  get feedbackAge() {
    return this.state ? this.state.feedback_age + (performance.now() - lastGood) / 1000 : Infinity;
  },
  get packetAge() {
    return packetAge(this.state, this.feedbackAge);
  },
  get outsideControl() {
    const s = this.state;
    if (s?.backend !== 'hardware' || !s.enabled || s.ros2_control?.armed || s.command_ready || s.stop_latched ||
        s.motion || s.errors?.length || s.stop_unconfirmed || s.recovery_required) return false;
    // An enabled drive that is moving or not yet verified is display-only.
    return s.external_power ?? (!!s.last_disable &&
      (s.feedback_generation !== s.last_disable.feedback_generation || s.physical_teach?.active));
  },
  get writable() {
    return (
      !!this.state &&
      this.packetAge < (this.info?.feedback_timeout ?? 0.2) &&
      !this.state.read_only && this.has('shared_commands') &&
      !this.outsideControl &&
      this.info?.dashboard_writable !== false &&
      (this.info?.backend === 'sim' || this.info?.dashboard_writable === true)
    );
  },
  get authorized() {
    return this.writable && !this.stopping && !this.disabling;
  },
  get motionReady() {
    return this.state?.command_ready === true || this.state?.attach_pending === true;
  },
  get stoppable() {
    return this.has('stop') && this.info?.dashboard_writable === true;
  },
  get configurable() {
    const s = this.state,
      ros = s?.ros2_control;
    return (
      this.authorized &&
      !this.busy &&
      !s.motion &&
      !s.streaming &&
      !s.command_ready &&
      !ros?.armed &&
      !ros?.claimed &&
      !ros?.stopping &&
      !s.errors?.length &&
      !s.recovery_required
    );
  },
  async run(operation, { preserveMotion = false } = {}) {
    if (this.busy || this.stopping || this.disabling) return;
    if (!preserveMotion) lastPageMotion = null;
    this.busy = true;
    try {
      await operation();
    } catch (error) {
      report(failure(error), 'error');
    } finally {
      this.busy = false;
      refresh();
    }
  },
  async motion(kind, body) {
    const generation = this.session.generation;
    const entry = trace.begin(kind, this.state, generation);
    lastPageMotion = entry;
    report('正在提交运动请求');
    let task;
    try {
      task = await this.session.post(kind, body);
      if (!task?.id) throw Error('控制器未返回运动编号，请核实状态');
    } catch (error) {
      if (error.message?.startsWith('ROS REJECTED:')) {
        entry.status = 'rejected';
        trace.note('rejected', { reason: failure(error) }, entry);
        if (trace.current === entry) trace.current = null;
      } else trace.unknown(entry, failure(error));
      throw error;
    }
    entry.id = task.id;
    entry.status = 'admitted';
    trace.note('admitted', {}, entry);
    if (generation !== this.session.generation) {
      void observeInterrupted(entry);
      return;
    }
    report('已接收运动请求 · 等待到位');
    const end =
      performance.now() + 1000 * (Math.max(0, task.duration || 0) + (this.info.goal_timeout || 5) + 3);
    let nextQuery = performance.now() + 350;
    while (performance.now() < end) {
      await sleep(25);
      if (generation !== this.session.generation) {
        void observeInterrupted(entry);
        return;
      }
      let result = this.state?.last_motion;
      let via = 'live';
      if (result?.id !== task.id) {
        if (performance.now() < nextQuery) continue;
        try {
          result = await request('motions/' + encodeURIComponent(task.id));
          via = 'readback';
        } catch (error) {
          trace.note('read_failed', { reason: failure(error) }, entry);
          nextQuery = performance.now() + 350;
          continue;
        }
        if (result?.id !== task.id || generation !== this.session.generation) {
          void observeInterrupted(entry);
          return;
        }
        nextQuery = performance.now() + 350;
      }
      if (result.status === 'succeeded') {
        trace.finish(entry, result, via);
        // A second page may already have started a new task. The terminal
        // receipt proves this task's outcome; readiness comes from live state.
        if (generation !== this.session.generation) return;
        report('已到位', 'success');
        return;
      }
      if (!['running', 'queued'].includes(result.status)) {
        if (!trace.finish(entry, result, via)) trace.unknown(entry, '未识别的运动状态');
        if (result.status === 'cancelled' && result.error === 'explicit stop') {
          if (!this.stopping && entry === lastPageMotion) report('动作已取消 · 已收到停止回执');
          return;
        }
        throw Error(result.error || result.status || '未知运动状态');
      }
    }
    trace.unknown(entry, '超时未取得终态');
    throw Error('等待超时，运动结果未知。请检查反馈，必要时停止。');
  },
};

// A brief disconnect can outlive the task. Never infer success from the
// current position or from another page's newer task.
function showRecoveredResult(s) {
  const entry = lastPageMotion;
  if (!entry?.id || !s?.connected || ui.stopping || s.motion || s.streaming ||
      s.stop_unconfirmed || s.recovery_required || s.errors?.length ||
      s.instance_id !== entry.instance_id || s.last_motion?.id !== entry.id) return false;
  if (s.stop_latched && !s.command_ready && s.last_motion.status === 'cancelled' &&
      s.last_motion.error === 'explicit stop') {
    report('动作已取消 · 反馈已恢复');
    return true;
  }
  if (!s.command_ready || s.last_motion.status !== 'succeeded') return false;
  report('已到位 · 反馈已恢复', 'success');
  return true;
}

// Observe only the accepted ID. Never submit
// another target, or overwrite the outcome of a subsequent stop/button action.
async function observeInterrupted(entry) {
  const until = performance.now() + 5500;
  trace.note('observation_only', {}, entry);
  while (performance.now() < until && ui.info?.instance_id === entry.instance_id) {
    try {
      const task = await request('motions/' + encodeURIComponent(entry.id));
      if (ui.info?.instance_id !== entry.instance_id || task?.id !== entry.id) break;
      if (trace.finish(entry, task, 'readback')) {
        inspector.renderTrace();
        if (entry === lastPageMotion && ui.feedbackAge < 0.2)
          showRecoveredResult(ui.state);
        return;
      }
      if (!['running', 'queued'].includes(task.status)) break;
    } catch (error) {
      trace.note('read_failed', { reason: failure(error) }, entry);
    }
    await sleep(300);
  }
  trace.unknown(entry, '未能从原控制器确认动作结果');
  inspector.renderTrace();
}
function failure(error) {
  if (error.name === 'TimeoutError' || (error instanceof TypeError && error.message.includes('fetch')))
    return '通信中断，结果未知。请核实反馈后再操作。';
  return error.message || String(error);
}
const telemetry = new Telemetry();
ui.telemetry = telemetry;
const motion = setupMotion(ui),
  inspector = setupInspector(ui),
  calibration = setupCalibration(ui);
const ids = ['tcp-x', 'tcp-y', 'tcp-z', 'tcp-r'];
let lastGood = 0,
  lastMeasurement = null,
  connected = false,
  interrupted = false,
  instance,
  reportedMode = false;

async function feedback(check, after = 0) {
  const id = ui.info?.instance_id;
  const deadline = performance.now() + 2500;
  while (performance.now() < deadline) {
    if (ui.state?.instance_id === id && lastGood >= after &&
        ui.feedbackAge < (ui.info.feedback_timeout ?? 0.2) && check(ui.state)) return;
    await sleep(45);
  }
  throw Error('尚未收到匹配的控制器反馈，请核对状态');
}

function jointText(q) {
  return native(q).map((x, i) => 'J' + (i + 1) + ' ' + fixed(x, 4) + (i === 2 ? ' mm' : '°')).join(' · ');
}
$('adopt-stop').onclick = () => ui.run(async () => {
  const candidate = ui.state?.stop_candidate;
  const generation = ui.session.generation;
  if (!candidate || !ui.authorized || ui.state.enabled) throw Error('请先核对失能停点');
  const dialog = $('confirm-stop-reference');
  $('review-positions').textContent = '动作 ' + candidate.motion_id.slice(0, 12) +
    ' · 停止保持：' + jointText(candidate.held_positions) +
    '；失能后：' + jointText(candidate.positions);
  dialog.returnValue = 'cancel';
  const accepted = await new Promise(resolve => {
    dialog.onclose = () => resolve(dialog.returnValue === 'adopt');
    dialog.showModal();
  });
  if (!accepted) return;
  if (!ui.authorized || generation !== ui.session.generation || ui.state.enabled ||
      candidate.disabled_ms !== ui.state.stop_candidate?.disabled_ms)
    throw Error('反馈或状态已变化，请重新核对停点');
  await ui.session.post('control/adopt-stop', { candidate, confirmed: true });
  await feedback((s) => s.last_adoption?.disabled_ms === candidate.disabled_ms &&
    !s.stop_candidate && !s.enabled && !s.motion && !s.command_ready);
  report('已采用实测停点，驱动保持失能', 'success');
});
function canClear(s) {
  return !!(ui.writable && ui.has('clear_fault') && s?.fault_review &&
    !ui.stopping && !ui.disabling && !s.motion && !s.streaming &&
    !s.running && !s.drag && !s.jog && !s.paused && !s.feedback_frozen &&
    !s.ros2_control?.armed && !s.ros2_control?.claimed && !s.ros2_control?.stopping &&
    [4, 5, 9].includes(s.robot_mode) &&
    (s.robot_mode !== 9 || s.controller_alarm?.groups?.some(g => g.length)));
}
$('clear-fault-check').onchange = () => {
  $('accept-clear-fault').disabled = !$('clear-fault-check').checked;
};
$('clear-fault').onclick = () => ui.run(async () => {
  const s = ui.state;
  if (!canClear(s)) throw Error('等待静止反馈和报警信息后再清除');
  const review = s.fault_review, generation = ui.session.generation;
  const dialog = $('confirm-clear-fault');
  $('clear-fault-detail').textContent = (s.enabled ? '驱动仍使能' : '驱动已失能') +
    ' · ' + (s.robot_mode === 9 ? alarmText(s.controller_alarm) : '恢复控制服务的停止状态');
  $('clear-fault-check').checked = false;
  $('accept-clear-fault').disabled = true;
  dialog.returnValue = 'cancel';
  const confirmed = await new Promise(resolve => {
    dialog.onclose = () => resolve(dialog.returnValue === 'clear' && $('clear-fault-check').checked);
    dialog.showModal();
  });
  if (!confirmed) return;
  if (!canClear(ui.state) || generation !== ui.session.generation ||
      JSON.stringify(review) !== JSON.stringify(ui.state.fault_review))
    throw Error('当前报警或设备状态已变化，请重新核对');
  ui.session.drop();
  ui.session.modeChange = true;
  ui.clearing = true;
  refresh();
  try {
    report('正在清除故障并确认停止状态');
    const result = await ui.session.post('clear-fault', { review, confirmed: true });
    await feedback(state => state.instance_id === result.instance_id &&
      state.command_generation === result.command_generation && !state.errors?.length &&
      !state.controller_alarm && !state.recovery_required && !state.stop_unconfirmed &&
      !state.command_ready && !state.motion && !state.streaming);
    report(ui.state.enabled ? '故障已清除 · 驱动仍使能，请重新核对目标' :
      '故障已清除 · 驱动已失能，可重新使能', 'success');
  } finally {
    ui.clearing = false;
    ui.session.modeChange = false;
  }
});
function confirmHardware() {
  $('confirm-workspace').checked = false;
  $('confirm-enable').disabled = true;
  const dialog = $('confirm');
  dialog.returnValue = 'cancel';
  return new Promise((resolve) => {
    dialog.onclose = () => resolve(dialog.returnValue === 'enable' && $('confirm-workspace').checked);
    dialog.showModal();
  });
}
$('confirm-workspace').onchange = () => {
  $('confirm-enable').disabled = !$('confirm-workspace').checked;
};
$('enable').onclick = () =>
  ui.run(async () => {
    const id = ui.state?.instance_id;
    const hardware = ui.info?.backend === 'hardware';
    if (hardware && !(await confirmHardware())) return;
    if (!ui.writable || ui.state.instance_id !== id || ui.state.recovery_required)
      throw Error('设备发生变化，请重新核实');
    if (hardware) {
      report('正在使能，等待驱动确认');
      await ui.session.hardwarePower(true, () => feedback((s) =>
        s.enabled && s.command_ready && !s.errors?.length, performance.now()));
    } else {
      await ui.session.post('enable');
      await feedback((s) => s.enabled && s.command_ready);
    }
    report(hardware ? '真机已使能' : '仿真已使能', 'success');
  });
$('disable').onclick = async () => {
  if (ui.disabling || ui.stopping || !ui.state?.enabled ||
      !ui.has('disable') || !ui.info?.dashboard_writable) return;
  // Power-off must remain accessible while a point or a jog is in progress.
  ui.disabling = true;
  lastPageMotion = null;
  motion.endJog();
  refresh();
  try {
    report('正在失能，等待驱动确认');
    await ui.session.hardwarePower(false, () =>
      feedback(s => !s.enabled && !s.command_ready && !s.motion, performance.now()));
    if (ui.state?.errors?.length || ui.state?.recovery_required || ui.state?.stop_unconfirmed)
      report('已确认驱动失能 · 仍需处理报警或核实停止');
    else if (ui.state?.last_disable?.outside_arrival_tolerance)
      report('已失能 · 失能后位置有变化，请在诊断页核对新起点');
    else report('已失能', 'success');
  } catch (error) {
    report(failure(error), 'error');
  } finally {
    ui.disabling = false;
    refresh();
  }
};
async function stop() {
  if (ui.stopping || !ui.stoppable) return;
  lastPageMotion = null;
  ui.stopping = true;
  motion.endJog();
  report('已请求停止，等待控制器确认');
  try {
    const result = await ui.session.stop();
    if (result?.stop_unconfirmed || result?.recovery_required) throw Error('未确认停止，请现场核实');
    await feedback(
      (s) =>
        !s.motion &&
        !s.streaming &&
        !s.command_ready &&
        !s.stop_unconfirmed &&
        !s.recovery_required &&
        !s.errors?.length &&
        !s.ros2_control?.armed &&
        !s.ros2_control?.claimed &&
        !s.ros2_control?.stopping,
      performance.now(),
    );
    report(
      ui.state?.enabled ? '已停止，驱动仍使能。结束工作请失能。' : '已停止，驱动未使能。',
      'success',
    );
  } catch (error) {
    report('停止未确认：' + failure(error), 'error');
  } finally {
    ui.stopping = false;
    refresh();
  }
}
$('stop').onclick = stop;
$('stop-during-clear').onclick = () => {
  $('confirm-clear-fault').close('cancel');
  stop();
};
$('stop-during-review').onclick = () => {
  $('confirm-stop-reference').close('cancel');
  stop();
};
window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && !e.repeat && !document.querySelector('dialog[open]')) {
    e.preventDefault();
    stop();
  }
});
$('help').onclick = () => $('guide').showModal();

function section() {
  const name = location.hash.slice(1);
  ui.tab = Object.hasOwn(sections, name) ? name : 'control';
  $('section-title').textContent = sections[ui.tab];
  for (const link of $$('[data-tab]')) {
    if (link.dataset.tab === ui.tab) link.setAttribute('aria-current', 'page');
    else link.removeAttribute('aria-current');
  }
  $$('[data-panel]').forEach((el) => (el.hidden = el.dataset.panel !== ui.tab));
  document.querySelector('.panels').scrollTop = 0;
  if (ui.tab !== 'control') motion.leave();
  if (ui.info) {
    inspector.enter(ui.tab);
    if (ui.tab === 'calibration') calibration.read();
  }
  refresh();
}
window.addEventListener('hashchange', section);

function refresh() {
  const s = ui.state,
    hardware = ui.info?.backend === 'hardware';
  const writable = ui.writable;
  const idle = writable && !ui.busy && !ui.stopping && !ui.disabling && !s?.motion && !s?.streaming;
  $('source').className = 'pill ' + (hardware ? 'hardware' : 'sim');
  $('source').textContent = ui.info ? (hardware ?
    (ui.info.dashboard_writable ? '真机 · HARDWARE' : '真机 · 只读') : '仿真 · SIM') : '连接中';
  $('frame-brief').textContent = s && hardware ? '用户 ' + (s.user ?? '—') + ' / 工具 ' + (s.tool ?? '—')
    : '坐标 · ' + (s?.frames?.tcp?.active || '—');
  $('ratio-brief').hidden = !hardware;
  $('ratio-brief').textContent = Number.isFinite(s?.speed_scaling) ? '倍率 ' + s.speed_scaling + '%' : '倍率 —';
  const faulted = !!(s?.errors?.length || s?.stop_unconfirmed || s?.recovery_required);
  const guiding = !faulted && s?.connected && (s.mode === 'drag' || s.physical_teach?.pending);
  const stopped = s?.stop_latched && s.enabled && !faulted && !s.motion && !s.streaming &&
    !s.ros2_control?.armed && !s.ros2_control?.claimed && !s.ros2_control?.stopping;
  const settling = stopped && s.external_power && !s.attachable;
  $('alarm-brief').textContent = !s ? '诊断日志' : faulted ? '故障 · 查看日志' : '运行日志';
  $('alarm-brief').classList.toggle('faulted', faulted);
  $('light').className = 'light ' + (s ? 'online' : 'offline');
  $('connection').textContent = s ? '已连接' : '反馈中断';
  $('age').textContent = s ? Math.round(ui.feedbackAge * 1000) + ' ms' : '—';
  const clearVisible = hardware && ui.info.dashboard_writable && ui.has('clear_fault') && (faulted || ui.clearing);
  $('clear-fault').hidden = !clearVisible;
  $('clear-fault').disabled = ui.busy || !canClear(s);
  $('clear-fault').textContent = ui.clearing ? '清除中…' : '清除故障';
  $('enable').hidden = clearVisible || !!guiding || !!(s?.enabled && s?.robot_mode === 9) || ui.motionReady || !!s?.motion || !!s?.streaming;
  $('enable').querySelector('span').textContent = s?.enabled
    ? '重新使能'
    : hardware
      ? '使能真机'
      : '使能仿真';
  const outside = s?.rearm_outside_anchor ?? (hardware && s?.wide_motion &&
    s.last_motion?.status === 'aborted' && s.fine_anchor?.some((q,i) =>
      Math.abs(q - s.positions[i]) > s.hardware_step_limit?.[i]));
  const candidate = ui.has('adopt_verified_stop') && s?.stop_candidate;
  $('stop-review').hidden = !candidate;
  if (candidate) {
    $('stop-coordinates').textContent = '失能后：' + jointText(candidate.positions);
    $('adopt-stop').disabled = !idle || !ui.authorized || s.enabled || s.errors?.length ||
      s.recovery_required || s.stop_unconfirmed || s.ros2_control?.armed || s.ros2_control?.claimed;
  }
  $('enable').disabled = !idle || settling || !ui.has('enable') || !!s?.errors?.length ||
    !!s?.recovery_required || !!s?.stop_unconfirmed || !!outside || !!s?.outside_workcell ||
    !!s?.outside_command_limits?.length || !!s?.enable_issue;
  $('disable').hidden = !s?.enabled;
  $('disable').disabled = !ui.info?.dashboard_writable || ui.disabling || ui.clearing || ui.stopping || !ui.has('disable');
  $('stop').disabled = !ui.stoppable || ui.stopping;
  $('mode').textContent = !s
    ? '离线'
    : s.stop_unconfirmed || s.recovery_required || s.errors?.length
      ? s.enabled
        ? '故障 · 仍使能'
        : '故障 · 未使能'
      : guiding && !s.physical_teach?.active ? '等待停稳'
      : stopped ? '已停止 · 仍使能' : statusText[s.mode] || s.mode;
  $('mode').className = 'pill ' + (!s || s.errors?.length ? 'bad' : s.enabled ? 'ok' : '');
  $('command-state').textContent = !s ? '等待状态'
    : guiding ? (s.physical_teach?.active ? '手动拖动中 · 松开后同步位置' : '等待停稳 · 同步当前位置')
    : s.motion?.kind === 'point' ? '定位中 · ' + s.motion.interpolation
    : ui.outsideControl && ui.info?.dashboard_writable ? '等待驱动就绪'
    : !writable ? '只读'
    : s.motion || s.streaming ? '运动中'
    : settling ? '已停止 · 等待驱动稳定'
    : stopped && s.attach_pending ? '已停止 · 可发送新指令'
    : stopped && !outside && !s.outside_workcell ? '已停止 · 等待控制器就绪'
    : s.command_ready ? '可发送运动指令' : '运动未就绪';
  $('engine').textContent = ui.info?.control_framework || '—';
  $('engine').title = ui.info?.namespace || '';
  const issues = [];
  if (!s && hardware && !ui.session.modeChange) {
    issues.push('反馈中断：无法确认停止或失能。请核实现场状态。');
  } else if (s) {
    if (s.stop_unconfirmed) issues.push('停止未确认' + (s.enabled ? '，驱动仍使能' : ''));
    if (!guiding && !s.stop_unconfirmed && !s.recovery_required) {
      if (s.enable_issue) issues.push(s.enable_issue);
      else if (s.outside_workcell && !s.outside_command_limits?.length)
        issues.push('当前姿态超出上层指定的工作区，请核对现场范围。');
      else if (outside) issues.push(candidate ? '上次运动中止，请先核对停点。' :
        '上次会话的点动起点已失效，尚无可核对的停点。这不是机器人定位误差。');
      else if (ui.outsideControl && ui.info?.dashboard_writable)
        issues.push('驱动已使能，等待空闲和稳定反馈。');
    }
    if (s.robot_mode === 9 || s.controller_alarm) {
      issues.push(alarmText(s.controller_alarm));
      if (s.controller_alarm?.groups?.[0]?.includes(18) && s.last_motion?.interpolation === 'MovL' &&
          s.last_motion.id === s.last_fault?.motion_id) {
        const driver = driverFailure(s);
        const tip = extensionHint(driver?.start_positions, driver?.positions);
        if (tip) issues.push(tip);
      }
      if (clearVisible) issues.push('确认静止并排除报警原因后，点击「清除故障」。');
      else issues.push('请在 DobotStudio Pro 中核对并处理报警。');
    } else if (s.errors?.length) {
      const driver = driverFailure(s);
      const detail = driver?.error;
      const frozen = s.recovery_required && frozenAtFault(s.last_fault);
      if (frozen) {
        const phase = !s.last_fault.motion_id && s.last_fault.feedback.robot_mode === 5
          ? '空闲时' : '故障时';
        issues.push(phase + '设备时间戳已连续 ' + fixed(frozen.freeze_ms, 0) + ' ms 未更新');
      } else if (driver?.jog_axis) {
        issues.push(driver.jog_axis + ' 点动中止：' + faultSummary(detail));
        if (driver.stop_confirmed) issues.push('原点动已停稳，控制服务需要恢复');
      } else issues.push(faultSummary(detail || s.last_fault?.reason || s.errors[0]));
    }
    if ((s.stop_unconfirmed || s.recovery_required) && s.robot_mode !== 9 && !s.controller_alarm) {
      issues.push(
        clearVisible ? '确认机械臂静止并排除故障后，点击「清除故障」。' : ui.stoppable
          ? '先在现场确认静止并排除故障，再点「停止」恢复。' +
              (s.enabled ? '待确认后，点「失能」。' : '')
          : '请在现场核实静止并通过授权控制器恢复，本页只读。',
      );
    }
  }
  if (s?.outside_command_limits?.length && s.robot_mode !== 9 && !s.motion)
    issues.push(s.outside_command_limits.join(', ') + ' 超出指令范围');
  $('warning').hidden = !issues.length;
  const warning = [...new Set(issues)].join(' · ');
  if ($('warning').textContent !== warning) $('warning').textContent = warning;
  const editing = ui.tab !== 'control' && ui.tab !== 'diagnostics';
  $('read-only').hidden = !s || ui.outsideControl || (writable && (!editing || ui.configurable));
  $('read-only').textContent = !writable
    ? (ui.has('control_lease') ? '当前后台为旧版本，请更新后台后再操作。' : '只读连接 · 本页面不能发送控制命令或执行停止。')
    : '请先停止运动并确认已保持，再进行配置或采样。';
  const pose = s?.tcp_pose && xyzr(s.tcp_pose);
  ids.forEach((id, i) => ($(id).textContent = pose ? fixed(pose[i], 2) : '—'));
  $('tcp-name').textContent = (s?.frames?.tcp?.active || 'flange') + ' · 基座';
  if (ui.tab === 'control') motion.update();
  inspector.refresh();
  calibration.refresh();
}

function disconnect(reason) {
  if (connected) {
    trace.note('disconnect', { reason, feedback_age_ms: Math.round(ui.feedbackAge * 1000),
      source_ms: ui.state?.timestamp_ms });
    connected = false;
    interrupted = !!(ui.state?.motion || ui.busy || ui.state?.streaming);
    if (!ui.session.modeChange) ui.session.drop();
    ui.state = null;
    motion.endJog();
    ui.viewer?.update(null);
    telemetry.update(null);
    if (ui.stopping) report('停止确认中 · 暂无新反馈，请等待实测结果');
    else if (ui.session.modeChange) report('驱动切换中 · 暂无新反馈，运动已锁定');
    else report(reason, 'error');
    refresh();
  } else {
    if (!lastGood) report(reason, 'error');
  }
}

async function acceptState(s, transport) {
  const received = performance.now();
  if (!Number.isFinite(s?.feedback_age) || s.feedback_age < 0)
    throw Error('反馈缺少有效的测量时间');
  if (Number.isFinite(s?.web_sent_ms)) {
    const flight = Date.now() - s.web_sent_ms;
    if (flight < -100 || flight >= 200) throw Error('页面收到延迟反馈');
    s.feedback_age += Math.max(0, flight) / 1000;
  }
  // A fresh HTTP response may contain the same ROS snapshot as the last
  // WebSocket message. Receiving it again must never reset the device age.
  if (s.backend === 'hardware') {
    if (!Number.isSafeInteger(s.timestamp_ms) || s.timestamp_ms <= 0)
      throw Error('设备反馈缺少时间戳');
    const prior = lastMeasurement;
    if (prior && prior.instance === s.instance_id && prior.generation === s.feedback_generation) {
      if (s.timestamp_ms < prior.stamp) throw Error('设备反馈时间倒退');
      if (s.timestamp_ms === prior.stamp)
        s.feedback_age = Math.max(s.feedback_age, (received - prior.measuredAt) / 1000);
    }
  }
  if (
    !s?.connected ||
    packetAge(s, s.feedback_age) >= (ui.info?.feedback_timeout ?? 0.2) ||
    !Array.isArray(s.positions) ||
    s.positions.length !== 4 ||
    !s.positions.every(Number.isFinite) ||
    !Array.isArray(s.velocities) ||
    s.velocities.length !== 4 ||
    !s.velocities.every(Number.isFinite)
  )
    throw Error(s?.errors?.join(' · ') || '等待有效的四轴反馈');
  if (!ui.info || instance !== s.instance_id) {
    if (instance) {
      ui.session.drop();
      disconnect('控制器实例已变更，需重新使能');
    }
    const info = await request('info');
    if (
      info.instance_id !== s.instance_id ||
      info.backend !== s.backend ||
      info.joint_names?.join(',') !== 'joint1,joint2,joint3,joint4' ||
      info.joint_names.join(',') !== s.joint_names?.join(',')
    )
      throw Error('设备身份与反馈不一致');
    instance = s.instance_id;
    ui.info = info;
    ui.settings = null;
    reportedMode = false;
  }
  if (packetAge(s, s.feedback_age) + (performance.now() - received) / 1000 >= (ui.info.feedback_timeout ?? 0.2))
    throw Error('核对设备期间反馈已过期');
  const reconnected = !connected && reportedMode;
  if (s.backend === 'hardware') {
    lastMeasurement = {
      instance: s.instance_id, generation: s.feedback_generation,
      stamp: s.timestamp_ms, measuredAt: received - s.feedback_age * 1000,
    };
  }
  lastGood = received;
  connected = true;
  ui.state = s;
  trace.state(s, transport);
  ui.viewer?.update(s);
  telemetry.update(s);
  if (!reportedMode) {
    reportedMode = true;
    report('已连接 ' + ui.info.model + ' · ' + (ui.info.namespace || ui.info.backend));
    inspector.initialize();
    calibration.initialize();
  } else if (reconnected && !ui.session.modeChange && !ui.stopping && !showRecoveredResult(s) && !ui.busy) {
    if (s.stop_unconfirmed || s.recovery_required || s.errors?.length)
      report(ui.has('clear_fault') && ui.info.dashboard_writable ?
        '反馈已恢复，请核对现场后点击「清除故障」' : '反馈已恢复，控制器仍有故障，请核对停止状态', 'error');
    else if (interrupted || s.motion || s.streaming)
      report('反馈已恢复，请核对运动结果及当前状态；未重发命令');
    else report('反馈已恢复 · ' + (s.enabled ? '驱动仍使能' : '未使能'));
  }
  refresh();
}

// State-only stream: retain one latest sample even if a view change or the
// initial identity lookup takes longer than a hardware publication period.
async function listen() {
  let socket = null, lastFrame = 0, latest = null, retryAfter = 0;
  const open = () => {
    const uri = new URL('/ws/state', location.href);
    uri.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    const channel = new WebSocket(uri);
    socket = channel;
    lastFrame = performance.now();
    channel.onmessage = ({data}) => {
      if (channel !== socket) return;
      try {
        latest = JSON.parse(data);
        lastFrame = performance.now();
      } catch { channel.close(); }
    };
    channel.onclose = () => {
      if (socket !== channel) return;
      socket = null;
      latest = null;
      retryAfter = performance.now() + 1400;
    };
  };
  while (true) {
    try {
      // Leave time for an HTTP read before the 120 ms wide-motion gate.
      // A fresh arrival can already carry an older measurement. Discard
      // the old channel so delayed messages cannot overtake the snapshot.
      const silence = performance.now() - lastFrame;
      if (socket && !latest && (silence > 85 || (silence > 48 && ui.feedbackAge >= 0.085))) {
        trace.note('stream_silence', { silence_ms: Math.round(silence),
          feedback_age_ms: Math.round(ui.feedbackAge * 1000) });
        socket.close();
        socket = latest = null;
        retryAfter = performance.now() + 1400;
      }
      if (latest) {
        const next = latest;
        latest = null;
        await acceptState(next, 'websocket');
      } else if (!socket) {
        await acceptState(await request('state'), 'http');
        if (ui.info?.state_stream && performance.now() > retryAfter && window.WebSocket &&
            !ui.state.motion && !ui.state.streaming && !ui.busy && !ui.stopping) open();
      }
      await sleep(socket ? 8 : ui.feedbackAge >= 0.065 ? 12 : 28);
    } catch (error) {
      if (socket) socket.close();
      socket = latest = null;
      disconnect(failure(error));
      await sleep(120);
    }
  }
}
setInterval(() => {
  if (!connected) return;
  const age = ui.feedbackAge;
  if (packetAge(ui.state, age) >= (ui.info.feedback_timeout ?? 0.2)) {
    disconnect('反馈超时，已停止发送控制命令');
    return;
  }
  $('age').textContent = Math.round(age * 1000) + ' ms';
  if (age >= 0.12 && ui.tab === 'control' && !$('wide-execute').disabled) motion.update();
}, 12);
section();
// Creating the WebGL context and loading the model can block the UI thread
// for an entire feedback window. Start with a fresh measurement afterwards,
// but never let a slow or unavailable viewer prevent the dashboard connecting.
const viewerReady = import('./viewer.js')
  .then(async ({ Viewer }) => {
    const viewer = (ui.viewer = new Viewer());
    viewer.update(ui.state);
    await viewer.load();
  })
  .catch((error) => {
    $('scene-status').hidden = false;
    $('scene-status').textContent = '三维视图不可用 · ' + error.message;
  });
Promise.race([viewerReady, sleep(350)]).then(listen);
