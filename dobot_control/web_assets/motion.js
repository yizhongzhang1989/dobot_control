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
  request,
  roundDisplay,
  si,
  xyzr,
  yaw,
} from './common.js';
import { setupPoint } from './point.js';
import { createHandles } from './handles.js';
import { setupWide } from './wide.js';
import { setupJog } from './jog.js';
import { setupRehearsal } from './rehearsal.js';
import { bounds, jointAcceleration, paintRange } from './targets.js';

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

export function setupMotion(ui) {
  const inputs = fields('joint-target', axisLabels);
  const cart = fields('cart-target'),
    via = fields('via');
  const rows = [],
    points = [];
  let draft = false,
    cartDraft = false,
    tab = 'joint',
    revision = null;
  const preview = (joints, target) => ui.viewer?.preview(joints, target);
  const wide = setupWide(ui, preview);
  const rehearsal = setupRehearsal(ui);
  const point = setupPoint(ui, cart, preview);
  const fineAcc = jointAcceleration(ui, $('fine-options'), 'fine-acc', '精调加速度');
  let wideMode = false, pointMode = false, instance;
  const physical = () => ui.info?.backend === 'hardware';
  const ref = () => ui.state?.frames?.reference || ui.frames?.reference;
  const reference = () => $('cart-frame').value === 'reference' && ref();
  const draftPose = () => ui.state.wide_joint?.held_tcp_pose ?? ui.state.tcp_pose;
  const currentPose = () => (reference() ? relative(draftPose(), ref(), true) : draftPose());
  const tcpRanges = cart.map((field, i) => {
    const label = elem('label', cartLabels[i]);
    const range = elem('input');
    range.type = 'range';
    range.step = 'any';
    range.id = 'cart-range-' + i;
    range.setAttribute('aria-label', cartLabels[i] + ' 编辑目标');
    range.oninput = () => {
      field.value = fixed(range.valueAsNumber, 4);
      field.dispatchEvent(new Event('input'));
    };
    label.append(range);
    $('cart-ranges').append(label);
    return range;
  });
  function syncTcpRanges() {
    const shift = reference() ? xyzr(relative(pose([0, 0, 0, 0]), ref(), true)) : [0, 0, 0, 0];
    tcpRanges.forEach((range, i) => {
      const [lo, hi] = bounds(ui, true, i);
      const center = i < 3 ? shift[i] : 0;
      range.min = lo + center;
      range.max = hi + center;
      const value = cart[i].valueAsNumber;
      if (Number.isFinite(value)) range.value = value;
      range.disabled = !!(ui.busy || ui.state.motion || ui.state.streaming);
      paintRange(range);
    });
  }
  let handleTool = 'xyz';
  const handles = createHandles(
    () => !ui.busy && !ui.state?.motion && !ui.state?.streaming,
    (_, values) => {
      point.invalidate();
      cartDraft = true;
      const target = pose(values);
      fill(cart, xyzr(reference() ? relative(target, ref(), true) : target));
      syncTcpRanges();
      refreshDraft();
      showHandles();
    },
    done => {
      if (done && point.enabled()) ui.run(() => point.check('tcp'));
    },
  );
  function showHandles() {
    const visible = tab === 'tcp' && ui.tab === 'control' && ui.state?.tcp_pose &&
      (!physical() || point.enabled());
    $('drag-tools').hidden = !visible;
    const values = cart.map(el => el.valueAsNumber);
    let goal = null;
    if (visible && handleTool !== 'off') {
      if (!cartDraft) goal = xyzr(draftPose());
      else if (values.every(Number.isFinite))
        goal = reference() ? xyzr(relative(pose(values), ref())) : values;
    }
    handles.show(ui.viewer, handleTool, goal);
    for (const b of $$('[data-handle]'))
      b.setAttribute('aria-pressed', String(b.dataset.handle === handleTool));
  }
  for (const button of $$('[data-handle]'))
    button.onclick = () => {
      handleTool = button.dataset.handle;
      showHandles();
    };
  const canMove = () => ui.authorized && ui.state?.command_ready && !ui.busy && !ui.state?.streaming;
  const available = (cap) => canMove() && ui.has(cap);
  const jog = setupJog(ui, canMove, update);
  // Keep stationary joints at the verified setpoint, not the latest encoder
  // quantization. The controller publishes measured values on any real drift.
  const held = () => ui.outsideControl ? ui.state.positions :
    (ui.state.wide_joint?.held ?? ui.state.control_positions ?? ui.state.positions);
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
    if (tab === 'rehearsal' || (pointMode && tab === 'joint')) return;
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
    if (point.enabled()) point.invalidate();
    cartDraft = false;
    if (ui.state?.tcp_pose) fill(cart, xyzr(currentPose()));
    if (ui.state?.positions?.length) syncTcpRanges();
    refreshDraft();
  }
  function updateRange(row, x, i) {
    const value = x / factors[i];
    row.range.value = value;
    paintRange(row.range);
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
        jog.bind(button, axisLabels[i] + (sign < 0 ? '-' : '+'), jog.continuous);
        button.onclick = () => !jog.continuous() &&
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
    const body = { positions: q, acc_j: fineAcc.value() };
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
      if (point.enabled()) return point.check('tcp');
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
      if (point.enabled()) point.invalidate();
      cartDraft = true;
      syncTcpRanges();
      refreshDraft();
    };
  $('execute-cart').onclick = () =>
    ui.run(async () => {
      if (point.enabled()) {
        await point.execute('tcp');
        syncPose();
        return;
      }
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

  const endJog = () => {
    jog.release();
    handles.cancel();
  };
  window.addEventListener('blur', endJog);
  document.addEventListener('visibilitychange', endJog);
  cartLabels.forEach((label) => {
    const row = elem('div', undefined, 'line');
    row.append(elem('strong', label));
    for (const sign of [-1, 1]) {
      const b = elem('button', sign < 0 ? '−' : '+', 'jog');
      b.setAttribute('aria-label', label + (sign < 0 ? ' 负向' : ' 正向') + '按住点动');
      jog.bind(b, label + (sign < 0 ? '-' : '+'), jog.enabled);
      row.append(b);
    }
    $('twists').append(row);
  });

  function update() {
    const s = ui.state;
    if (!s || !ui.info) {
      jog.release();
      handles.show(ui.viewer, 'off', null);
      $('drag-tools').hidden = true;
      point.invalidate();
      rehearsal.suspend();
      wide.disconnect();
      $$('#control button, #control input, #control select').forEach((b) => (b.disabled = true));
      return;
    }
    const rev = [
      s.instance_id, s.frames?.revision, s.feedback_generation, s.last_adoption?.adopted_ms,
      s.external_power, s.takeover_generation, s.physical_teach?.active, s.physical_teach?.pending,
      ...(physical() ? [ui.session.generation, s.enabled, s.ros2_control?.armed] : []),
    ].join(':');
    if (rev !== revision) {
      revision = rev;
      wide.reset();
      draft = cartDraft = false;
      points.length = 0;
      buildRows();
      syncJoints();
      if (point.enabled() && s.positions?.length === 4) point.sync();
      syncPose();
      fill(via, null);
      renderPoints();
    }
    $$('#control input,#control select,#control button').forEach((b) => {
      if (!b.closest('#twists, [data-action-panel="wide"]')) b.disabled = false;
    });
    if (instance !== s.instance_id) {
      instance = s.instance_id;
      pointMode = point.enabled();
      wideMode = false;
    }
    if (!point.enabled()) pointMode = false;
    if (!wide.ready()) wideMode = false;
    $('joint-mode').hidden = tab !== 'joint' || !wide.ready();
    $('wide-guide').hidden = !wide.ready();
    for (const [id, active] of [
      ['joint-fine', !wideMode && !pointMode],
      ['joint-point', pointMode],
      ['joint-wide', wideMode],
    ]) {
      $(id).setAttribute('aria-pressed', String(active));
      $(id).disabled = !!(ui.busy || ui.stopping || s.motion || s.streaming);
    }
    const panel = tab === 'joint' && pointMode ? 'point' : tab === 'joint' && wideMode ? 'wide' : tab;
    $('rehearsal-tab').hidden = !ui.info.joint_preview;
    $$('[data-action-panel]').forEach((p) => (p.hidden = p.dataset.actionPanel !== panel));
    showHandles();
    if (panel !== 'tcp') point.update(panel);
    if (panel === 'point') return;
    if (panel === 'rehearsal') return rehearsal.update();
    if (panel === 'wide') return wide.update();
    fineAcc.update(1, ui.busy || s.motion || s.streaming);
    $('jog-mode-label').hidden = !jog.enabled();
    $('jog-mode').disabled = !!(jog.active || s.streaming || s.motion || ui.busy);
    $('step-label').hidden = $('step-unit').hidden = jog.continuous();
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
        if (jog.continuous()) {
          button.title = jog.hint;
          button.disabled = jog.disabled(button);
        }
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
    $('cart-availability').textContent = physical() && !point.enabled() ? '当前部署未开放 TCP 控制。' : '';
    $('jog-tcp').hidden = !jog.enabled();
    $('execute-path').disabled = !available('trajectory') || physical() || !points.length;
    $('path-availability').textContent = physical() ? '真机不支持时间轨迹。' : '';
    if (panel === 'tcp') {
      point.update(panel);
      syncTcpRanges();
    }
    if (jog.enabled() && panel === 'tcp') {
      $('jog-hint').textContent = jog.hint;
      $$('#twists button').forEach(b => {
        b.disabled = jog.disabled(b);
      });
    }
    const clearance = s.wide_joint?.axes?.slice(0, 2).find((a) => !a.available)?.reason;
    $('limits-note').textContent = jog.continuous() ? jog.hint : ui.outsideControl ? '仅显示实测关节，未使用上次会话的点动位置。' : smallSteps.length
      ? smallSteps.join('、') + ' 步长未超出到位容差，请选择更大步长。'
      : physical()
        ? (s.hardware_anchor ? '± 点动一次，到位后更新范围。' : '使能前仅预览。') +
          (clearance ? '大行程：' + clearance : '')
        : '± 立即点动一次；滑块和输入框只修改预览。';
  }
  function choose(name) {
    point.invalidate();
    if (tab === 'rehearsal' && name !== tab) rehearsal.leave();
    tab = name;
    endJog();
    $$('[data-motion]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.motion === name)));
    update();
    refreshDraft();
  }
  $('joint-point').onclick = () => {
    if (!point.enabled()) return;
    point.invalidate();
    pointMode=true;
    wideMode=false;
    draft=false;
    update();
  };
  $('joint-wide').onclick = () => {
    point.invalidate();
    pointMode=false;
    if (!wide.ready()) return;
    if (!wideMode) wide.reset();
    wideMode = true;
    draft = false;
    update();
  };
  $('joint-fine').onclick = () => {
    point.invalidate();
    pointMode=false;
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
      point.invalidate();
      endJog();
      rehearsal.leave();
      if (wideMode) wide.reset();
      preview();
    },
  };
}
