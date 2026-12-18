import { $, axisLabels, elem, fields, fill, fixed, native, number, rad, request, si, yaw } from './common.js';

const text = (q) => native(q).map((v, i) => fixed(v, 2) + (i === 2 ? ' mm' : '°')).join(' / ');
const identity = (s) => [s?.instance_id, s?.frames?.revision ?? s?.frames_revision, s?.feedback_generation,
  s?.takeover_generation].join(':');

export function setupRehearsal(ui) {
  const inputs = fields('preview-joints', axisLabels);
  const flange = fields('flange-input'), options = $('flange-options');
  let lookup = 0, solving = false, solutions = null;
  const measured = [];
  const points = [], summary = $('preview-summary'), play = $('preview-play'), scrub = $('preview-scrub');
  let source, result, generation = 0, busy = false, animation = null, suspended = false;
  function pause() {
    if (animation !== null) cancelAnimationFrame(animation);
    animation = null;
    play.textContent = '播放';
  }
  function invalidate(message = '') {
    generation++;
    pause();
    busy = false;
    result = null;
    suspended = false;
    $('preview-player').hidden = true;
    summary.textContent = message;
    summary.dataset.kind = message ? 'warn' : '';
    ui.viewer?.rehearse?.(null);
  }
  function suspend() {
    if (solving || solutions) resetSolutions();
    if (busy) return invalidate('反馈已中断，重新检查后再预演。');
    if (!result || suspended) return;
    pause();
    suspended = true;
    ui.viewer?.rehearse?.(null);
    play.textContent = '继续';
    play.disabled = scrub.disabled = true;
    ui.report('反馈暂不可用，预演已暂停。恢复后请核对起点。');
  }
  function stillCurrent(review) {
    const s = ui.state;
    return s?.connected && !s.motion && !s.streaming && !s.errors?.length &&
      !s.stop_unconfirmed && !s.recovery_required && ['idle', 'disabled'].includes(s.mode) &&
      ui.packetAge < 0.2 && identity(s) === source &&
      review.start.every((x, i) => Math.abs(x - (s.control_positions ?? s.positions)[i]) <= ui.info.joint_goal_tolerances[i]);
  }
  function resetSolutions() {
    lookup++;
    solving = false;
    solutions = null;
    options.replaceChildren();
  }
  function fillFlange() {
    resetSolutions();
    const pose = ui.state?.flange_pose;
    measured.length = 0;
    if (!pose) return fill(flange, null);
    // Preserve the full radius at the straight-arm limit.
    const values = [...pose.position.map(x => x * 1000), yaw(pose) / rad];
    flange.forEach((el, i) => {
      measured[i] = values[i];
      el.value = fixed(values[i], 3);
    });
  }
  flange.forEach((el, i) => {
    el.oninput = () => {
      measured[i] = undefined;
      resetSolutions();
    };
  });
  $('flange-live').onclick = fillFlange;
  $('flange-solve').onclick = async () => {
    if (solving || !ui.info?.flange_preview) return;
    resetSolutions();
    const version = lookup;
    solving = true;
    options.textContent = '正在计算…';
    try {
      const [x, y, z, r] = flange.map((el, i) => measured[i] ?? number(el));
      const review = await request('flange-preview', { xyzr_si: [x / 1000, y / 1000, z / 1000, r * rad] });
      if (lookup !== version) return;
      if (identity(review) !== source || !stillCurrent(review) || review.motion_authorized !== false)
        throw Error('起点或控制器已变化，请重新查找。');
      solutions = review;
      options.replaceChildren(elem('p', '仅列出关节解。选取后可添加点位并生成预演。', 'hint'));
      for (const item of review.candidates) {
        const row = elem('div', undefined, 'line preview-point');
        const choose = elem('button', '选取', 'link');
        const current = item.positions.every((x, i) =>
          Math.abs(x - review.start[i]) <= ui.info.joint_goal_tolerances[i]);
          choose.onclick = () => {
          if (solutions !== review || !stillCurrent(review)) return resetSolutions();
          fill(inputs, native(item.positions));
          $('flange-picker').open = false;
          inputs[0].focus();
        };
        row.append(elem('span', (current ? '实测附近 · ' : '') + text(item.positions)), choose);
        options.append(row);
      }
    } catch (e) {
      if (lookup === version) options.textContent = e.message;
    } finally {
      if (lookup === version) solving = false;
    }
  };
  function render() {
    const list = $('preview-points');
    list.replaceChildren();
    $('preview-count').textContent = '点位列表 · ' + points.length + ' / 32';
    if (!points.length) list.append(elem('p', '填入关节值后添加点位，可连续添加多个点。', 'hint'));
    points.forEach((q, index) => {
      const row = elem('div', undefined, 'line preview-point');
      const select = elem('button', 'P' + (index + 1), 'link');
      select.onclick = () => {
        fill(inputs, native(q));
        if (result) seek((index + 1) * result.step_count);
      };
      const remove = elem('button', '移除', 'link');
      remove.onclick = () => {
        invalidate();
        points.splice(index, 1);
        render();
      };
      row.append(select, elem('span', text(q)), remove);
      list.append(row);
    });
    update();
  }
  function update() {
    const s = ui.state;
    if (!s) return;
    if (source !== identity(s)) {
      invalidate();
      source = identity(s);
      $('flange-picker').hidden = !ui.info.flange_preview;
      fillFlange();
      points.length = 0;
      fill(inputs, native(s.control_positions ?? s.positions));
      const lower = native(ui.info.joint_limits.map(x => x.lower));
      const upper = native(ui.info.joint_limits.map(x => x.upper));
      inputs.forEach((el,i) => {
        el.min = lower[i];
        el.max = upper[i];
      });
      render();
      return;
    }
    if (solutions && !stillCurrent(solutions)) resetSolutions();
    $('flange-live').disabled = !s.flange_pose;
    $('flange-solve').disabled = solving || !!s.feedback_frozen || !!s.motion || !!s.streaming || !!s.errors?.length ||
      !!s.recovery_required || !!s.stop_unconfirmed;
    if (result && !stillCurrent(result)) {
      if (ui.packetAge >= 0.2) suspend();
      else invalidate('实测起点或状态已变化，请重新检查。');
    }
    if (result && suspended && stillCurrent(result)) {
      play.disabled = scrub.disabled = false;
      play.textContent = '继续';
    }
    $('preview-check').disabled = !points.length || busy || !!s.feedback_frozen || !!s.motion || !!s.streaming ||
      !!s.errors?.length || !!s.recovery_required || !!s.stop_unconfirmed;
    $('preview-add').disabled = busy || points.length >= 32;
    $('preview-clear').disabled = !points.length;
  }
  function show(index) {
    if (!ui.state || ui.packetAge >= 0.2) return suspend();
    if (!result || !stillCurrent(result)) return invalidate('预演已失效，请重新检查。');
    if (suspended) {
      suspended = false;
      ui.viewer?.rehearsalPath?.(result.samples);
    }
    const q = result.samples[index];
    const segment = Math.max(1, Math.ceil(index / result.step_count));
    scrub.value = index;
    scrub.style.setProperty('--fill', 100 * index / Number(scrub.max) + '%');
    $('preview-index').textContent = 'P' + segment + ' · ' + Math.round(index / scrub.max * 100) + '%';
    $('preview-pose').textContent = text(q);
    ui.viewer?.rehearse?.(q);
  }
  function seek(index) {
    pause();
    show(index);
  }
  $('preview-live').onclick = () => fill(inputs, native(ui.state.control_positions ?? ui.state.positions));
  $('preview-add').onclick = () => {
    try {
      const q = si(inputs.map(number));
      if (points.length >= 32) return;
      invalidate();
      points.push(q);
      render();
    } catch (e) { ui.report(e.message, 'error'); }
  };
  $('preview-clear').onclick = () => {
    invalidate();
    points.length = 0;
    render();
  };
  $('preview-check').onclick = async () => {
    if (busy || !points.length) return;
    invalidate();
    busy = true;
    const version = generation;
    summary.textContent = '正在生成预演…';
    update();
    try {
      const review = await request('joint-preview', { waypoints: points });
      if (generation !== version) return;
      if (identity(review) !== source ||
          !stillCurrent(review) || review.motion_authorized !== false)
        throw Error('预演期间起点或控制器发生变化，请重新检查。');
      result = review;
      const singular = review.segments.filter(x => x.near_singularity);
      summary.dataset.kind = singular.length ? 'warn' : 'preview';
      summary.textContent = '预演 ' + points.length + ' 段 · 未检查自碰撞';
      if (singular.length) summary.append(elem('div', singular.map(x => 'P' + x.index).join('、') +
        ' 接近伸直奇异位形，注意笛卡尔速度。'));
      $('preview-player').hidden = false;
      scrub.max = review.samples.length - 1;
      ui.viewer?.rehearsalPath?.(review.samples);
      seek(Number(scrub.max));
    } catch (e) {
      if (generation === version) invalidate(e.message);
    } finally {
      if (generation === version) {
        busy = false;
        update();
      }
    }
  };
  scrub.oninput = () => seek(scrub.valueAsNumber);
  play.onclick = () => {
    if (!result) return;
    if (animation !== null) return pause();
    const initial = scrub.valueAsNumber >= Number(scrub.max) ? 0 : scrub.valueAsNumber;
    const start = performance.now();
    play.textContent = '暂停';
    function tick(now) {
      const next = Math.min(Number(scrub.max), initial + Math.floor(Math.max(0,now-start) / 40));
      if (next !== scrub.valueAsNumber) show(next);
      if (suspended) return;
      if (result && next < Number(scrub.max)) animation = requestAnimationFrame(tick);
      else pause();
    }
    animation = requestAnimationFrame(tick);
  };
  return { update, suspend, leave() { resetSolutions(); if (busy || result) invalidate(); } };
}
