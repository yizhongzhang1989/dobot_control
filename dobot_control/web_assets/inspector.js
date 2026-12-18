import {
  $,
  elem,
  fields,
  fill,
  number,
  fixed,
  native,
  pose,
  xyzr,
  request,
  details,
  download,
  faultSummary,
  frozenAtFault,
  driverFailure,
  alarmText,
} from './common.js';

export function setupInspector(ui) {
  const tool = fields('tool-pose'),
    ref = fields('reference-pose'),
    editors = new Map();
  let frames = null,
    settings = null,
    diagnostics = null,
    renderTime = 0,
    lastEvents = '';
  const fallback = (e) => ui.report(e.message, 'error');
  function chooseTool() {
    const name = $('tool-select').value;
    const p = frames?.tcp?.definitions?.[name] || frames?.tool;
    $('tool-name').value = name === 'flange' ? '' : name;
    fill(tool, p && xyzr(p));
  }
  function renderFrames(data) {
    ui.frames = frames = data;
    $('named-tcp').hidden = !data.tcp;
    $('tool-select').replaceChildren(
      ...Object.keys(data.tcp?.definitions || {}).map((name) => new Option(name, name)),
    );
    if (data.tcp) $('tool-select').value = data.tcp.active;
    chooseTool();
    fill(ref, xyzr(data.reference));
    $('apply-tool').textContent = data.tcp ? '保存并选用 TCP' : '应用工具坐标';
    refresh();
  }
  async function readFrames() {
    const id = ui.info?.instance_id;
    const data = await request('frames');
    if (id === ui.info?.instance_id) renderFrames(data);
  }
  async function writeFrame(change) {
    await ui.session.post('frames', { ...change, revision: frames.revision });
    await readFrames();
    ui.report('坐标已更新 · 版本 ' + frames.revision, 'success');
  }
  $('tool-select').onchange = chooseTool;
  $('frames-read').onclick = () => readFrames().catch(fallback);
  $('frames-export').onclick = () => download('m1pro-frames.json', frames);
  $('activate-tool').onclick = () => ui.run(() => writeFrame({ tcp: { active: $('tool-select').value } }));
  $('apply-reference').onclick = () => ui.run(() => writeFrame({ reference: pose(ref.map(number)) }));
  $('apply-tool').onclick = () =>
    ui.run(async () => {
      const next = pose(tool.map(number));
      if (!frames.tcp) return writeFrame({ tool: next });
      const name = $('tool-name').value.trim();
      if (!/^[A-Za-z][A-Za-z0-9_-]{0,63}$/.test(name) || name === 'flange')
        throw Error('请使用新的英文名称，flange 为保留项');
      const definitions = {
        ...frames.tcp.definitions,
        [name]: { ...next, source: 'operator_configuration' },
      };
      return writeFrame({ tcp: { mount_frame: frames.tcp.mount_frame, active: name, definitions } });
    });

  function renderSettings(data) {
    ui.settings = settings = data;
    editors.clear();
    const root = $('settings');
    root.replaceChildren();
    for (const [name, rule] of Object.entries(data.fields)) {
      const entry = elem('div', undefined, 'field');
      const label = elem('strong', rule.label || name);
      const values = Array.isArray(data.values[name]) ? data.values[name] : [data.values[name]];
      const units = (rule.unit || '').split(',').map((u) => u.trim());
      const row = elem('div', undefined, 'row');
      const inputs = values.map((value, i) => {
        const input = elem('input');
        input.type = 'number';
        input.required = true;
        input.step = 'any';
        input.value = value;
        input.dataset.parameter = name;
        if (rule.minimum != null) input.min = rule.minimum;
        if (rule.maximum != null) input.max = rule.maximum;
        const unit = units[i] ?? units[0];
        const caption = values.length > 1 ? 'J' + (i + 1) + ' · ' + unit : unit;
        input.setAttribute('aria-label', (rule.label || name) + ' ' + caption);
        input.oninput = () => {
          input.classList.toggle('modified', input.valueAsNumber !== value);
          refresh();
        };
        const wrapper = elem('label', caption);
        wrapper.append(input);
        row.append(wrapper);
        return input;
      });
      entry.append(label, row);
      if (rule.description) entry.append(elem('small', rule.description));
      editors.set(name, inputs);
      root.append(entry);
    }
    const names = data.profiles || [];
    $('profiles').replaceChildren(
      ...(names.length ? names.map((n) => new Option(n, n)) : [new Option('暂无快照', '')]),
    );
    refresh();
  }
  async function readSettings() {
    const id = ui.info?.instance_id;
    const data = await request('settings');
    if (id === ui.info?.instance_id) renderSettings(data);
  }
  function changes() {
    const delta = {};
    for (const [name, inputs] of editors) {
      const original = settings.values[name];
      const updated = Array.isArray(original) ? inputs.map(number) : number(inputs[0]);
      if (JSON.stringify(updated) !== JSON.stringify(original)) delta[name] = updated;
    }
    return delta;
  }
  $('settings-read').onclick = () => readSettings().catch(fallback);
  $('settings-form').onsubmit = (e) => {
    e.preventDefault();
    ui.run(async () => {
      const delta = changes();
      if (!Object.keys(delta).length) throw Error('未修改参数');
      await ui.session.post('settings', { changes: delta, revision: settings.revision });
      await readSettings();
      for (const [name, value] of Object.entries(delta))
        if (JSON.stringify(settings.values[name]) !== JSON.stringify(value))
          throw Error('参数回读不一致，请核对当前版本');
      ui.report('参数已应用并回读 · 版本 ' + settings.revision, 'success');
    });
  };
  $('save-profile').onclick = () =>
    ui.run(async () => {
      const name = $('profile-name').value.trim();
      if (!/^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$/.test(name)) throw Error('请填写英文或数字开头的快照名');
      if (settings.profiles?.includes(name) && !confirm('覆盖快照 ' + name + '？')) return;
      await ui.session.post('settings/save', { name });
      await readSettings();
      $('profiles').value = name;
      ui.report('已保存参数和坐标快照', 'success');
    });
  $('restore-profile').onclick = () =>
    ui.run(async () => {
      const name = $('profiles').value;
      if (!name || !confirm('确认恢复快照 ' + name + ' 的参数及坐标？当前草稿将被替换。')) return;
      await ui.session.post('settings/restore', { name, revision: settings.revision });
      await Promise.all([readSettings(), readFrames()]);
      ui.report('已恢复快照并回读', 'success');
    });
  $('export-settings').onclick = () => download('m1pro-settings.json', settings?.values);

  $('diagnostics').innerHTML = `
    <div class="line section-heading"><h3>运行状态</h3><span class="spacer"></span><button class="link" id="diag-read">刷新诊断</button></div>
    <div id="runtime-values"></div>
    <div id="clock-values"></div>
    <div id="trace-summary"></div>
    <details id="trace-panel" hidden><summary>本页动作时间线</summary><pre id="raw-motion-trace"></pre></details>
    <div id="motion-speeds"></div>
    <h3>实测速率 · 最近 10 秒</h3>
    <div id="speed-values"></div>
    <p class="hint">当前值 / 绝对峰值。关节读取速度反馈，TCP 由相邻实测位置与源时间估算。页面采样可能遗漏瞬时峰值。</p>
    <div id="fault-values"></div>
    <h3>控制器</h3><div id="controller-values"></div>
    <div class="line section-heading"><h3>最近事件</h3><span class="spacer"></span><button class="link" id="export-log">导出诊断</button></div>
    <ol id="events"></ol>
    <details><summary>原始反馈</summary><pre id="raw-state"></pre></details>
    <details><summary>上次故障快照</summary><pre id="raw-fault"></pre></details>
    <details><summary>接口与能力</summary><pre id="raw-info"></pre></details>
    <details><summary>上一次运动</summary><pre id="raw-motion"></pre></details>`;
  async function readDiagnostics() {
    const response = await request('diagnostics');
    if (!response?.info?.instance_id || response.info.instance_id !== ui.info?.instance_id)
      throw Error('诊断来源与当前控制器不一致');
    diagnostics = response;
    renderTime = 0;
    refresh();
  }
  $('export-log').onclick = () =>
    ui.run(async () => {
      let snapshot;
      try {
        await readDiagnostics();
        snapshot = diagnostics;
      } catch (error) {
        if (!ui.trace.records.length) throw error;
        ui.report('无法读取控制器诊断，已仅导出本页记录');
      }
      download('m1pro-diagnostics.json', {
        ...(snapshot || { local_only: true }),
        local_events: ui.events,
        motion_traces: ui.trace.records,
        sampled_speeds: ui.telemetry.speeds(),
      });
    }, { preserveMotion: true });
  $('diag-read').onclick = () => readDiagnostics().catch(fallback);
  function renderDiagnostics() {
    if (performance.now() - renderTime < 280) return;
    renderTime = performance.now();
    const s = ui.state,
      info = ui.info;
    const rows = [
      ['设备', info?.model],
      ['ROS 命名空间', info?.namespace],
      ['控制框架', s?.control_framework],
      ['反馈来源', info?.position_source],
      ['目标控制频率', info?.control_rate_hz ? info.control_rate_hz + ' Hz' : null],
      [
        '实测读 / 写频率',
        s && Number.isFinite(s.control_rate_hz) && Number.isFinite(s.command_rate_hz)
          ? fixed(s.control_rate_hz, 1) + ' / ' + fixed(s.command_rate_hz, 1) + ' Hz'
          : null,
      ],
      ['反馈年龄', s ? fixed(ui.feedbackAge * 1000, 1) + ' ms' : null],
      ['使能状态', s ? (s.enabled ? '已使能' : '未使能') : null],
      ['指令门', s ? (s.command_ready ? '已开放' : '关闭') : null],
      ['当前运动', s?.motion ? s.motion.kind + ' · ' + fixed((s.motion.progress || 0) * 100, 0) + '%' : '无'],
      ['恢复要求', s?.stop_unconfirmed ? '停止未确认' : s?.recovery_required ? '需显式停止' : '无'],
      ['控制器报警', s?.controller_alarm || s?.robot_mode === 9 ? alarmText(s?.controller_alarm) : '无'],
    ];
    const reading = (v, unit, places = 1) => (Number.isFinite(v) ? fixed(v, places) + ' ' + unit : null);
    if (info?.backend === 'hardware')
      rows.push(
        ['固件模式', s?.robot_mode],
        ['实测关节', s?.positions?.length === 4 ? native(s.positions).map((x,i) =>
          fixed(x,4) + (i===2 ? ' mm' : '°')).join(' / ') : null],
        ['固件目标', s?.native_target_positions?.length === 4 ? native(s.native_target_positions).map((x,i) =>
          fixed(x,4) + (i===2 ? ' mm' : '°')).join(' / ') : null],
        ['控制器速率比例', reading(s?.speed_scaling, '%', 1)],
        [
          '关节速度 / 加速度比例',
          [s?.joint_speed_ratio, s?.joint_acceleration_ratio]
            .map((v) => reading(v, '%', 0) ?? '—')
            .join(' / '),
        ],
        ['设置负载', reading(s?.payload_kg, 'kg', 3)],
        [
          '设置质心 XYZ',
          s?.payload_center_mm?.length === 3
            ? s.payload_center_mm.map((x) => fixed(x, 1)).join(' / ') + ' mm'
            : null,
        ],
        ['数字输入', s?.digital_inputs],
        ['数字输出', s?.digital_outputs],
        ['用户 / 工具编号', s ? s.user + ' / ' + s.tool : null],
      );
    const release = s?.last_disable;
    if (release?.shift_si?.length === 4) {
      rows.push(['上次失能位移', native(release.shift_si).map((x,i) =>
        'J' + (i+1) + ' ' + fixed(x,4) + (i===2 ? ' mm' : '°')).join(' / ')]);
      rows.push(['与保持位置比较', release.outside_arrival_tolerance
        ? '超出到位容差，请核实新起点' : '在到位容差内']);
    }
    $('runtime-values').replaceChildren(details(rows));
    const clock = s?.feedback_clock,
      issue = s?.feedback_issue;
    $('clock-values').replaceChildren();
    if (clock || issue) {
      const metrics = [
        ['连接代次', s?.feedback_generation],
        ['源帧间隔', reading(clock?.device_delta_ms, 'ms')],
        ['本机到达间隔', reading(clock?.arrival_delta_ms, 'ms')],
        ['估计积压', reading(clock?.backlog_ms, 'ms')],
        ['重复帧 / 源时钟跳变', (clock?.duplicates ?? '—') + ' / ' + (clock?.source_gap_count ?? '—')],
      ];
      if (Number.isFinite(clock?.max_freeze_ms)) {
        metrics.push(
          ['本次连接最长冻结', reading(clock.max_freeze_ms, 'ms', 2)],
          ['已恢复的重复帧段', clock.freeze_resumes ?? '—'],
          ['冻结超过 500 ms', clock.freeze_faults ?? (clock.freeze_over_500ms ? '有' : '无')],
        );
      }
      if (issue)
        metrics.push(
          ['最近异常', faultSummary(issue.reason)],
          [
            '异常时源 / 到达间隔',
            [issue.device_delta_ms, issue.arrival_delta_ms].map((v) => reading(v, 'ms') ?? '—').join(' / '),
          ],
          ['异常时积压', reading(issue.backlog_ms, 'ms')],
        );
      $('clock-values').append(elem('h3', '30004 反馈时序'), details(metrics));
    }
    renderTrace();
    const action = s?.last_motion;
    const measured = action?.status === 'succeeded' ? action.measured_speeds : null;
    const motionSpeeds = $('motion-speeds');
    motionSpeeds.replaceChildren();
    if (measured?.source === '30004') {
      const peak = native(measured.peak_si);
      const robust = measured.robust_peak_si && native(measured.robust_peak_si);
      const irregular = measured.repeated > 0 || measured.max_gap_ms > 20 || !robust;
      motionSpeeds.append(
        elem('h3', '上次动作 · 30004 原始反馈'),
        details([
          ['动作编号', action.id.slice(0, 12)],
          [measured.speed_l == null ? '关节速度 / 加速度' : '直线速度 / 加速度',
            (measured.speed_l ?? measured.speed_j) + '% / ' + (measured.acc_l ?? measured.acc_j) + '%'],
          ['本段指令倍率回读', measured.override_seen ? '已观察到' : '未捕获'],
          ['有效帧 / 重复帧', measured.samples + ' / ' + measured.repeated],
          ['最大采样间隔', measured.max_gap_ms + ' ms'],
          ...peak.map((v,i) => ['J' + (i+1), fixed(v,2) + ' / ' + (robust ? fixed(robust[i],2) : '—') +
            (i===2 ? ' mm/s' : ' °/s')]),
        ]),
        elem('p', (irregular ? '采样需复核。' : '') +
          '各轴为反馈绝对峰值 / 位置差分稳健峰值。指令比例不等于实际速度。', 'hint'),
      );
    }
    const speed = ui.telemetry.speeds();
    const pair = (actual, peak, unit) => fixed(actual, 2) + ' / ' + fixed(peak, 2) + ' ' + unit;
    $('speed-values').replaceChildren(
      speed && s
        ? details([
            ['TCP 线速度', pair(speed.tcp_mm_s, speed.tcp_peak_mm_s, 'mm/s')],
            ...speed.velocities.map((v, i) => [
              'J' + (i + 1),
              pair(v, speed.peak_absolute[i], i === 2 ? 'mm/s' : '°/s'),
            ]),
          ])
        : elem('p', '暂无有效采样', 'hint'),
    );
    const fault = s?.last_fault ?? diagnostics?.state?.last_fault;
    const record = fault?.feedback;
    $('fault-values').replaceChildren();
    if (fault) {
      const driver = driverFailure(s ?? diagnostics?.state), repeated = driver?.first_repeat;
      const frozen = frozenAtFault(fault);
      $('fault-values').append(
        elem('h3', '上次故障'),
        details([
          ...(fault.controller_alarm ? [['故障报警', alarmText(fault.controller_alarm)]] : []),
          ...(driver?.error ? [['驱动中止原因', faultSummary(driver.error)]] : []),
          ...(repeated ? [
            ['首次重复时间戳', repeated.source_ms + ' ms'],
            ['重复时接收间隔', reading(repeated.arrival_delta_ms, 'ms', 2)],
            ['最后源位置', native(repeated.positions).map((x,i) => fixed(x,3) + (i===2 ? ' mm' : '°')).join(' / ')],
          ] : []),
          ['应用层记录', faultSummary(fault.reason)],
          ['记录时间', new Date(fault.time * 1000).toLocaleString('zh-CN', { hour12: false })],
          ['动作编号', fault.motion_id || '无活动任务'],
          ...(frozen ? [
            ['故障时设备时间戳未更新', reading(frozen.freeze_ms, 'ms', 2)],
            ['当时数据包到达间隔', reading(frozen.arrival_delta_ms, 'ms', 2)],
            ['当时设备时间戳', frozen.source_ms + ' ms'],
          ] : [[
            '故障帧年龄',
            record?.connected !== false ? reading(record?.feedback_age * 1000, 'ms') : null,
          ]]),
          ['反馈连接代次', record?.feedback_generation],
        ]),
      );
    }
    $('raw-fault').textContent = JSON.stringify(fault ?? null, null, 2);
    const controllers = s?.controllers ?? diagnostics?.controllers ?? {};
    const lifecycle = Object.entries(controllers).map(([n, value]) => [
      n,
      typeof value === 'string' ? value : JSON.stringify(value),
    ]);
    const graph = s?.ros2_control ?? {};
    for (const [name, key] of [
      ['运动授权', 'armed'],
      ['接口占用', 'claimed'],
      ['停止处理中', 'stopping'],
    ])
      if (typeof graph[key] === 'boolean') lifecycle.push([name, graph[key] ? '是' : '否']);
    $('controller-values').replaceChildren(
      lifecycle.length ? details(lifecycle) : elem('p', '暂未收到控制器状态', 'hint'),
    );
    const history = [...ui.events, ...(s?.events || diagnostics?.events || [])]
      .sort((a, b) => b.time - a.time)
      .slice(0, 50);
    const key = JSON.stringify(history);
    if (key !== lastEvents) {
      lastEvents = key;
      $('events').replaceChildren(
        ...history.map((e) => {
          const item = elem('li');
          item.dataset.kind = e.level;
          item.append(
            elem('time', new Date(e.time * 1000).toLocaleTimeString('zh-CN', { hour12: false })),
            document.createTextNode(e.message),
          );
          return item;
        }),
      );
    }
    $('raw-state').textContent = JSON.stringify(s, null, 2);
    $('raw-info').textContent = JSON.stringify(info, null, 2);
    $('raw-motion').textContent = JSON.stringify(s?.last_motion ?? null, null, 2);
  }
  function renderTrace() {
    if (ui.tab !== 'diagnostics') return;
    const trace = ui.trace.records[0];
    $('trace-panel').hidden = !trace;
    $('trace-summary').replaceChildren();
    if (trace) {
      const labels = {admitted: '已受理', submitting: '提交中', unknown: '结果未知', rejected: '已拒绝',
        succeeded: '已到位', cancelled: '已取消', aborted: '已中止'};
      const events = trace.events;
      const terminal = events.find(e => e.event === 'terminal');
      $('trace-summary').append(elem('h3', '本页最近一次运动'), details([
        ['动作编号', trace.id?.slice(0, 12) || '未取得'],
        ['原动作结果', (labels[trace.status] || trace.status) +
          (terminal?.via === 'readback' ? ' · 按编号回查' : '')],
        ['推送中断 / 反馈过期', events.filter(e => e.event === 'stream_silence').length +
          ' / ' + events.filter(e => e.event === 'disconnect').length],
      ]));
      $('raw-motion-trace').textContent = JSON.stringify(ui.trace.records, null, 2);
    }
  }
  function refresh() {
    if (ui.tab === 'diagnostics') renderDiagnostics();
    if (ui.tab === 'frames') {
      const old = frames && ui.state?.frames?.revision !== frames.revision;
      $('frames-status').textContent = frames
        ? '当前工具 ' +
          (frames.tcp?.active || 'flange') +
          ' · 版本 ' +
          frames.revision +
          (old ? ' · 配置已变化，请重新读取' : '')
        : '等待坐标信息';
      for (const name of ['activate-tool', 'apply-tool', 'apply-reference'])
        $(name).disabled =
          !ui.configurable ||
          !frames ||
          old ||
          !ui.has(name === 'apply-reference' ? 'reference_frame' : 'tool_configuration');
      $('frames-export').disabled = !frames;
    }
    if (ui.tab === 'parameters') {
      const stale =
        settings && ui.state?.settings_revision != null && ui.state.settings_revision !== settings.revision;
      const count = $('settings').querySelectorAll('.modified').length;
      $('settings-status').textContent = settings
        ? '版本 ' +
          settings.revision +
          ' · ' +
          (stale ? '参数已更新，请重新读取' : count ? count + ' 个值待应用' : '当前生效值')
        : '等待参数';
      const allow = ui.configurable && settings && !stale && ui.has('runtime_settings');
      $('settings-apply').disabled = !allow || !count;
      $('save-profile').disabled = !allow || !!count;
      $('restore-profile').disabled = !allow || !$('profiles').value;
      $('export-settings').disabled = !settings;
    }
  }
  function enter(tab) {
    if (tab === 'diagnostics') {
      renderTrace();
      readDiagnostics().catch(fallback);
    }
    if (tab === 'parameters' && !settings) readSettings().catch(fallback);
    if (tab === 'frames' && !frames) readFrames().catch(fallback);
  }
  function initialize() {
    settings = null;
    frames = null;
    diagnostics = null;
    ui.frames = null;
    if (ui.state?.frames) renderFrames(ui.state.frames);
    else readFrames().catch(fallback);
    readSettings().catch(fallback);
    if (ui.tab === 'diagnostics') readDiagnostics().catch(fallback);
  }
  return { initialize, enter, refresh, renderTrace };
}
