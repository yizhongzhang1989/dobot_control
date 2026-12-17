import { $, elem, request, number, fields, details, fixed, xyzr } from './common.js';

const labels = { collecting: '采集中', solved: '已求解', applied: '已应用', cancelled: '已取消' };
const names = { tcp: '固定点 TCP', reference: '参考坐标系' };
const mm = (v) => (v == null ? '—' : fixed(v * 1000) + ' mm');

export function setupCalibration(ui) {
  $('calibration').innerHTML = `
    <div class="line section-heading"><h3>标定任务</h3><span class="spacer"></span><button id="cal-read" class="link">刷新任务</button></div>
    <div id="cal-unavailable" class="callout" hidden>当前控制器未开放标定。</div>
    <div id="cal-setup">
      <div class="row">
        <label>标定类型<select id="cal-kind"><option value="tcp">固定点 TCP</option><option value="reference">参考坐标系</option></select></label>
        <label>验证容差 / mm<input type="number" id="cal-tolerance" step="any" min="0.001" value="0.5"></label>
      </div>
      <div id="cal-tcp">
        <div class="row">
          <label>新工具名<input id="cal-name" placeholder="例如 probe_01" maxlength="64"></label>
          <label>针尖基座高度 / mm<input type="number" id="cal-height" step="any" placeholder="可选"></label>
        </div>
        <label class="field">高度实测来源<input id="cal-source" placeholder="填写高度时必填" maxlength="256"></label>
      </div>
      <p id="cal-hint" class="hint"></p>
      <button id="cal-begin" class="primary full">新建标定任务</button>
    </div>
    <div id="cal-job" hidden>
      <div class="line"><strong id="cal-title"></strong><span class="spacer"></span><span class="pill" id="cal-status"></span></div>
      <p id="cal-instruction" class="hint"></p>
      <div id="cal-capture">
        <div id="known-point" hidden><h3>已知点 · 参考系</h3><div id="cal-point" class="vector"></div></div>
        <div class="row">
          <label>样本用途<select id="cal-role"><option value="fit">拟合</option><option value="validation">独立验证</option></select></label>
          <button id="cal-take" class="primary">记录当前反馈</button>
        </div>
        <p class="hint">采样不会发出运动指令。变更姿态后，请先停止运动并确认已保持。</p>
      </div>
      <div class="line section-heading"><h3>已采样</h3><span class="spacer"></span><small id="cal-count"></small></div>
      <div id="cal-samples"></div>
      <div id="cal-result"></div>
      <div class="row"><button id="cal-solve" class="primary">计算标定</button><button id="cal-save">保存报告</button></div>
      <button id="cal-apply" class="primary full">应用已验证结果</button>
      <div class="row" id="cal-download" hidden></div>
      <button id="cal-cancel" class="full">取消当前标定</button>
    </div>`;
  let job = null,
    loading = false;
  const known = fields('cal-point', ['X', 'Y', 'Z']);
  const hint = (kind) =>
    kind === 'tcp'
      ? '保持针尖对准同一固定点，至少采集 3 个分散腕角和 1 个独立验证角度。未输入实测高度时只能求出 XY，不可应用。'
      : '将 TCP 依次对准至少 3 个分散且不共线的已知点，另采集 1 个独立验证点。每次采样需填写该点在参考系中的坐标。';
  $('cal-kind').onchange = () => {
    $('cal-tcp').hidden = $('cal-kind').value !== 'tcp';
    $('cal-hint').textContent = hint($('cal-kind').value);
  };
  $('cal-kind').onchange();

  async function perform(kind, params = {}) {
    const data = kind === 'begin' ? params : { job_id: job.id, ...params };
    await ui.session.post('calibration/' + kind, data);
    await read();
    if (kind === 'apply') $('frames-read').click();
    ui.report(
      {
        begin: '标定任务已创建',
        capture: '已采集新反馈',
        remove: '已移除样本',
        solve: '已完成求解，请查看误差',
        save: '报告已保存，样本已冻结',
        apply: '标定结果已应用',
        cancel: '标定已取消',
      }[kind],
      'success',
    );
  }
  $('cal-begin').onclick = () =>
    ui.run(async () => {
      const kind = $('cal-kind').value;
      const data = { kind, tolerance_m: number($('cal-tolerance')) / 1000 };
      if (kind === 'tcp') {
        data.name = $('cal-name').value.trim();
        if (!data.name) throw Error('请填写新工具名');
        if ($('cal-height').value !== '' || $('cal-source').value.trim()) {
          data.reference_z_m = number($('cal-height')) / 1000;
          data.height_source = $('cal-source').value.trim();
          if (!data.height_source) throw Error('请填写实测高度来源');
        }
      }
      await perform('begin', data);
    });
  $('cal-take').onclick = () =>
    ui.run(async () => {
      const sample = { role: $('cal-role').value };
      if (job.kind === 'reference') sample.point_m = known.map((i) => number(i) / 1000);
      await perform('capture', sample);
      known.forEach((i) => (i.value = ''));
    });
  for (const action of ['save', 'apply', 'cancel', 'solve']) {
    $('cal-' + action).onclick = () =>
      ui.run(async () => {
        if (action === 'apply' && !confirm('确认应用当前候选并更新坐标版本？')) return;
        if (action === 'cancel' && !confirm('结束当前标定？未保存的样本将不再可用。')) return;
        await perform(action);
      });
  }
  function render() {
    $('cal-job').hidden = !job;
    $('cal-setup').hidden = !!job && !job.saved && !['applied', 'cancelled'].includes(job.status);
    if (job?.status === 'applied' && !job.saved) $('cal-setup').hidden = true;
    if (!job) {
      refresh();
      return;
    }
    $('cal-title').textContent = names[job.kind] + (job.name ? ' · ' + job.name : '');
    $('cal-status').textContent = labels[job.status] + (job.saved ? ' · 已保存' : '');
    $('cal-instruction').textContent = hint(job.kind);
    $('known-point').hidden = job.kind !== 'reference';
    const fits = job.samples.filter((s) => s.role === 'fit').length;
    $('cal-count').textContent = '拟合 ' + fits + ' · 验证 ' + (job.samples.length - fits);
    const samples = $('cal-samples');
    samples.replaceChildren();
    samples.style.maxHeight = '215px';
    samples.style.overflow = 'auto';
    if (!job.samples.length) samples.append(elem('p', '尚未采样', 'empty'));
    job.samples.forEach((s, i) => {
      const row = elem('div', undefined, 'sample');
      const values = xyzr(job.kind === 'tcp' ? s.flange_pose : s.tcp_pose);
      const text = values.map((v, k) => fixed(v, 2) + (k === 3 ? '°' : '')).join(' / ');
      row.append(elem('b', (s.role === 'fit' ? '拟合 ' : '验证 ') + (i + 1)), elem('small', text));
      if (s.point_m) row.title = '参考系：' + s.point_m.map((v) => mm(v)).join(', ');
      const remove = elem('button', '移除', 'link');
      remove.onclick = () => ui.run(() => perform('remove', { index: i }));
      row.append(remove);
      samples.append(row);
    });
    const result = job.result,
      box = $('cal-result');
    box.replaceChildren();
    if (result) {
      const pos = result.position_m || result.pose?.position;
      const rows = [
        ['候选位置 X / Y / Z', pos?.map(mm).join(' / ')],
        ['拟合 RMS', mm(result.fit?.rms_m)],
        ['拟合最大误差', mm(result.fit?.max_m)],
        ['验证 RMS', mm(result.validation?.rms_m)],
        ['验证最大误差', mm(result.validation?.max_m)],
        ['验证容差', mm(job.tolerance_m)],
      ];
      if (result.yaw_rad != null)
        rows.splice(1, 0, ['参考系 R', fixed((result.yaw_rad * 180) / Math.PI) + '°']);
      box.append(
        details(rows),
        elem(
          'p',
          result.reason || (result.applicable ? '通过样本验证，未独立验收物理精度。' : '未通过验证。'),
          result.applicable ? 'callout' : 'callout alert',
        ),
      );
    }
    $('cal-download').hidden = !job.saved;
    $('cal-download').replaceChildren(
      ...['report.json', 'samples.csv'].map((file) => {
        const link = elem('a', file, 'file');
        link.href = '/api/calibration/' + encodeURIComponent(job.id) + '/files/' + file;
        link.download = file;
        return link;
      }),
    );
    refresh();
  }
  async function read() {
    if (!ui.info || !ui.has('calibration')) return;
    const id = ui.info.instance_id;
    loading = true;
    try {
      const data = await request('calibration');
      if (id === ui.info?.instance_id) {
        job = data;
        render();
      }
    } catch (e) {
      ui.report(e.message, 'error');
    } finally {
      loading = false;
      refresh();
    }
  }
  $('cal-read').onclick = read;
  function refresh() {
    if (ui.tab !== 'calibration') return;
    const supported = ui.has('calibration'),
      can = supported && ui.configurable && !loading;
    $('cal-unavailable').hidden = supported;
    $('cal-read').disabled = loading || !supported;
    $('cal-begin').disabled = !can;
    if (!job) return;
    const mutable = !job.saved && !['cancelled', 'applied'].includes(job.status);
    $('cal-capture').hidden = !mutable;
    $('cal-take').disabled = !can || !mutable;
    $('cal-samples')
      .querySelectorAll('button')
      .forEach((b) => (b.disabled = !can || !mutable));
    $('cal-solve').disabled = !can || !mutable || job.samples.filter((s) => s.role === 'fit').length < 3;
    $('cal-save').disabled = !can || job.saved || !['solved', 'applied'].includes(job.status);
    $('cal-apply').disabled = !can || job.status !== 'solved' || !job.result?.applicable;
    $('cal-cancel').disabled =
      !ui.authorized || ui.busy || job.saved || ['applied', 'cancelled'].includes(job.status);
  }
  return {
    initialize() {
      job = null;
      render();
      if (ui.tab === 'calibration') read();
    },
    read,
    refresh,
  };
}
