import { elem, request, sleep } from './common.js';

function showRecord(record, summary) {
  const plan = record.request;
  summary.replaceChildren(elem('div', '动作 ' + record.id));
  summary.append(elem('div', '请求速度 ' + plan.speed_l + '% · 加速度 ' + plan.acc_l + '%'));
  const rates = record.completed?.at(-1)?.observed_rates;
  const fields = plan.sequence_profile.observation;
  if (!fields.rates.length) {
    summary.append(elem('div', '反馈来源 ' + fields.source + ' · 无固件倍率字段'));
  } else if (rates?.source === fields.source && rates.samples > 0) {
    for (const field of fields.rates) {
      const values = rates.values?.[field.key];
      summary.append(elem('div', field.label + ' 反馈：' +
        (values?.length ? '{' + values.join(', ') + '}' + field.unit : '未采到')));
    }
    summary.append(elem('div', '来源 ' + rates.source + ' · ' + rates.samples + ' 次采样'));
  } else summary.append(elem('div', '倍率反馈：未采到，不以请求值补齐'));
  if (record.error) summary.append(elem('div', record.error));
}

export async function queryLastTcp(ui, summary) {
  const saved = JSON.parse(sessionStorage.getItem('tcp-sequence') || 'null');
  if (!saved) throw Error('本页面尚无 TCP 执行记录');
  if (saved.instance_id !== ui.state?.instance_id)
    throw Error('上次 TCP 动作属于另一控制器实例，不能用当前状态代替原结果');
  // Read-only after reconnect or reload: querying cannot revive the old lease.
  const record = await request('tcp-sequences/' + encodeURIComponent(saved.plan_id));
  showRecord(record, summary);
  const labels = {succeeded: '成功', cancelled: '已取消', aborted: '失败', rejected: '未接收',
    running: '执行中', stopping: '停止确认中', unknown: '结果未知'};
  ui.report('原 TCP 动作：' + (labels[record.status] || record.status) +
    (record.stop_confirmed ? ' · 已确认保持并释放' : ' · 停止释放尚未确认'),
    record.status === 'succeeded' && record.stop_confirmed ? 'success' : 'info');
}

// HTTP only carries the reviewed plan identity. The gateway retains the
// original standard action UUID before replying; a lost reply is queried.
export async function executeTcp(ui, plan, summary) {
  const generation = ui.session.generation;
  const entry = ui.trace.begin('moveit_sequence', ui.state, generation);
  const path = 'tcp-sequences/' + encodeURIComponent(plan.plan_id);
  sessionStorage.setItem('tcp-sequence', JSON.stringify({
    plan_id: plan.plan_id, instance_id: ui.state.instance_id,
  }));
  ui.report('正在提交 TCP 标准序列');
  let record;
  try {
    record = await request('movel', { point_id: plan.plan_id });
  } catch (submission) {
    try {
      record = await request(path);
    } catch (query) {
      ui.trace.unknown(entry, submission.message);
      throw Error('TCP 提交结果尚未确认；已保留预检编号 ' + plan.plan_id +
        '，请查询原动作，勿重复提交。原错误：' + submission.message + '；查询：' + query.message);
    }
  }
  if (!record?.id || record.plan_id !== plan.plan_id) throw Error('TCP 动作身份不匹配');
  entry.id = record.id;
  entry.status = 'admitted';
  ui.trace.note('admitted', { plan_id: plan.plan_id }, entry);
  const deadline = performance.now() + 200000;
  let cancelled = false;
  while (performance.now() < deadline) {
    if (record.terminal) {
      ui.trace.finish(entry, record, 'standard_action');
      showRecord(record, summary);
      if (record.status === 'succeeded' && record.stop_confirmed) {
        ui.report('TCP 已到位 · 已确认保持并释放', 'success');
        return record;
      }
      if (record.status === 'cancelled' && record.stop_confirmed) {
        ui.report('TCP 动作已取消 · 已确认保持并释放');
        return record;
      }
      throw Error(record.error || 'TCP 标准动作未成功');
    }
    // The standard action owns hardware feedback and stopping. A transient
    // display-state outage must not cancel it during hold/release. Explicit
    // stop/disable already cancel the original UUID in the gateway; page loss
    // expires its independent producer lease. A different robot still cannot
    // take over observation of this action.
    if (!cancelled && ui.state && ui.state.instance_id !== plan.identity[0]) {
      cancelled = true;
      await request(path + '/cancel', {});
    }
    ui.report(record.status === 'stopping' ? '正在取消原动作，等待保持及释放' :
      record.status === 'unknown' ? 'TCP 结果未知，正在查询原动作：' + record.error :
      'TCP 执行中 · 等待原动作到位与停止确认');
    await sleep(200);
    try {
      record = cancelled ? await request(path) : await request(path + '/heartbeat', {});
    } catch (error) {
      ui.trace.note('read_failed', { reason: error.message }, entry);
      // The gateway expires the browser lease independently. A failed read
      // cannot become permission to send the target again.
    }
  }
  ui.trace.unknown(entry, '原动作终态或停止释放未确认');
  throw Error('TCP 结果未知；原动作 ' + entry.id + '，请核实保持和释放，不要重复执行');
}
