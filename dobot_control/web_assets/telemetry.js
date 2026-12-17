import { $, native, xyzr, fixed, download } from './common.js';

// Both plots and 3D playback must follow measurement time, not the arrival of
// a repeated ROS snapshot or the browser's animation clock.
export function measurementTime(s) {
  if (Number.isFinite(s.timestamp_ms)) return s.timestamp_ms;
  return Number.isFinite(s.driver_monotonic) ? s.driver_monotonic * 1000 : NaN;
}

export function measurementIdentity(s) {
  return [s.backend, s.instance_id, s.frames?.revision, s.feedback_generation, s.takeover_generation].join(':');
}

// Horizontal coordinates use local receive times; controller age is shown separately.
export class Telemetry {
  constructor() {
    this.samples = [];
    this.setChannels();
    $('signal').onchange = () => {
      this.setChannels();
      this.draw();
    };
    $('channel').onchange = $('window').onchange = () => this.draw();
    $('freeze').onclick = () => {
      this.frozen = this.frozen ? null : this.samples.slice();
      $('freeze').textContent = this.frozen ? '继续图表' : '冻结图表';
      this.draw();
    };
    $('export-data').onclick = () => this.export();
    this.observer = new ResizeObserver(() => this.draw());
    this.observer.observe($('plot').parentElement);
  }
  setChannels() {
    const previous = $('channel').value || '2';
    const names = $('signal').value === 'tcp_pose' ? ['X', 'Y', 'Z', 'R'] : ['J1', 'J2', 'J3', 'J4'];
    $('channel').replaceChildren(...names.map((v, i) => new Option(v, String(i))));
    $('channel').value = previous;
  }
  update(s) {
    if (!s) {
      this.samples = [];
      if (!this.frozen) this.draw();
      return;
    }
    const revision = measurementIdentity(s);
    const sourceTime = measurementTime(s) / 1000;
    const last = this.samples.at(-1);
    if (revision === this.revision && last && sourceTime === last.sourceTime) return;
    if (revision !== this.revision || (last && sourceTime < last.sourceTime)) {
      this.samples = [];
      this.frozen = null;
      this.revision = revision;
      $('freeze').textContent = '冻结图表';
    }
    const t = performance.now() / 1000;
    const tcp = s.tcp_pose && xyzr(s.tcp_pose);
    const previous = this.samples.at(-1);
    const dt = sourceTime - previous?.sourceTime;
    // Average TCP speed between successive measured poses. Never use page
    // timing or differentiate across a disconnection or coordinate change.
    const speed =
      dt > 0 && dt <= 0.25 && tcp && previous?.tcp_pose
        ? Math.hypot(...tcp.slice(0, 3).map((x, i) => x - previous.tcp_pose[i])) / dt
        : null;
    const actual = native(s.positions),
      target = s.target_positions?.length === 4 ? native(s.target_positions) : null;
    this.samples.push({
      t,
      sourceTime,
      speed,
      wall: Date.now(),
      positions: actual,
      velocities: native(s.velocities),
      target,
      tracking: target?.map((x, i) => x - actual[i]),
      tcp_pose: tcp,
      tcp_target: s.target_tcp_pose && xyzr(s.target_tcp_pose),
    });
    while (this.samples.length > 2000 || t - this.samples[0].t > 61) this.samples.shift();
    if (!this.frozen && (!this.lastDraw || t - this.lastDraw > 0.09)) this.draw();
  }
  speeds() {
    const last = this.samples.at(-1);
    if (!last) return null;
    const recent = this.samples.filter((s) => s.t >= last.t - 10);
    const linear = recent.map((s) => s.speed).filter(Number.isFinite);
    return {
      window_s: 10,
      sample_count: recent.length,
      tcp_mm_s: last.speed,
      tcp_peak_mm_s: linear.length ? Math.max(...linear) : null,
      velocities: last.velocities,
      peak_absolute: last.velocities.map((_, i) => Math.max(...recent.map((s) => Math.abs(s.velocities[i])))),
      units: ['deg/s', 'deg/s', 'mm/s', 'deg/s'],
    };
  }
  data() {
    const all = this.frozen || this.samples,
      end = all.at(-1)?.t ?? 0;
    const signal = $('signal').value,
      axis = Number($('channel').value);
    const period = Number($('window').value);
    const mm = signal === 'tcp_pose' ? axis !== 3 : axis === 2;
    const unit = (mm ? 'mm' : '°') + (signal === 'velocities' ? '/s' : '');
    const target = signal === 'positions' ? 'target' : signal === 'tcp_pose' ? 'tcp_target' : null;
    const data = all
      .filter((s) => s.t >= end - period)
      .map((s) => [s.t - end, s[signal]?.[axis], s[target]?.[axis], s.wall]);
    return { data, unit, signal, axis, period };
  }
  export() {
    const { data, unit, signal, axis } = this.data();
    const rows = [
      ['received_unix_ms', 'offset_s', 'actual_' + unit, 'target_' + unit],
      ...data.map(([t, a, b, w]) => [w, fixed(t, 4), a, b]),
    ];
    download(
      'm1pro-' + signal + '-' + axis + '.csv',
      '\ufeff' + rows.map((r) => r.join(',')).join('\n'),
      'text/csv;charset=utf-8',
    );
  }
  draw() {
    this.lastDraw = performance.now() / 1000;
    const canvas = $('plot'),
      width = canvas.clientWidth,
      height = canvas.clientHeight;
    if (!width || !height) return;
    const ctx = canvas.getContext('2d'),
      ratio = Math.min(devicePixelRatio || 1, 2);
    const w = Math.round(width * ratio), h = Math.round(height * ratio);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.setLineDash([]);
    const { data, unit, period } = this.data();
    const values = data.flatMap((r) => r.slice(1, 3)).filter(Number.isFinite);
    const haveTarget = Number.isFinite(data.at(-1)?.[2]);
    $('target-legend').hidden = !haveTarget;
    $('export-data').disabled = !values.length;
    if (!values.length) {
      $('actual-value').textContent = '—';
      $('target-value').textContent = '—';
      $('range-value').textContent = '无采样';
      return;
    }
    const low = Math.min(...values),
      high = Math.max(...values),
      center = (low + high) / 2;
    const span = Math.max((high - low) * 1.4, 0.02);
    const left = 60,
      right = width - 9,
      top = 8,
      bottom = height - 20;
    const x = (t) => left + (1 + t / period) * (right - left),
      y = (v) => top + (0.5 - (v - center) / span) * (bottom - top);
    ctx.font = '11px monospace';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = '#647d94';
    ctx.textAlign = 'right';
    ctx.strokeStyle = '#e2eaf2';
    ctx.lineWidth = 1;
    for (const a of [-0.5, 0, 0.5]) {
      const v = center + a * span;
      ctx.beginPath();
      ctx.moveTo(left, y(v));
      ctx.lineTo(right, y(v));
      ctx.stroke();
      ctx.fillText(fixed(v, span < 0.1 ? 3 : 2), left - 6, y(v));
    }
    const ticks = width > 420 ? 5 : 3;
    for (let j = 0; j <= ticks; j++) {
      const t = period * (j / ticks - 1);
      ctx.beginPath();
      ctx.moveTo(x(t), top);
      ctx.lineTo(x(t), bottom);
      ctx.stroke();
      ctx.textAlign = j === ticks ? 'right' : 'center';
      ctx.fillText(Math.round(t) + ' s', x(t), height - 6);
    }
    for (const col of haveTarget ? [1, 2] : [1]) {
      ctx.strokeStyle = col === 1 ? '#2066e5' : '#e58e2c';
      ctx.lineWidth = col === 1 ? 2 : 1.6;
      ctx.setLineDash(col === 1 ? [] : [5, 5]);
      ctx.beginPath();
      let prev = null;
      for (const row of data) {
        if (!Number.isFinite(row[col])) {
          prev = null;
          continue;
        }
        const point = [x(row[0]), y(row[col])];
        if (prev === null || row[0] - prev > 0.5) ctx.moveTo(...point);
        else ctx.lineTo(...point);
        prev = row[0];
      }
      ctx.stroke();
    }
    const last = data.at(-1);
    $('actual-value').textContent = fixed(last[1]) + ' ' + unit;
    $('target-value').textContent = fixed(last[2]) + ' ' + unit;
    $('range-value').textContent =
      $('signal').value === 'velocities'
        ? '采样峰值 ' + fixed(Math.max(Math.abs(low), Math.abs(high))) + ' ' + unit
        : fixed(low) + ' ~ ' + fixed(high);
  }
}
