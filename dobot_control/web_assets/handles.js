import { Vector3 } from 'three';
import { $, cartLabels, rad } from './common.js';

// Use the viewer camera in both WebGL and Canvas. Handles are a target overlay;
// they never move the measured model or change the orbit camera.
export function createHandles(begin, change, finish) {
  const svg = $('tcp-handles');
  const colors = ['#d53b46', '#078462', '#1962d8', '#9c49bc'];
  const node = (parent, tag, attrs = {}) => {
    const el = document.createElementNS(svg.namespaceURI, tag);
    for (const [key, value] of Object.entries(attrs)) el.setAttribute(key, value);
    parent.append(el);
    return el;
  };
  let viewer, target, gesture;
  const axes = cartLabels.map((name, i) => {
    const group = node(svg, 'g', { 'data-axis': name, 'aria-label': '拖动 TCP ' + name });
    node(group, 'title').textContent = i === 3 ? '绕基座 Z 轴旋转 TCP' : '沿基座 ' + name + ' 轴拖动';
    group.style.color = colors[i];
    const hit = node(group, 'path', { class: 'hit' });
    const line = node(group, 'path', { class: 'axis' });
    const tip = node(group, 'path', { fill: 'currentColor' });
    const marker = node(group, 'g');
    node(marker, 'circle', { r: 11, class: 'knob' });
    node(marker, 'text').textContent = name;
    group.onpointerdown = (event) => {
      if (gesture || event.button !== 0 || !event.isPrimary || !target || !axes[i].basis) return;
      const start = target.slice();
      if (!begin(i, start, event)) return;
      event.preventDefault();
      group.setPointerCapture(event.pointerId);
      const box = svg.getBoundingClientRect();
      gesture = {
        group,
        id: event.pointerId,
        i,
        start,
        x: event.clientX,
        y: event.clientY,
        basis: axes[i].basis,
        box,
        delta: 0,
      };
      viewer.controls.enabled = false;
    };
    group.onpointermove = (event) => {
      const g = gesture;
      if (!g || g.group !== group || g.id !== event.pointerId) return;
      if (!(event.buttons & 1)) return cancel();
      const dx = event.clientX - g.x,
        dy = event.clientY - g.y;
      const [x, y, ax, ay, bx, by] = g.basis;
      let delta;
      if (i === 3) {
        // Invert the projected XY basis so the rotation follows the ring.
        const det = ax * by - ay * bx;
        const angle = (px, py) => Math.atan2((ax * py - ay * px) / det, (by * px - bx * py) / det);
        const u = g.x - g.box.left - x,
          v = g.y - g.box.top - y;
        const a = angle(u + dx, v + dy) - angle(u, v);
        delta = Math.atan2(Math.sin(a), Math.cos(a)) / rad;
      } else {
        delta = (dx * ax + dy * ay) / (ax * ax + ay * ay);
      }
      if (!Number.isFinite(delta) || (Math.hypot(dx, dy) < 2 && !g.delta)) return;
      g.delta = delta;
      const next = g.start.slice();
      next[i] += delta;
      change(i, next);
    };
    group.onpointerup =
      group.onpointercancel =
      group.onlostpointercapture =
        (event) => {
          if (gesture?.id === event.pointerId && gesture.group === group)
            cancel(event.type === 'pointerup' && !!gesture.delta);
        };
    return { group, line, hit, tip, marker };
  });
  // Keep the rotation ring behind the arrows so crossing lines do not
  // intercept translation drags when both controls are visible together.
  svg.prepend(axes[3].group);
  function cancel(done = false) {
    if (!gesture) return;
    const g = gesture;
    gesture = null;
    viewer.controls.enabled = true;
    if (g.group.hasPointerCapture(g.id)) g.group.releasePointerCapture(g.id);
    finish(done);
  }
  function draw() {
    if (!viewer || !target || !viewer.width) return;
    const p = new Vector3(...target.slice(0, 3)).multiplyScalar(0.001);
    const [x, y, depth] = viewer.project(p);
    svg.toggleAttribute('hidden', !Number.isFinite(depth) || Math.abs(depth) > 1);
    const basis = [0, 1, 2].map((i) => {
      const q = p.clone();
      q.setComponent(i, q.getComponent(i) + 0.001);
      const [u, v] = viewer.project(q);
      return [u - x, v - y];
    });
    for (const [i, part] of axes.entries()) {
      const [ax, ay] = basis[i % 3],
        [bx, by] = basis[1];
      const size = Math.hypot(ax, ay);
      const side = i === 3 && Math.abs(ax * by - ay * bx) < 0.15 * size * Math.hypot(bx, by);
      // When viewed edge-on use a screen-facing dial instead of a collapsed ellipse.
      part.group.style.display = i === 3 || size > 0.08 ? '' : 'none';
      if (size <= 0.08 && i !== 3) continue;
      let path, end;
      if (i < 3) {
        const u = ax / size,
          v = ay / size;
        const at = (r, w = 0) => [x + r * u - w * v, y + r * v + w * u];
        path = 'M' + at(7) + 'L' + at(57);
        part.tip.setAttribute('d', 'M' + at(68) + 'L' + at(54, 6) + 'L' + at(54, -6) + 'Z');
        end = at(82);
        part.basis = [x, y, ax, ay, bx, by];
      } else {
        const scale = 110 / Math.max(size, Math.hypot(bx, by));
        const [a, b, c, d] = side ? [110, 0, 0, -110] : [ax * scale, ay * scale, bx * scale, by * scale];
        const at = (t) => [x + a * Math.cos(t) + c * Math.sin(t), y + b * Math.cos(t) + d * Math.sin(t)];
        path = 'M' + Array.from({ length: 65 }, (_, k) => at((k * Math.PI) / 32)).join('L') + 'Z';
        end = at(target[3] * rad);
        part.basis = [x, y, a, b, c, d];
      }
      part.line.setAttribute('d', path);
      part.hit.setAttribute('d', path);
      part.marker.setAttribute('transform', 'translate(' + end.join(' ') + ')');
    }
  }
  return {
    cancel,
    show(v, values) {
      if (v !== viewer || !values) cancel();
      if (viewer && viewer !== v) viewer.onProject = null;
      viewer = v;
      target = values;
      if (viewer) viewer.onProject = draw;
      svg.toggleAttribute('hidden', !target || !viewer);
      if (target) draw();
    },
  };
}
