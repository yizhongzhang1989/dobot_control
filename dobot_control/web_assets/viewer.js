import * as T from 'three';
import { loadMeshes, drawCad, shellMaterial } from './cad.js';
import { OrbitControls } from './OrbitControls.js';
import { measurementIdentity, measurementTime } from './telemetry.js';

const $ = (id) => document.getElementById(id);
const vec = (...args) => new T.Vector3(...args);
const colors = ['#d94752', '#098868', '#1e67d5'];

async function parseUrdf(text) {
  const xml = new DOMParser().parseFromString(text, 'application/xml');
  if (xml.querySelector('parsererror') || !xml.querySelector('robot')) throw Error('URDF 格式错误');
  const joints = [...xml.querySelectorAll('robot > joint')];
  function dimension(name) {
    const joint = joints.find((j) => j.getAttribute('name') === name);
    const xyz = joint?.querySelector('origin')?.getAttribute('xyz')?.trim().split(/\s+/).map(Number);
    if (xyz?.length !== 3 || !Number.isFinite(xyz[0]) || xyz[0] <= 0 || xyz[1] || xyz[2]) {
      throw Error('不支持此 URDF 连杆布局');
    }
    return xyz[0];
  }
  for (const [i, type] of ['revolute', 'revolute', 'prismatic', 'revolute'].entries()) {
    const joint = joints.find((j) => j.getAttribute('name') === 'joint' + (i + 1));
    if (
      joint?.getAttribute('type') !== type ||
      joint.querySelector('axis')?.getAttribute('xyz').trim().split(/\s+/).map(Number).join(',') !== '0,0,1'
    ) {
      throw Error('URDF 关节与 M1 Pro 不匹配');
    }
  }
  return { links: [dimension('joint2'), dimension('joint4')], geometry: await loadMeshes(xml) };
}

// Articulated display shells follow the URDF pivots. They are not collision meshes.
function robotModel(links, geometry, ghost = false) {
  const [upper, lower] = links;
  const base = new T.Group();
  const slide = new T.Group(),
    arm = new T.Group(),
    elbow = new T.Group(),
    wrist = new T.Group();
  base.add(slide);
  slide.add(arm);
  arm.add(elbow);
  elbow.add(wrist);
  elbow.position.x = upper;
  wrist.position.x = lower;
  const groups = [base, slide, arm, elbow, wrist];
  const previewMaterial = ghost
    ? new T.MeshBasicMaterial({ color: 0xe28d22, transparent: true, opacity: .32, depthWrite: false })
    : null;
  groups.forEach((group, i) => {
    if (ghost && i === 0) return;
    const mesh = new T.Mesh(geometry[i], previewMaterial ?? shellMaterial(i));
    mesh.castShadow = mesh.receiveShadow = !ghost;
    group.add(mesh);
  });
  return {
    groups,
    base,
    slide,
    arm,
    elbow,
    wrist,
    set(q) {
      slide.position.z = q[2];
      arm.rotation.z = q[0];
      elbow.rotation.z = q[1];
      wrist.rotation.z = q[3];
      base.updateMatrixWorld(true);
    },
  };
}

function axes(size) {
  const group = new T.Group();
  for (let i = 0; i < 3; i++) {
    const arrow = new T.ArrowHelper(
      vec().setComponent(i, 1),
      vec(),
      size,
      colors[i],
      size * 0.22,
      size * 0.14,
    );
    arrow.traverse((part) => {
      if (part.material) {
        part.material.depthTest = false;
        part.renderOrder = 8;
      }
    });
    group.add(arrow);
  }
  return group;
}
const trailLength = 1200;

// Dynamic lines often change every animation frame. Allocate the attributes
// once and change only their contents, never dispose/recreate GPU resources.
function line(color, dashed = false, capacity = 2) {
  const opts = { color, depthTest: false, transparent: true, opacity: 0.95 };
  const geometry = new T.BufferGeometry();
  const buffer = (size) =>
    new T.BufferAttribute(new Float32Array(capacity * size), size).setUsage(T.DynamicDrawUsage);
  geometry.setAttribute('position', buffer(3));
  if (dashed) geometry.setAttribute('lineDistance', buffer(1));
  geometry.setDrawRange(0, 0);
  const obj = new T.Line(
    geometry,
    dashed
      ? new T.LineDashedMaterial({ ...opts, dashSize: 0.009, gapSize: 0.005 })
      : new T.LineBasicMaterial(opts),
  );
  obj.frustumCulled = false;
  obj.renderOrder = 5;
  return obj;
}
function points(line, list) {
  const { position, lineDistance } = line.geometry.attributes;
  let distance = 0;
  for (let i = 0; i < list.length; i++) {
    const p = list[i];
    position.setXYZ(i, p.x, p.y, p.z);
    if (lineDistance) {
      if (i) distance += p.distanceTo(list[i - 1]);
      lineDistance.setX(i, distance);
    }
  }
  line.geometry.setDrawRange(0, list.length);
  if (!list.length) return;
  for (const attr of Object.values(line.geometry.attributes)) {
    attr.clearUpdateRanges();
    attr.addUpdateRange(0, list.length * attr.itemSize);
    attr.needsUpdate = true;
  }
}
function place(group, pose) {
  group.visible = !!pose;
  if (pose) {
    group.position.fromArray(pose.position);
    group.quaternion.fromArray(pose.orientation);
  }
}

function canBlend(s) {
  return (
    s.enabled !== false &&
    !s.errors?.length &&
    !s.stop_unconfirmed &&
    !s.recovery_required &&
    !s.ros2_control?.stopping &&
    !s.physical_teach?.active &&
    !['fault', 'offline', 'paused', 'disabled'].includes(s.mode)
  );
}

// A short replay buffer only interpolates between measured joint samples.
// Never feed its display values back into commands, telemetry, or the trail.
class PosePlayback {
  constructor() {
    this.samples = [];
  }

  push(state, now) {
    const t = measurementTime(state);
    const previous = this.samples.at(-1);
    const dt = t - previous?.t;
    const current = { t, state, received: now };
    const continuous =
      previous && Number.isFinite(dt) && dt > 0 && dt <= 120 && now - previous.received < 200;
    const stationary =
      continuous &&
      this.samples.length === 1 &&
      previous.state.positions.every((value, i) => value === state.positions[i]) &&
      !!state.tcp_pose === !!previous.state.tcp_pose &&
      (!state.tcp_pose ||
        ['position', 'orientation'].every((key) =>
          previous.state.tcp_pose[key].every((value, i) => value === state.tcp_pose[key][i]),
        ));
    const blend =
      continuous &&
      canBlend(previous.state) &&
      canBlend(state) &&
      !!state.tcp_pose === !!previous.state.tcp_pose &&
      !(previous.state.motion && !state.motion) &&
      !(previous.state.streaming && !state.streaming);
    if (!blend || stationary) {
      this.samples = [current];
      this.cursor = t;
      this.offset = now - t;
      this.delay = 55;
      return !stationary;
    }
    // Track the shortest transport delay; bursts cannot rewind displayed time.
    this.offset = Math.min(this.offset + dt * 0.005, now - t);
    this.delay = T.MathUtils.clamp(this.delay * 0.8 + dt * 0.22, 32, 90);
    this.samples.push(current);
    if (this.samples.length > 8) this.samples.shift();
    return true;
  }

  at(now) {
    const end = this.samples.at(-1);
    if (!end) return null;
    this.cursor = Math.min(end.t, Math.max(this.cursor, now - this.offset - this.delay));
    while (this.samples.length > 1 && this.samples[1].t <= this.cursor) this.samples.shift();
    const [a, b] = this.samples;
    const f = b ? T.MathUtils.clamp((this.cursor - a.t) / (b.t - a.t), 0, 1) : 0;
    return { from: a.state, to: b?.state, f };
  }
}

export class Viewer {
  constructor() {
    this.scene = new T.Scene();
    this.scene.background = new T.Color('#eaf0f6');
    this.scene.fog = new T.Fog('#eaf0f6', 1.35, 2.7);
    this.camera = new T.PerspectiveCamera(33, 1, 0.005, 15);
    this.camera.up.set(0, 0, 1);
    const canvas = $('arm');
    const gl = canvas.getContext('webgl2', { antialias: true, alpha: false });
    if (gl) {
      this.renderer = new T.WebGLRenderer({ canvas, context: gl, antialias: true });
      this.renderer.setPixelRatio(Math.min(1.7, window.devicePixelRatio));
      this.renderer.shadowMap.enabled = true;
      this.renderer.shadowMap.type = T.PCFSoftShadowMap;
      this.renderer.shadowMap.autoUpdate = false;
      this.renderer.outputColorSpace = T.SRGBColorSpace;
    } else {
      this.fallback = canvas.getContext('2d');
    }
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.minDistance = 0.25;
    this.controls.maxDistance = 3;
    this.controls.maxPolarAngle = Math.PI * 0.93;
    this.controls.addEventListener('change', () => this.draw());
    this.scene.add(new T.HemisphereLight(0xffffff, 0x98abc5, 1.9));
    const key = new T.DirectionalLight(0xfff9ef, 2.05);
    key.position.set(0.48, -0.74, 1.5);
    key.castShadow = true;
    key.shadow.mapSize.set(768, 768);
    Object.assign(key.shadow.camera, { left: -0.6, right: 0.65, top: 0.65, bottom: -0.6, near: 0.1, far: 3 });
    key.shadow.normalBias = 0.001;
    key.shadow.bias = -0.00015;
    this.scene.add(key);
    const fill = new T.DirectionalLight(0xd1e4ff, 1.15);
    fill.position.set(-0.75, 0.42, 0.75);
    this.scene.add(fill);
    const plane = new T.Mesh(
      new T.PlaneGeometry(20, 20),
      new T.MeshStandardMaterial({ color: 0xdde7f2, roughness: 1 }),
    );
    plane.receiveShadow = true;
    plane.position.z = -0.0252;
    this.scene.add(plane);
    for (const [n, c] of [
      [100, 0xc8d7e4],
      [20, 0xb0c3d6],
    ]) {
      const grid = new T.GridHelper(5, n, c, c);
      grid.rotation.x = Math.PI / 2;
      grid.position.z = -0.025;
      grid.material.transparent = true;
      grid.material.opacity = n === 100 ? 0.6 : 0.7;
      this.scene.add(grid);
    }
    this.reach = new T.Group();
    this.reach.visible = false;
    this.scene.add(this.reach);
    this.baseAxes = axes(0.088);
    this.tcpAxes = axes(0.068);
    this.refAxes = axes(0.076);
    this.axes = new T.Group();
    this.axes.add(this.baseAxes, this.tcpAxes, this.refAxes);
    this.playback = new PosePlayback();
    this.trail = line('#00978b', false, trailLength);
    this.rehearsal = line('#d38211', false, trailLength);
    this.rehearsal.visible = false;
    this.scene.add(this.rehearsal);
    this.trace = [];
    this.toolLine = line('#3b6caa', true);
    this.aim = line('#de880f', true);
    this.aim.visible = false;
    this.marker = new T.Mesh(
      new T.SphereGeometry(0.005),
      new T.MeshBasicMaterial({ color: 0x00a690, depthTest: false }),
    );
    this.marker.renderOrder = 9;
    this.scene.add(this.axes, this.trail, this.aim, this.toolLine, this.marker);
    this.labels = [];
    this.bind();
    this.observer = new ResizeObserver(() => this.resize());
    this.observer.observe($('scene'));
    this.resize();
    this.view('iso');
  }

  async load() {
    const response = await fetch('/robot/model.urdf', { cache: 'no-store' });
    if (!response.ok) throw Error('无法读取机械臂 URDF');
    const {links, geometry} = await parseUrdf(await response.text());
    this.model = robotModel(links, geometry);
    this.ghost = robotModel(links, geometry, true);
    this.ghost.base.visible = false;
    this.scene.add(this.model.base, this.ghost.base);
    const shell = new T.Mesh(
      new T.CylinderGeometry(links[0] + links[1], links[0] + links[1], 0.24, 80, 1, true),
      new T.MeshBasicMaterial({
        side: T.DoubleSide,
        transparent: true,
        opacity: 0.05,
        color: 0x1b6eee,
        depthWrite: false,
      }),
    );
    shell.rotation.x = Math.PI / 2;
    shell.position.z = 0.125;
    this.reach.add(shell);
    for (const z of [0.005, 0.245]) {
      const edge = line('#7a9bc8', true, 121);
      points(
        edge,
        Array.from({ length: 121 }, (_, i) =>
          vec(Math.cos((i * Math.PI) / 60) * 0.4, Math.sin((i * Math.PI) / 60) * 0.4, z),
        ),
      );
      this.reach.add(edge);
    }
    for (const [key, label, group, offset] of [
      ['j1', 'J1', this.model.arm, [0, 0, 0.239]],
      ['j2', 'J2', this.model.elbow, [0, 0, 0.245]],
      ['j3', 'J3', this.model.slide, [-0.135, 0, 0.225]],
      ['j4', 'J4', this.model.wrist, [0, 0, 0.224]],
      ['tcp', 'TCP', this.marker, [0.01, 0, -0.03]],
    ]) {
      const badge = document.createElement('span');
      badge.className = key;
      badge.textContent = label;
      $('labels').append(badge);
      this.labels.push({ badge, group, offset });
    }
    $('scene').dataset.modelUrl = '/robot/model.urdf';
    $('model-status').textContent = this.renderer ? 'M1 Pro · 原厂 CAD' : 'M1 Pro · CAD 软件渲染';
    $('model-status').title = '动画仅在相邻实测反馈间插值，最多缓冲 90 ms。数值和轨迹来自原始测量。';
    this.update(this.state);
  }

  bind() {
    for (const button of document.querySelectorAll('[data-view]'))
      button.onclick = () => this.view(button.dataset.view);
    $('reset-view').onclick = () => this.view('iso');
    $('arm').addEventListener('dblclick', () => this.view('iso'));
    for (const [key, group] of [
      ['axes', this.axes],
      ['trail', this.trail],
      ['workspace', this.reach],
    ]) {
      const button = $('toggle-' + key);
      button.onclick = () => {
        group.visible = !group.visible;
        button.setAttribute('aria-pressed', String(group.visible));
        this.draw();
      };
    }
    $('clear-trail').onclick = () => {
      this.trace = [];
      points(this.trail, []);
      this.draw();
    };
    $('expand').onclick = () => {
      const expanded = $('viewer').classList.toggle('expanded');
      $('expand').setAttribute('aria-pressed', String(expanded));
      $('expand').title = expanded ? '收起三维视图' : '展开三维视图';
      this.resize();
    };
  }

  view(name) {
    const dir = { iso: [0.62, -1.1, 0.52], front: [0, -1, 0.01], top: [0, -0.00001, 1], side: [1, 0, 0.02] }[
      name
    ];
    this.controls.target.set(0.072, 0, 0.287);
    const distance = (name === 'top' ? 1.26 : 1.42) * Math.max(1, 1.12 / this.camera.aspect);
    this.camera.position.copy(
      vec(...dir)
        .normalize()
        .multiplyScalar(distance)
        .add(this.controls.target),
    );
    this.controls.update();
    document
      .querySelectorAll('[data-view]')
      .forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.view === name)));
    this.draw();
  }

  resize() {
    const width = $('scene').clientWidth,
      height = $('scene').clientHeight;
    if (!width || !height) return;
    this.width = width;
    this.height = height;
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    if (this.renderer) this.renderer.setSize(width, height, false);
    else {
      this.fallback.canvas.width = width;
      this.fallback.canvas.height = height;
    }
    this.draw();
  }

  rehearsalPath(samples) {
    // Two complete robots plus the path can saturate a software WebGL
    // renderer. Reduce only the rehearsal draw buffer, not sampling rates.
    if (this.renderer && !this.rehearsal.visible) {
      this.originalRatio = this.renderer.getPixelRatio();
      this.renderer.setPixelRatio(Math.min(this.originalRatio, 0.7));
    }
    this.route = samples.map(([a,b,z]) => vec(
      .2 * (Math.cos(a) + Math.cos(a+b)), .2 * (Math.sin(a) + Math.sin(a+b)), z,
    ));
    points(this.rehearsal, this.route);
    this.rehearsal.visible = true;
  }

  rehearse(q) {
    if (!q && this.rehearsal.visible) {
      this.rehearsal.visible = false;
      if (this.renderer) this.renderer.setPixelRatio(this.originalRatio);
    }
    this.preview(q);
    if (!this.ghost) return;
    if (q) $('target-note').textContent = '预演 · 虚拟姿态';
    else $('target-note').textContent = '虚线为目标预览';
  }

  preview(q, pose) {
    this.draft = { q, pose };
    if (!this.model || !this.state?.connected) return;
    this.ghost.base.visible = !!q;
    if (q) this.ghost.set(q);
    this.aim.visible = !!(q || pose);
    $('target-note').hidden = !this.aim.visible;
    this.draw();
  }

  update(state) {
    this.state = state;
    if (!this.model) return;
    const missing = !state?.connected || state.positions?.length !== 4 || !state.positions.every(Number.isFinite);
    this.model.base.visible = !missing;
    $('scene-status').hidden = !missing;
    $('scene-status').textContent = missing ? '等待有效关节反馈' : '';
    if (missing) {
      this.playback.samples.length = 0;
      this.poseDirty = false;
      if (this.renderer) this.renderer.shadowMap.needsUpdate = true;
      this.draft = null;
      this.trace = [];
      points(this.trail, []);
      $('target-note').hidden = true;
      $('labels').hidden = true;
      this.marker.visible = this.axes.visible = this.ghost.base.visible = this.aim.visible = false;
      this.toolLine.visible = false;
      this.draw();
      return;
    }
    $('labels').hidden = false;
    this.axes.visible = $('toggle-axes').getAttribute('aria-pressed') === 'true';
    const now = performance.now();
    const revision = measurementIdentity(state);
    const previous = this.playback.samples.at(-1);
    const dt = measurementTime(state) - previous?.t;
    if (this.revision !== revision || dt < 0 || dt > 120 || (previous && now - previous.received >= 200)) {
      this.playback.samples.length = 0;
      this.trace = [];
      points(this.trail, []);
      if (this.revision !== revision) this.preview();
      this.revision = revision;
    } else if (
      dt === 0 &&
      canBlend(state) &&
      canBlend(previous.state) &&
      !!state.motion === !!previous.state.motion &&
      !!state.streaming === !!previous.state.streaming
    ) {
      return;
    }
    if (!this.playback.push(state, now)) return;
    this.poseDirty = true;
    place(this.refAxes, state.frames?.reference);
    if (state.tcp_pose) {
      const p = vec().fromArray(state.tcp_pose.position);
      const prev = this.trace.at(-1);
      if (!prev || p.distanceToSquared(prev) > 1e-8) {
        p.measuredAt = measurementTime(state);
        this.trace.push(p);
        if (this.trace.length > trailLength) this.trace.shift();
        points(this.trail, this.trace);
      }
    }
    this.draw();
  }

  drawPose(now) {
    if (!this.poseDirty) return;
    const sample = this.playback.at(now);
    if (!sample) return;
    const { from, to, f } = sample;
    const q = to
      ? from.positions.map((v, i) => T.MathUtils.lerp(v, to.positions[i], f))
      : from.positions;
    this.model.set(q);
    if (this.renderer && (!to || !this.lastShadow || now - this.lastShadow >= 32)) {
      this.renderer.shadowMap.needsUpdate = true;
      this.lastShadow = now;
    }
    const tcp = from.tcp_pose;
    place(this.marker, tcp);
    place(this.tcpAxes, tcp);
    if (tcp && to?.tcp_pose) {
      this.marker.position.lerp(vec().fromArray(to.tcp_pose.position), f);
      this.tcpAxes.position.copy(this.marker.position);
      this.tcpAxes.quaternion.slerp(new T.Quaternion().fromArray(to.tcp_pose.orientation), f);
    }
    const flange = this.model.wrist.getWorldPosition(vec());
    // Retain every captured point, but never let the tail overtake the
    // interpolated marker while the display catches up to the latest sample.
    let count = this.trace.length;
    while (count && this.trace[count - 1].measuredAt > this.playback.cursor) count--;
    this.trail.geometry.setDrawRange(0, count);
    this.toolLine.visible = !!tcp && flange.distanceToSquared(this.marker.position) > 4e-8;
    if (this.toolLine.visible) points(this.toolLine, [flange, this.marker.position]);
    this.poseDirty = !!to;
    if (to) this.draw();
  }

  project(p) {
    const a = p.clone().project(this.camera);
    return [(a.x + 1) * 0.5 * this.width, (1 - a.y) * 0.5 * this.height, a.z];
  }

  draw() {
    if (!this.width || this.frame) return;
    this.frame = requestAnimationFrame((now) => {
      this.frame = null;
      // The read-only path has one pose per 40 ms. Avoid rendering two
      // meshes again for every intermediate telemetry event on slow GPUs.
      if (this.rehearsal.visible && now - (this.lastRehearsalDraw ?? -Infinity) < 39) {
        this.draw();
        return;
      }
      if (this.rehearsal.visible) this.lastRehearsalDraw = now;
      this.drawPose(now);
      if (this.aim.visible) {
        const endpoint = this.draft.pose
          ? vec().fromArray(this.draft.pose.position)
          : this.ghost.wrist.getWorldPosition(vec());
        points(this.aim, [this.model.wrist.getWorldPosition(vec()), endpoint]);
      }
      this.camera.updateMatrixWorld();
      this.onProject?.();
      if (this.renderer) this.renderer.render(this.scene, this.camera);
      else this.drawSoftware();
      const boxes = [];
      for (const { badge, group, offset } of this.labels) {
        const [x, y, z] = this.project(group.localToWorld(vec(...offset)));
        const hidden =
          z > 1 ||
          z < -1 ||
          x < 12 ||
          x > this.width - 12 ||
          y < 10 ||
          y > this.height - 10 ||
          !group.visible ||
          (!this.axes.visible && badge.className !== 'tcp') ||
          boxes.some(([u, v]) => Math.abs(u - x) < 30 && Math.abs(v - y) < 18);
        if (badge.hidden !== hidden) badge.hidden = hidden;
        if (!hidden) {
          badge.style.transform = `translate3d(${x}px,${y}px,0) translate(-50%, -50%)`;
          boxes.push([x, y]);
        }
      }
      this.drawTriad();
      const rendered = String(!!this.model?.base.visible);
      if ($('arm').dataset.rendered !== rendered) $('arm').dataset.rendered = rendered;
    });
  }

  drawTriad() {
    const ctx = $('triad').getContext('2d');
    ctx.clearRect(0, 0, 152, 152);
    ctx.save();
    ctx.translate(76, 76);
    ctx.scale(2, 2);
    const inv = this.camera.quaternion.clone().invert();
    for (let i = 0; i < 3; i++) {
      const end = vec().setComponent(i, 1).applyQuaternion(inv);
      const x = end.x * 24,
        y = -end.y * 24;
      ctx.lineWidth = 2;
      ctx.strokeStyle = ctx.fillStyle = colors[i];
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(x, y);
      ctx.stroke();
      ctx.font = 'bold 10px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('XYZ'[i], x * 1.36, y * 1.36);
    }
    ctx.restore();
  }

  // Projection fallback for embedded browsers without WebGL 2.
  drawSoftware() {
    const ctx = this.fallback;
    ctx.clearRect(0, 0, this.width, this.height);
    ctx.lineCap = ctx.lineJoin = 'round';
    const stroke = (path, color, width) => {
      ctx.beginPath();
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      path.forEach((v, i) => {
        const [x, y] = this.project(v);
        if (i) ctx.lineTo(x, y);
        else ctx.moveTo(x, y);
      });
      ctx.stroke();
    };
    if (this.model?.base.visible) drawCad(ctx, this.model, this.camera);
    ctx.save();
    ctx.globalCompositeOperation = 'destination-over';
    for (let i = -10; i <= 10; i++) {
      stroke([vec(i / 20, -0.5, 0), vec(i / 20, 0.5, 0)], '#c8d7e5', 1);
      stroke([vec(-0.5, i / 20, 0), vec(0.5, i / 20, 0)], '#c8d7e5', 1);
    }
    ctx.restore();
    if (!this.model?.base.visible) return;
    const at = (group, z) => group.localToWorld(vec(0, 0, z));
    const { wrist } = this.model;
    if (this.trail.visible) stroke(this.trace.slice(0, this.trail.geometry.drawRange.count), '#008878', 2);
    if (this.rehearsal.visible) {
      stroke(this.route, '#' + this.rehearsal.material.color.getHexString(), 2);
      stroke([at(this.ghost.arm, .085), at(this.ghost.elbow, .085),
        at(this.ghost.elbow, .042), at(this.ghost.wrist, .042), at(this.ghost.wrist, 0)],
        '#' + this.rehearsal.material.color.getHexString(), 6);
    }
    if (this.aim.visible)
      stroke(
        [
          at(wrist, 0),
          this.draft?.pose ? vec().fromArray(this.draft.pose.position) : at(this.ghost.wrist, 0),
        ],
        '#d08b22',
        2,
      );
    if (this.reach.visible)
      stroke(
        Array.from({ length: 81 }, (_, i) =>
          vec(0.4 * Math.cos((i * Math.PI) / 40), 0.4 * Math.sin((i * Math.PI) / 40), 0),
        ),
        '#477ade',
        1,
      );
    if (this.tcpAxes.visible && this.axes.visible)
      for (let k = 0; k < 3; k++)
        stroke(
          [this.tcpAxes.position, this.tcpAxes.localToWorld(vec().setComponent(k, 0.065))],
          colors[k],
          2,
        );
  }
}
