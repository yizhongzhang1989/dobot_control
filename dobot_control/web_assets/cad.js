// The five meshes come from Dobot's SolidWorks export. Only visual origins
// come from these files; the wrist pivot remains the controller flange.
import * as T from 'three';

const links = ['base_link', 'carriage', 'upper_arm', 'forearm', 'flange'];
const prefix = 'package://dobot_control/meshes/';

// Project the paint onto the column in its original CAD coordinates (1 px/mm).
// Colouring whole facets leaves wedges where long faces cross a paint seam.
const width = 256, height = 704;
const white = 0xf0f3f6;

function columnPaint() {
  const data = new Uint8Array(width * height * 4);
  for (let z = 0; z < height; z++) {
    for (let u = 0; u < width; u++) {
      const x = u - width / 2;
      const dark = z < 75 || z >= 659 || x >= 44;
      const color = dark ? 0x303c49 : x >= -32 && x < -16 ? 0x1c72bb : white;
      const i = (z * width + u) * 4;
      data[i] = color >> 16;
      data[i + 1] = color >> 8;
      data[i + 2] = color;
      data[i + 3] = 255;
    }
  }
  const map = new T.DataTexture(data, width, height);
  map.colorSpace = T.SRGBColorSpace;
  map.magFilter = T.LinearFilter;
  map.minFilter = T.LinearMipmapLinearFilter;
  map.generateMipmaps = true;
  map.needsUpdate = true;
  return map;
}

export function shellMaterial(index) {
  const paint = index === 0 ? { map: columnPaint() } : { color: index === 4 ? 0x607283 : white };
  return new T.MeshStandardMaterial({ ...paint, metalness: 0.13, roughness: 0.49 });
}

async function readMesh(xml, link) {
  const visual = xml.querySelector('link[name="' + link + '"] > visual');
  const path = visual?.querySelector('mesh')?.getAttribute('filename');
  const offset = visual?.querySelector('origin')?.getAttribute('xyz').trim().split(/\s+/).map(Number);
  if (!path?.startsWith(prefix) || offset?.length !== 3 || !offset.every(Number.isFinite))
    throw Error('M1 Pro 外形数据不完整：' + link);
  const response = await fetch('/robot/meshes/' + encodeURIComponent(path.slice(prefix.length)));
  if (!response.ok) throw Error('无法加载 M1 Pro 部件：' + link);
  const data = new DataView(await response.arrayBuffer());
  const count = data.getUint32(80, true);
  if (!count || data.byteLength !== 84 + count * 50) throw Error('无效的 M1 Pro STL：' + link);
  const p = new Float32Array(count * 9);
  for (let i = 0; i < count; i++) {
    for (let j = 0; j < 9; j++) p[i * 9 + j] = data.getFloat32(96 + 50 * i + 4 * j, true);
  }
  const geo = new T.BufferGeometry();
  geo.setAttribute('position', new T.BufferAttribute(p, 3));
  if (link === 'base_link') {
    const uv = new Float32Array(count * 6);
    for (let i = 0; i < count * 3; i++) {
      uv[2 * i] = 0.5 + (p[3 * i] * 1000) / width;
      uv[2 * i + 1] = (p[3 * i + 2] * 1000) / height;
    }
    geo.setAttribute('uv', new T.BufferAttribute(uv, 2));
  }
  geo.translate(...offset);
  geo.computeVertexNormals();
  return geo;
}

export function loadMeshes(xml) {
  return Promise.all(links.map((name) => readMesh(xml, name)));
}

// Canvas fallback: CAD contains very long, thin triangles. Sorting by their
// average depth paints hidden parts through the shell. Compare depth per pixel
// instead, using reciprocal camera distance for perspective-correct UVs.
function project(v, positions, i, transform, w, h) {
  v.set(positions.getX(i), positions.getY(i), positions.getZ(i), 1).applyMatrix4(transform);
  v.w = 1 / v.w;
  v.x = (1 + v.x * v.w) * w * 0.5 - 0.5;
  v.y = (1 - v.y * v.w) * h * 0.5 - 0.5;
  return v.z * v.w >= -1 && v.z * v.w <= 1;
}

function triangle(buffer, a, b, c, uv, i, shade, color) {
  const { image, depth, paint } = buffer;
  const { width: w, height: h, data } = image;
  const bx = b.x - a.x, by = b.y - a.y;
  const cx = c.x - a.x, cy = c.y - a.y;
  const area = cx * by - cy * bx;
  if (area <= 0) return;
  const left = Math.max(0, Math.ceil(Math.min(a.x, b.x, c.x)));
  const right = Math.min(w - 1, Math.floor(Math.max(a.x, b.x, c.x)));
  const top = Math.max(0, Math.ceil(Math.min(a.y, b.y, c.y)));
  const bottom = Math.min(h - 1, Math.floor(Math.max(a.y, b.y, c.y)));
  for (let y = top; y <= bottom; y++) {
    for (let x = left; x <= right; x++) {
      const u = ((y - a.y) * cx - (x - a.x) * cy) / area;
      const v = ((x - a.x) * by - (y - a.y) * bx) / area;
      if (u < 0 || v < 0 || u + v > 1) continue;
      const index = y * w + x;
      const wa = (1 - u - v) * a.w, wb = u * b.w, wc = v * c.w;
      const z = wa + wb + wc;
      if (z <= depth[index]) continue;
      depth[index] = z;
      let r = color >> 16, g = (color >> 8) & 255, blue = color & 255;
      if (uv) {
        const tx = (wa * uv[i] + wb * uv[i + 2] + wc * uv[i + 4]) / z;
        const ty = (wa * uv[i + 1] + wb * uv[i + 3] + wc * uv[i + 5]) / z;
        const offset = (Math.max(0, Math.floor(ty * height)) * width + Math.floor(tx * width)) * 4;
        r = paint[offset];
        g = paint[offset + 1];
        blue = paint[offset + 2];
      }
      data[4 * index] = r * shade;
      data[4 * index + 1] = g * shade;
      data[4 * index + 2] = blue * shade;
      data[4 * index + 3] = 255;
    }
  }
}

export function drawCad(ctx, model, camera) {
  const { width: w, height: h } = ctx.canvas;
  let buffer = model.buffer;
  if (!buffer || buffer.image.width !== w || buffer.image.height !== h) {
    buffer = model.buffer = { image: ctx.createImageData(w, h), depth: new Float32Array(w * h) };
  }
  buffer.image.data.fill(0);
  buffer.depth.fill(0);
  const a = new T.Vector4(), b = new T.Vector4(), c = new T.Vector4();
  const normal = new T.Vector3();
  const view = new T.Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
  for (const group of model.groups) {
    const mesh = group.children.find((child) => child.isMesh);
    const { position, normal: normals, uv } = mesh.geometry.attributes;
    const transform = new T.Matrix4().multiplyMatrices(view, group.matrixWorld);
    const light = new T.Vector3(0.4, -0.5, 1).transformDirection(group.matrixWorld.clone().invert());
    const color = mesh.material.color.getHex();
    buffer.paint = mesh.material.map?.image.data;
    for (let i = 0; i < position.count; i += 3) {
      if (!project(a, position, i, transform, w, h) ||
          !project(b, position, i + 1, transform, w, h) ||
          !project(c, position, i + 2, transform, w, h)) continue;
      const shade = 0.79 + 0.25 * normal.fromBufferAttribute(normals, i).dot(light);
      triangle(buffer, a, b, c, uv?.array, i * 2, shade, color);
    }
  }
  ctx.putImageData(buffer.image, 0, 0);
}
