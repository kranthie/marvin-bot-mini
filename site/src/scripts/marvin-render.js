// Shared rendering for the site's Marvin Bot viewers: turns a part of window.MARVIN_MODEL into
// three.js geometry with smooth shading, and sets up physically based lighting.
//
// The code-CAD meshes are exported as plain triangles with no normals. Flat shading shows every
// facet; shading every vertex smooth rounds off the real edges. Like a CAD viewer or USD's
// crease-angle normals in Isaac Sim, the vertex normals are smoothed only across edges flatter than
// CREASE, so cylinders and fillets look round and corners stay sharp.
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { unzlibSync } from 'three/addons/libs/fflate.module.js';
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';

const CREASE = (35 * Math.PI) / 180;
// toCreasedNormals groups positions in 0.01-unit cells. At metre scale this
// blends unrelated features and makes each corner scan thousands of faces.
// A power of two shrinks the cells below 10 nm and scales back exactly.
const NORMAL_SCALE = 2 ** 20;

// Redraw on camera changes (including damping), resize or a UI change. Only
// request consecutive frames while draw returns true and the model is in view.
export function renderOnDemand(host, controls, resize, draw) {
  let visible = false, pending = null, last = null;
  function request() {
    if (visible && pending === null) pending = requestAnimationFrame(frame);
  }
  function frame(now) {
    pending = null;
    const dt = last === null ? 0 : (now - last) / 1000;
    controls.update();
    if (draw(now, dt)) { last = now; request(); }
    else last = null;
  }
  function stop() {
    if (pending !== null) cancelAnimationFrame(pending);
    pending = last = null;
  }
  const visibility = new IntersectionObserver(([entry]) => {
    visible = entry.isIntersecting;
    if (visible) request();
    else stop();
  });
  const size = new ResizeObserver(() => { resize(); request(); });
  controls.addEventListener('change', request);
  visibility.observe(host);
  size.observe(host);
  resize();
  return {request, dispose() {
    visible = false;
    stop();
    controls.removeEventListener('change', request);
    size.disconnect();
    visibility.disconnect();
  }};
}

export function decodeBin(M) {
  const raw = atob(M.bin), buf = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) buf[i] = raw.charCodeAt(i);
  if (!M.encoding) return buf.buffer; // Also accept cached, uncompressed models.
  if (M.encoding !== 'delta16-zlib') throw new Error('Unknown model encoding');
  // Invert encode_mesh_data() in build_model.py. Rejoin the byte lanes,
  // undo the zigzag transform and add the corresponding word one triple back.
  const lanes = unzlibSync(buf), words = new Uint16Array(lanes.length / 2);
  for (let i = 0; i < words.length; i++) {
    const z = lanes[i] | (lanes[i + words.length] << 8);
    const delta = (z >>> 1) ^ -(z & 1);
    words[i] = delta + (i < 3 ? 0 : words[i - 3]);
  }
  return words.buffer;
}

export function partGeometry(p, AB) {
  if (p.kind === 'box') return new THREE.BoxGeometry(...p.size);
  if (p.kind !== 'mesh') { const g = new THREE.CylinderGeometry(p.r, p.r, p.len, 48); g.rotateX(Math.PI / 2); return g; }
  const nv = p.v[1], q = new Uint16Array(AB, p.v[0], nv * 3), pos = new Float32Array(nv * 3);
  for (let i = 0; i < nv * 3; i++) {
    const axis = i % 3;
    const value = p.mirrorY && axis === 1 ? 65535 - q[i] : q[i];
    pos[i] = (p.lo[axis] + (value / 65535) * p.span[axis]) * NORMAL_SCALE;
  }
  const Index = p.i[2] === 4 ? Uint32Array : Uint16Array;
  let indices = new Index(AB, p.i[0], p.i[1]);
  if (p.mirrorY) {
    // Reflection reverses winding. Keep outward normals and face order
    // without changing the left part's shared index buffer.
    indices = indices.slice();
    for (let i = 1; i < indices.length; i += 3) {
      const b = indices[i];
      indices[i] = indices[i + 1];
      indices[i + 1] = b;
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setIndex(new THREE.BufferAttribute(indices, 1));
  const geometry = toCreasedNormals(g, CREASE);
  const xyz = geometry.attributes.position.array;
  for (let i = 0; i < xyz.length; i++) xyz[i] /= NORMAL_SCALE;
  // The creased geometry has one vertex per triangle corner in the original face order.
  if (p.whiteFaces) {
    const colour = new Float32Array(geometry.attributes.position.count * 3);
    const white = srgb(FINISH.cover), black = srgb(FINISH.dark);
    for (let i = 0; i < colour.length; i += 3) {
      (i < p.whiteFaces * 9 ? white : black).toArray(colour, i);
    }
    geometry.setAttribute('color', new THREE.BufferAttribute(colour, 3));
  }
  return geometry;
}

// Black PAHT-CF and PETG frame, two-colour PETG covers and black TPU soles.
const FINISH = {
  metal: [0.78, 0.80, 0.83], graphite: [0.16, 0.17, 0.19], motor: [0.30, 0.31, 0.34], cover: [0.92, 0.93, 0.94],
  gloss: [0.05, 0.05, 0.06], dark: [0.09, 0.09, 0.10], bought: [0.25, 0.25, 0.27], tpu: [0.10, 0.10, 0.11], box: [0.22, 0.23, 0.26],
  petg: [0.90, 0.91, 0.92], pacf: [0.16, 0.17, 0.19],
};
function finishOf(p) {
  if (p.material === 'stainless steel') return 'metal';
  if (p.kind === 'cyl' || p.cat === 'actuator') return 'motor';
  if (p.kind === 'box') return 'box';
  const n = p.name || '';
  if (n === 'head_visor' || n === 'head_camera_frame') return 'gloss';
  if (n.startsWith('head_shell') || n === 'neck_cover') return 'cover';
  if (p.material === 'petg_black') return 'dark';
  if (p.process === 'cover') return 'cover';
  if (p.process === 'cnc' || p.process === 'service') return 'metal';
  if (p.material === 'tpu') return 'tpu';
  if (p.material === 'petg') return 'petg';
  if (p.material === 'pa_cf') return 'pacf';
  if (p.process === 'bought') return 'bought';
  return 'graphite';
}
const srgb = (c) => new THREE.Color().setRGB(c[0], c[1], c[2], THREE.SRGBColorSpace);

// The physical servo finishes are both dark. Use distinct colours for X-ray views.
const MOTOR_COLOURS = { STS3250: '#ffb454', 'STS3215-C018': '#4fb3ff' };
export const codeColour = (p) => MOTOR_COLOURS[p.model] ? new THREE.Color(MOTOR_COLOURS[p.model]) : srgb(p.rgba);

// Changing an opaque material to X-ray also changes the shader's alpha output.
export function setOpacity(material, opacity) {
  const transparent = opacity < 1;
  if (material.transparent !== transparent) {
    material.transparent = transparent;
    material.needsUpdate = true;
  }
  material.opacity = opacity;
  material.depthWrite = !transparent;
}

export function partMaterial(p) {
  const f = finishOf(p);
  const metal = f === 'metal' || f === 'motor';
  return new THREE.MeshStandardMaterial({
    color: p.whiteFaces ? 0xffffff : srgb(FINISH[f]),
    vertexColors: Boolean(p.whiteFaces),
    metalness: f === 'metal' ? 0.65 : 0.0,
    roughness: f === 'gloss' ? 0.15 : metal ? 0.35 : f === 'cover' || f === 'petg' ? 0.45 : 0.6,
    envMapIntensity: metal || f === 'gloss' ? 0.9 : 0.3,
  });
}

// Neutral tone mapping (keeps base colours true, unlike filmic curves that grey them) and an image-based "studio" environment for reflections, plus a key light
// that casts soft shadows. Returns the key light so a viewer can aim it.
export function setupLighting(renderer, scene) {
  renderer.toneMapping = THREE.NeutralToneMapping;
  renderer.toneMappingExposure = 0.9;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  pmrem.dispose();
  scene.add(new THREE.HemisphereLight(0xdfe8f5, 0x626676, 0.55));
  const key = new THREE.DirectionalLight(0xfff2e5, 2.1);
  key.position.set(2, -1.5, 3.2);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.radius = 4;
  key.shadow.bias = -0.0001;
  key.shadow.normalBias = 0.0007;
  Object.assign(key.shadow.camera, { left: -0.65, right: 0.65, top: 0.65, bottom: -0.65, near: 0.5, far: 8 });
  key.target.position.z = 0.3;
  scene.add(key, key.target);
  const rim = new THREE.DirectionalLight(0xbad9ff, 1.0);
  rim.position.set(-2, 2, 2);
  scene.add(rim);
  return key;
}

// A floor that only shows the robot's shadow, for transparent backgrounds.
export function shadowFloor(size = 4) {
  const f = new THREE.Mesh(new THREE.PlaneGeometry(size, size), new THREE.ShadowMaterial({ opacity: 0.35 }));
  f.receiveShadow = true;
  f.position.z = -0.0005;
  return f;
}
