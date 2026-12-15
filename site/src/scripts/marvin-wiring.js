// Fitted CAD centrelines, in metres relative to their supporting links.
// The spans between anchors illustrate articulation, not simulated cable strain.
import * as THREE from 'three';
import { setOpacity } from './marvin-render.js';

export const wireTypes = {
  servo:  {label: 'Servo leads',   color: '#fa5754', radius: 0.0016},
  power:  {label: 'Power',         color: '#ff922f', radius: 0.002},
  signal: {label: 'Signal',        color: '#41bdff', radius: 0.002},
  ribbon: {label: 'Camera ribbon', color: '#ffe168', radius: 0.003},
};

const sides = 10;
const ring = Array.from({length: sides}, (_, i) => {
  const a = i * 2 * Math.PI / sides;
  return [Math.cos(a), Math.sin(a)];
});

// Reuse the same triangles as the robot moves. Transport the cross section
// along the route to avoid twisting the ribbon at bends or vertical runs.
function cable(route, links) {
  const spec = wireTypes[route.kind];
  const anchors = route.points.map(p => ({
    link: links[p.link], local: new THREE.Vector3(...p.xyz), position: new THREE.Vector3(),
  }));
  const curve = new THREE.CatmullRomCurve3(anchors.map(a => a.position));
  const segments = (anchors.length - 1) * 2;
  const g = new THREE.BufferGeometry();
  const positions = new THREE.BufferAttribute(new Float32Array((segments + 1) * sides * 3), 3);
  const normals = new THREE.BufferAttribute(new Float32Array(positions.array.length), 3);
  g.setAttribute('position', positions.setUsage(THREE.DynamicDrawUsage));
  g.setAttribute('normal', normals.setUsage(THREE.DynamicDrawUsage));
  const index = [];
  for (let i = 0; i < segments; i++) {
    for (let j = 0; j < sides; j++) {
      const a = i * sides + j, b = i * sides + (j + 1) % sides;
      index.push(a, b, a + sides, b, b + sides, a + sides);
    }
  }
  g.setIndex(index);
  const mat = new THREE.MeshStandardMaterial({color: spec.color, roughness: 0.55});
  const mesh = new THREE.Mesh(g, mat);
  mesh.name = route.name;
  mesh.userData.route = route;
  const path = Array.from({length: segments + 1}, () => new THREE.Vector3());
  const t = new THREE.Vector3(), u = new THREE.Vector3(), v = new THREE.Vector3();
  const width = spec.radius, height = route.kind === 'ribbon' ? 0.00055 : width;
  const crossSection = ring.map(([c, s]) => {
    const len = Math.hypot(c / width, s / height);
    return [c * width, s * height, c / width / len, s / height / len];
  });
  function update(changed) {
    if (!anchors.some(a => changed.has(a.link))) return;
    for (const a of anchors) a.position.copy(a.local).applyMatrix4(a.link.matrixWorld);
    for (let i = 0; i <= segments; i++) curve.getPoint(i / segments, path[i]);
    u.set(1, 0, 0);
    for (let i = 0; i <= segments; i++) {
      t.subVectors(path[Math.min(i + 1, segments)], path[Math.max(0, i - 1)]);
      if (t.lengthSq() < 1e-16) t.set(0, 0, 1);
      t.normalize();
      if (Math.abs(u.dot(t)) > 0.9999) {
        if (Math.abs(t.y) < 0.9) u.set(0, 1, 0);
        else u.set(0, 0, 1);
      }
      v.crossVectors(t, u).normalize();
      u.crossVectors(v, t);
      const p = path[i];
      for (let j = 0; j < sides; j++) {
        const [a, b, x, y] = crossSection[j], k = i * sides + j;
        positions.setXYZ(k, p.x + a*u.x + b*v.x, p.y + a*u.y + b*v.y, p.z + a*u.z + b*v.z);
        normals.setXYZ(k, x*u.x + y*v.x, x*u.y + y*v.y, x*u.z + y*v.z);
      }
    }
    positions.needsUpdate = normals.needsUpdate = true;
    g.computeBoundingSphere();
  }
  return {mesh, update};
}

export function createWiring(routes = [], links) {
  const cables = routes.map(r => cable(r, links));
  const meshes = cables.map(c => c.mesh);
  const matrices = new Map(routes.flatMap(r => r.points.map(p => [links[p.link], null])));
  const changed = new Set();
  function update() {
    if (!meshes.some(m => m.visible)) return;
    changed.clear();
    for (const [link, last] of matrices) {
      link.updateWorldMatrix(true, false);
      if (last?.equals(link.matrixWorld)) continue;
      changed.add(link);
      matrices.set(link, (last || new THREE.Matrix4()).copy(link.matrixWorld));
    }
    if (changed.size) for (const c of cables) c.update(changed);
  }
  function show({visible = true, kind = 'all', highlight = false, opacity = 1, selected = null, color = null} = {}) {
    for (const m of meshes) {
      const type = m.userData.route.kind;
      m.visible = visible && (kind === 'all' || kind === type);
      const mat = m.material;
      if (color !== null) mat.color.set(color);
      else mat.color.set(wireTypes[type].color).multiplyScalar(highlight ? 1 : 0.7);
      mat.emissive.copy(mat.color).multiplyScalar(m === selected ? 0.9 : highlight ? 0.26 : 0);
      setOpacity(mat, opacity);
    }
  }
  return {meshes, update, show};
}
