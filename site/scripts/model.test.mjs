// Run after python site/scripts/build_model.py, using the actual web payload.
import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { deflateSync } from 'node:zlib';
import { Group, Mesh, Raycaster, Vector3 } from 'three';
import { createWiring } from '../src/scripts/marvin-wiring.js';
import { assembly, coupledMinimum } from '../src/model/design.js';
import { codeColour, decodeBin, partGeometry, partMaterial } from '../src/scripts/marvin-render.js';

const payload = readFileSync(new URL('../public/guide/model/marvin_model.js', import.meta.url), 'utf8');
const model = JSON.parse(payload.split('window.MARVIN_MODEL=')[1].trim().slice(0, -1));
const buffer = decodeBin(model);

test('compressed triples decode signed deltas and wrap at the 16-bit limits', () => {
  // The two triples of deltas are (0, -1, +32767) and (-1, +1, -32768).
  const lanes = Uint8Array.of(0, 1, 254, 1, 2, 255, 0, 0, 255, 0, 0, 255);
  const bin = deflateSync(lanes).toString('base64');
  const expected = Uint16Array.of(0, 65535, 32767, 65535, 0, 65535);
  assert.deepEqual(new Uint16Array(decodeBin({bin, encoding:'delta16-zlib'})), expected);
  const legacy = Buffer.from(expected.buffer).toString('base64');
  assert.deepEqual(new Uint16Array(decodeBin({bin:legacy})), expected);
  assert.equal(model.encoding, 'delta16-zlib');
  assert.ok(Buffer.from(model.bin, 'base64').length < buffer.byteLength);
});

test('mirrored parts share mesh data and keep outward winding without mutating the source', () => {
  const mirrors = model.parts.filter(p => p.mirrorY);
  assert.ok(mirrors.length > 0);
  for (const p of mirrors) {
    const left = model.parts.find(q => q.name === p.name.replace(/^right_/, 'left_'));
    assert.deepEqual(p.v, left.v);
    assert.deepEqual(p.i, left.i);
  }
  const data = Uint16Array.of(0, 0, 0, 65535, 0, 0, 0, 65535, 0, 0, 1, 2);
  const part = {kind:'mesh', lo:[0, 0, 0], span:[1, 1, 1], v:[0, 3], i:[18, 3, 2]};
  const right = partGeometry({...part, mirrorY:true}, data.buffer).attributes;
  const left = partGeometry(part, data.buffer).attributes;
  assert.deepEqual([...right.position.array], [0, 1, 0, 0, 0, 0, 1, 1, 0]);
  assert.deepEqual([...left.position.array], [0, 0, 0, 1, 0, 0, 0, 1, 0]);
  assert.equal(right.normal.getZ(0), 1);
  assert.equal(left.normal.getZ(0), 1);
});

test('nearby disconnected surfaces keep their own normals, even below the crease angle', () => {
  // Two 3 mm triangles, one flat and one inclined by atan(1/3). The gap
  // between them rules out smoothing even though their normals are similar.
  const data = new Uint16Array([
    0, 0, 0,     65535, 0, 0,     0, 65535, 0,
    0, 0, 21845, 65535, 0, 21845, 0, 65535, 43690,
    0, 1, 2, 3, 4, 5,
  ]);
  const part = {kind:'mesh', lo:[0, 0, 0], span:[0.003, 0.003, 0.003], v:[0, 6], i:[36, 6, 2]};
  const {position, normal} = partGeometry(part, data.buffer).attributes;
  assert.equal(position.getZ(5), Math.fround(0.002));
  const flat = new Vector3(0, 0, 1), inclined = new Vector3(0, -1, 3).normalize();
  for (let i = 0; i < 6; i++) {
    const n = new Vector3().fromBufferAttribute(normal, i);
    assert.ok(n.distanceTo(i < 3 ? flat : inclined) < 1e-6);
  }
});

test('wiring filters share the fitted routes and stay attached through a pose change', () => {
  const links = Object.fromEntries([model.root, ...model.joints.map(j => j.child)].map(n => [n, new Group()]));
  for (const joint of model.joints) {
    links[joint.child].position.set(...joint.xyz);
    links[joint.parent].add(links[joint.child]);
  }
  const wires = createWiring(model.wiring, links);
  wires.update();
  assert.equal(wires.meshes.length, 36);
  wires.show({color:0x101010});
  assert.ok(wires.meshes.every(m => m.material.color.getHex() === 0x101010 && m.material.emissive.getHex() === 0));
  wires.show({highlight:true});
  assert.equal(new Set(wires.meshes.map(m => m.material.color.getHex())).size, 4);
  for (const [kind, count] of Object.entries({servo:27, power:3, signal:5, ribbon:1, all:36})) {
    wires.show({kind});
    assert.equal(wires.meshes.filter(m => m.visible).length, count);
  }
  for (const m of wires.meshes) {
    assert.ok(m.geometry.boundingSphere.radius > 0);
    assert.ok(m.geometry.attributes.normal.array.every(Number.isFinite));
    assert.ok(m.geometry.attributes.position.array.every(Number.isFinite));
  }
  const ribbon = wires.meshes.find(m => m.userData.route.kind === 'ribbon');
  const pos = ribbon.geometry.attributes.position;
  const start = () => new Vector3().fromBufferAttribute(pos, 0);
  const before = start(), version = pos.version;
  wires.update();
  assert.equal(pos.version, version); // no allocation or upload for a static pose
  wires.show({visible:false});
  assert.ok(wires.meshes.every(m => !m.visible));
  links.head_link.rotation.z = 0.4;
  wires.update();
  wires.show({kind:'ribbon'});
  wires.update();
  assert.ok(start().distanceTo(before) > 0.001);
  assert.equal(pos.version, version + 1);
});

test('both soles meet the floor at the simulated stance and match the support rectangle', () => {
  for (const side of ['left', 'right']) {
    const pad = model.parts.find(p => p.name === side + '_foot_sole');
    const geometry = partGeometry(pad, buffer);
    geometry.computeBoundingBox();
    const {min, max} = geometry.boundingBox;
    const bottom = new Vector3((min.x + max.x) / 2, (min.y + max.y) / 2, min.z);
    assert.ok(bottom.distanceTo(new Vector3(...model.sole)) < 1e-6);
    assert.ok(Math.abs(max.x - min.x - model.foot[0]) < 1e-6);
    assert.ok(Math.abs(max.y - min.y - model.foot[1]) < 1e-6);

    // Walk back along the actual chain, including the pitch-to-roll offset.
    let link = pad.link;
    while (link !== model.root) {
      const joint = model.joints.find(j => j.child === link);
      const degrees = model.stance[joint.name.slice(side.length + 1)] ?? 0;
      bottom.applyAxisAngle(new Vector3(...joint.axis), degrees * Math.PI / 180);
      bottom.add(new Vector3(...joint.xyz));
      link = joint.parent;
    }
    // robot.yaml stores the stance height to the nearest millimetre.
    assert.ok(Math.abs(model.pelvis_height + bottom.z) < 0.0005);
  }
});

test('the shoulder envelope holds both endpoints and interpolates between them', () => {
  const curve = model.coupled.find(c => c.joint === '{side}_shoulder_roll').min;
  for (const [pitch, roll] of [[-60, -2], [-15, -2], [-12.5, 1], [0, 4], [45, -8.5], [150, -15], [180, -15]]) {
    assert.equal(coupledMinimum(curve, pitch), roll);
  }
});

test('the viewer names the bought components and distinguishes the servo models', () => {
  const boxes = model.parts.filter(p => p.kind === 'box');
  assert.ok(boxes.every(p => p.name && p.name !== 'box' && p.mass > 0 && p.cat !== 'print'));
  assert.equal(new Set(boxes.filter(p => p.cat === 'electronics').map(p => p.name)).size, 4);
  const motors = model.parts.filter(p => p.cat === 'actuator');
  assert.equal(motors.length, 27);
  assert.equal(new Set(motors.map(p => codeColour(p).getHex())).size, 2);
});

test('rear hardware has two open upright eyes with shanks and captive nuts', () => {
  const bolts = model.parts.filter(p => p.cat === 'hardware' && p.component === 'eye_bolts');
  assert.deepEqual(bolts.map(p => p.xyz[1]).sort((a, b) => a - b), [-0.044, 0.044]);
  for (const p of bolts) {
    assert.equal(p.kind, 'mesh');
    assert.equal(p.link, 'torso_link');
    assert.equal(p.mass, 0.0215);
    const bolt = new Mesh(partGeometry(p, buffer), partMaterial(p));
    bolt.position.set(...p.xyz);
    bolt.updateMatrixWorld(true);
    assert.ok(bolt.material.metalness > 0);
    // Probe across the y axis at the CAD locations in the torso frame (mm).
    const hit = (x, z) => {
      const from = new Vector3(x / 1000, p.xyz[1] - 0.02, z / 1000);
      return new Raycaster(from, new Vector3(0, 1, 0), 0, 0.04).intersectObject(bolt).length > 0;
    };
    assert.ok(!hit(-68, 151));
    assert.ok(hit(-68, 160.5) && hit(-68, 141.5));
    assert.ok(hit(-49, 151) && hit(-37, 155));
  }
});

test('the torso is mounted before the computer, regulator and battery', () => {
  const join = assembly.findIndex(step => step.anim.torsoJoin);
  const appears = component => {
    const part = model.parts.find(p => p.component === component);
    return assembly.findIndex(step => step.show.includes(part.module));
  };
  assert.ok(join > 0);
  assert.equal(appears('imu'), 0);
  for (const component of ['power_board_and_bus_adapters', 'emergency_stop']) {
    assert.equal(appears(component), join - 1);
  }
  assert.ok(appears('compute') > join);
  assert.equal(appears('boost_regulator'), appears('compute'));
  assert.ok(appears('battery') > appears('compute'));
  assert.deepEqual(new Set(assembly.at(-1).show), new Set(model.parts.map(p => p.module)));
});

test('the shell colours share one mass and the retired guards stay absent', () => {
  const covers = model.parts.filter(p => p.cat === 'cover');
  assert.equal(new Set(covers.map(p => p.name)).size, covers.length);
  const trim = covers.filter(p => p.whiteFaces);
  assert.deepEqual(trim.map(p => p.name).sort(), [
    'head_face_panel', 'left_shoulder_cover', 'right_shoulder_cover', 'torso_cover_front',
  ]);
  for (const p of trim) {
    const colours = partGeometry(p, buffer).getAttribute('color');
    assert.ok(colours.getX(0) > colours.getX(p.whiteFaces * 3));
  }
  assert.ok(!model.parts.some(p => /hip_pod|pelvis_cover/.test(p.name)));
});

test('SVGO still resolves nested selectors with the patched CSS parser', async () => {
  const { optimize } = await import('svgo');
  const svg = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 4 2">
    <style>g > .dot:nth-child(1){fill:red} g [data-name="two"]{fill:blue}</style>
    <g><circle class="dot" cx="1" cy="1" r="1"/><circle data-name="two" cx="3" cy="1" r="1"/></g>
  </svg>`;
  const result = optimize(svg, {plugins: ['inlineStyles']}).data;
  assert.match(result, /<circle[^>]*fill:red/);
  assert.match(result, /<circle[^>]*fill:blue/);
});
