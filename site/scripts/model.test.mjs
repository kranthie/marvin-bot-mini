// Run after python site/scripts/build_model.py, using the actual web payload.
import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { Vector3 } from 'three';
import { assembly, coupledMinimum } from '../src/model/design.js';
import { codeColour, decodeBin, partGeometry } from '../src/scripts/marvin-render.js';

const payload = readFileSync(new URL('../public/guide/model/marvin_model.js', import.meta.url), 'utf8');
const model = JSON.parse(payload.split('window.MARVIN_MODEL=')[1].trim().slice(0, -1));
const buffer = decodeBin(model);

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
  const bolts = boxes.filter(p => p.cat === 'hardware' && p.component === 'eye_bolts');
  assert.equal(bolts.length, 2);
  assert.equal(new Set(boxes.filter(p => p.cat === 'electronics').map(p => p.name)).size, 4);
  const motors = model.parts.filter(p => p.cat === 'actuator');
  assert.equal(motors.length, 27);
  assert.equal(new Set(motors.map(p => codeColour(p).getHex())).size, 2);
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
