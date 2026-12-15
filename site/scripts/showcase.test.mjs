import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { Vector3 } from 'three';
import { coupledMinimum } from '../src/model/design.js';
import { showcase, SHOWCASE_DURATION } from '../src/scripts/marvin-showcase.js';

const payload = readFileSync(new URL('../public/guide/model/marvin_model.js', import.meta.url), 'utf8');
const model = JSON.parse(payload.split('window.MARVIN_MODEL=')[1].trim().slice(0, -1));
const stance = Object.fromEntries(model.joints.map(({name}) =>
  [name, model.stance[name.replace(/^(left|right)_/, '')] ?? 0]));
const rad = Math.PI / 180;
const fps = 120;

test('home gestures stay in range and cycle continuously through stance', () => {
  const labels = new Set();
  const curve = model.coupled.find(c => c.joint === '{side}_shoulder_roll').min;
  let previous = stance;
  for (let i = 0; i <= SHOWCASE_DURATION * fps; i++) {
    const {label, q, offset} = showcase(i / fps, model);
    assert.ok(Object.keys(q).every(joint => Object.hasOwn(stance, joint)));
    const angles = {...stance, ...q};
    if (!labels.has(label) || i === SHOWCASE_DURATION * fps) {
      for (const name in stance) assert.equal(Math.abs(angles[name] - stance[name]), 0);
      assert.equal(Math.hypot(...offset), 0);
      labels.add(label);
    }
    for (const j of model.joints) {
      const a = angles[j.name];
      assert.ok(a * rad >= j.lower && a * rad <= j.upper, j.name);
      assert.ok(Math.abs(a - previous[j.name]) * rad * fps < j.velocity, j.name);
    }
    for (const side of ['left', 'right']) {
      const pitch = angles[side + '_shoulder_pitch'];
      assert.ok(angles[side + '_shoulder_roll'] >= coupledMinimum(curve, pitch));
    }
    previous = angles;
  }
  assert.deepEqual([...labels], ['Wave', 'Squat', 'Look around', 'Wrist turn']);
});

test('both soles stay fixed in position and orientation throughout the loop', () => {
  // Transform three points on each sole along the actual URDF joint chain.
  function feet({q, offset}) {
    const points = [];
    for (const side of ['left', 'right']) {
      const [x, y, z] = model.sole, [length, width] = model.foot;
      for (const [dx, dy] of [[length / 2, 0], [-length / 2, -width / 2], [-length / 2, width / 2]]) {
        const p = new Vector3(x + dx, y + dy, z);
        let link = side + '_foot_link';
        while (link !== model.root) {
          const j = model.joints.find(j => j.child === link);
          p.applyAxisAngle(new Vector3(...j.axis), (q[j.name] ?? stance[j.name]) * rad);
          p.add(new Vector3(...j.xyz));
          link = j.parent;
        }
        points.push(p.add(new Vector3(...offset)));
      }
    }
    return points;
  }
  const initial = feet({q: stance, offset: [0, 0, 0]});
  let lowest = 0;
  for (let i = 0; i < SHOWCASE_DURATION * fps; i++) {
    const pose = showcase(i / fps, model);
    lowest = Math.min(lowest, pose.offset[2]);
    feet(pose).forEach((p, k) => assert.ok(p.distanceTo(initial[k]) < 1e-7));
  }
  assert.ok(lowest < -0.08, 'squat reaches at least 80 mm of pelvis travel');
});
