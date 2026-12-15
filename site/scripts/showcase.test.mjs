import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { Vector3 } from 'three';
import { coupledMinimum } from '../src/model/design.js';
import { showcase, SHOWCASE_DURATION, SKILL_DURATION, SKILL_NAMES } from '../src/scripts/marvin-showcase.js';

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
      for (const name in stance) assert.ok(Math.abs(angles[name] - stance[name]) < 1e-9);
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
  assert.deepEqual([...labels], ['Wave', 'Walk', 'Squat', 'Clap', 'Look around', 'Arm raise', 'Wrist turn']);
  assert.deepEqual([...labels], SKILL_NAMES);
});

// Transform three points on each sole along the exported joint chain, undoing
// the camera's tracking to measure contact relative to the moving grid.
function soles({q, offset, travel = 0}) {
  const [x, y, z] = model.sole, [length, width] = model.foot;
  return ['left', 'right'].map(side => {
    return [[length / 2, 0], [-length / 2, -width / 2], [-length / 2, width / 2]].map(([dx, dy]) => {
      const p = new Vector3(x + dx, y + dy, z);
      let link = side + '_foot_link';
      while (link !== model.root) {
        const j = model.joints.find(j => j.child === link);
        p.applyAxisAngle(new Vector3(...j.axis), (q[j.name] ?? stance[j.name]) * rad);
        p.add(new Vector3(...j.xyz));
        link = j.parent;
      }
      p.x += travel;
      return p.add(new Vector3(...offset));
    });
  });
}
const initial = soles({q:stance, offset:[0, 0, 0]});

test('both feet stay planted for stationary gestures', () => {
  let lowest = 0;
  for (let i = 0; i < SHOWCASE_DURATION * fps; i++) {
    const pose = showcase(i / fps, model);
    if (pose.label === 'Walk') continue;
    if (pose.label === 'Squat') lowest = Math.min(lowest, pose.offset[2]);
    soles(pose).forEach((foot, side) => foot.forEach((p, k) => assert.ok(p.distanceTo(initial[side][k]) < 1e-7)));
  }
  assert.ok(lowest < -0.08, 'squat reaches at least 80 mm of pelvis travel');
});

test('walk alternates feet, with continuous floor contact and no sliding', () => {
  const start = SKILL_NAMES.indexOf('Walk') * SKILL_DURATION;
  const steps = [], peak = [0, 0];
  let previous = initial;
  for (let i = 0; i < SKILL_DURATION * fps; i++) {
    const current = soles(showcase(start + i / fps, model));
    let planted = 0;
    for (const [side, foot] of current.entries()) {
      const height = foot[0].z - initial[side][0].z;
      assert.ok(height >= -1e-8, 'sole below floor');
      peak[side] = Math.max(peak[side], height);
      for (const [k, p] of foot.entries()) {
        assert.ok(Math.abs(p.z - foot[0].z) < 1e-8, 'sole tilted');
        assert.ok(Math.abs(p.y - initial[side][k].y) < 1e-8, 'lateral slide');
      }
      if (height > 1e-8) continue;
      planted++;
      if (previous[side][0].z > initial[side][0].z + 1e-8) steps.push(side);
      else foot.forEach((p, k) => assert.ok(p.distanceTo(previous[side][k]) < 1e-8, 'planted foot slid'));
    }
    assert.ok(planted >= 1);
    previous = current;
  }
  assert.deepEqual(steps, [0, 1, 0, 1, 0, 1, 0]);
  assert.ok(peak.every(h => h > 0.025));
  previous.forEach((foot, side) => assert.ok(Math.abs(foot[0].x - initial[side][0].x - 0.4) < 1e-8));
});
