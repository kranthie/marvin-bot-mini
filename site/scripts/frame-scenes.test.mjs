// Run after python site/scripts/build_guide.py to check the actual guide payload.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { frameSteps } from '../src/assembly/frame.js';
import { assemblyReview } from '../src/components/assembly-review.js';

const read = path => readFileSync(new URL(path, import.meta.url), 'utf8');
const rows = assemblyReview(read('../../docs/assembly.md'));
const steps = frameSteps(rows);
const payload = read('../public/guide/model/assembly.js').split('window.MARVIN_ASSEMBLY=')[1];
const parts = JSON.parse(payload.trim().slice(0, -1)).parts.filter(part => part.stage > 0);

test('each hardware drawing adds its own meshes to the cumulative review', () => {
  assert.equal(steps.length, 18);
  const seen = new Set();
  for (const [index, step] of steps.entries()) {
    const stage = index + 1;
    const groups = new Set(parts.filter(p => p.stage === stage).map(p => p.group));
    assert.equal(step.id, 'frame-' + stage);
    assert.equal(step.phase, 'frame');
    assert.equal(step.title, rows[index].name);
    assert.equal(step.hardware, rows[index].hardware);
    assert.match(step.ref, /^\.\.\/(assembly|readiness|fit-kit)\//);
    assert.ok(step.actions.length >= 2 && step.actions.length <= 4);
    assert.ok(step.checks.length >= 1 && step.checks.length <= 3);
    assert.ok(Math.hypot(...step.eye) > 0);
    assert.equal(step.start, 0);
    assert.ok(groups.size > 0);
    assert.deepEqual(new Set(step.active), groups);
    assert.ok(step.focus.length && step.focus.every(group => groups.has(group)));
    for (const group of step.active) {
      assert.ok(!seen.has(group), group);
      seen.add(group);
    }
    assert.deepEqual(step.visible, [...seen]);
  }
  assert.deepEqual(seen, new Set(parts.map(p => p.group)));
  assert.throws(() => frameSteps(rows.slice(1)), /hardware drawings/);
  assert.throws(() => frameSteps(rows.toReversed()), /Missing frame drawing/);
});

test('the installed hardware matches the CAD sheet, including both case models and all horn screws', () => {
  const count = (role, pattern) => parts.filter(p => p.role === role && pattern.test(p.label)).length;
  assert.equal(count('servo', /STS3250/), 14);
  assert.equal(count('servo', /STS3215-C018/), 13);
  assert.equal(count('screw', /^M2 × 5 /), 192);
  assert.equal(count('screw', /^M3 × 6 /), 60);
  assert.equal(count('screw', /^M3 × 8 /), 104);
  assert.equal(count('screw', /^M3 × 12 /), 4);
  assert.equal(count('screw', /heat-set insert/), 32);
  assert.equal(count('screw', /screw \(shell\)/), 32);
  assert.equal(count('screw', /^M6 eye bolt/), 2);
  assert.equal(count('screw', /^M6 hex nut/), 2);
  assert.equal(count('print', /TPU finger pad/), 4);
  assert.equal(count('other', /^(Jetson|Camera) envelope$/), 2);
  for (const part of parts) {
    assert.ok(part.span.every(n => n > 0), part.label);
    assert.ok(part.offset.length === 3 && part.offset.every(Number.isFinite), part.label);
    if (part.role !== 'print') assert.ok(Math.hypot(...part.offset) > 0, part.label);
  }
});

test('both sides include separately selectable, correctly mirrored meshes at the same stage', () => {
  // Matching by bounds distinguishes repeated screws on the same horn. A
  // mirrored minimum starts at minus the left maximum along the lateral axis.
  for (const stage of [2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 13, 16]) {
    const side = name => parts.filter(p => p.group === `frame-${stage}-${name}`);
    const left = side('left');
    const right = side('right');
    assert.ok(left.length && left.length === right.length);
    for (const p of left) {
      const match = right.findIndex(r =>
        r.role === p.role && r.label === p.label.replaceAll('Left ', 'Right ') &&
        p.span.every((n, i) => Math.abs(n - r.span[i]) < 0.00005) &&
        p.lo.every((n, i) => Math.abs((i === 1 ? -n - p.span[i] : n) - r.lo[i]) < 0.00005)
      );
      assert.ok(match >= 0, p.label);
      right.splice(match, 1);
    }
  }
});
