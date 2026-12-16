import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import sharp from 'sharp';
import { assemblyReview } from '../src/components/assembly-review.js';
import { assembly } from '../src/model/design.js';
import { parseViewerLink } from '../src/model/viewer-state.js';

const source = readFileSync(new URL('../../docs/assembly.md', import.meta.url), 'utf8');
const steps = assemblyReview(source);

test('review steps match the numbered hardware rows and CAD render grid', async () => {
  const sheet = readFileSync(new URL('../../docs/media/assembly_steps.png', import.meta.url));
  const {width, height} = await sharp(sheet).metadata();
  assert.equal(width, 300 * 3);
  assert.equal(height, 334 * 6);
  assert.equal(steps.length, 3 * 6);
  assert.equal(steps[0].hardware, '20 × M2 × 5 pan head (cases)');
  assert.match(steps[7].hardware, /2 M6 eye bolts/);
  assert.equal(steps.at(-1).hardware, '3 × M2 × 6');
  assert.throws(() => assemblyReview(source.replace('| 2 | hip roll', '| 3 | hip roll')), /Missing hardware step 2/);
});

test('each drawing opens its matching 3D stage, including all four torso views', () => {
  const stages = steps.map(({ views }) => views.map(({ hash, title }) => {
    const target = parseViewerLink(hash, {views:{}, wireTypes:{}, skills:{}, stepCount:assembly.length});
    assert.equal(target.tab, 'assembly');
    assert.equal(assembly[target.step].t, title);
    return target.step + 1;
  }));
  assert.deepEqual(stages[7], [3, 4, 5, 6]);
  assert.deepEqual(stages.flat(), [1, 2, 2, 2, 2, 2, 2, 3, 4, 5, 6, 7, 7, 7, 7, 7, 7, 7, 8, 8, 8]);
});
