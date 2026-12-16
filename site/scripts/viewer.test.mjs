import test from 'node:test';
import assert from 'node:assert/strict';
import { BufferAttribute, BufferGeometry } from 'three';
import { activeLayers, parseViewerLink, skillTime, updateSupportOutline } from '../src/model/viewer-state.js';
import { assembly } from '../src/model/design.js';
import { wireTypes } from '../src/scripts/marvin-wiring.js';

const parse = hash => parseViewerLink(hash, {
  views:{wiring:{}, bare:{}}, wireTypes, skills:{stair:{}, clap:{}}, stepCount:assembly.length,
});

test('model links select a view, assembly step or paused motion', () => {
  const layer = parse('#view=wiring&wire=power');
  assert.equal(layer.tab, 'layers');
  assert.equal(layer.wire, 'power');
  assert.equal(parse('#tab=assembly&step=3').step, 2);
  const motion = parse('#skill=stair&t=4.2&pause=1');
  assert.equal(motion.tab, 'skills');
  assert.equal(motion.skill, 'stair');
  assert.equal(motion.time, 4.2);
  assert.equal(motion.pause, true);
});

test('malformed fragments never select unknown tabs, steps, times or inherited properties', () => {
  assert.equal(parse('#tab=unknown').tab, null);
  assert.equal(parse('#skill=constructor').skill, null);
  assert.equal(parse('#view=toString&wire=__proto__').view, null);
  assert.equal(parse('#view=wiring&wire=constructor').wire, 'all');
  assert.equal(parse('#view=bare&t=2.5&pause=1').time, null);
  for (const value of ['NaN', '-2', 'Infinity', '4oops']) {
    assert.equal(parse('#tab=assembly&step=' + value).step, null);
    assert.equal(parse('#skill=clap&t=' + value).time, null);
  }
  assert.equal(parse('#tab=assembly&step=9999').step, null);
  assert.equal(parse('#skill=clap&pause=0').pause, false);
});

test('wiring-only and exploded layers do not hide other tools or stretch the IK chain', () => {
  const state = {tab:'layers', focus:['wiring'], xray:1, explode:0.9, show:{actuator:false, wiring:true}};
  for (const tab of ['skills', 'joints', 'assembly']) {
    const active = activeLayers({...state, tab});
    assert.equal(active.show, null);
    assert.equal(active.explode, 0);
    assert.equal(active.xray, 0);
    assert.deepEqual(active.focus, []);
  }
  assert.equal(activeLayers(state).show.actuator, false);
  assert.equal(activeLayers(state).explode, 0.9);
});

test('scrubbing to the final pose leaves it displayed until playback resumes', () => {
  assert.equal(skillTime(8, 0, 8), 8);
  assert.equal(skillTime(12, 0, 8), 8);
  assert.equal(skillTime(8, 0.25, 8), 0.25);
});

test('support outline draws every corner and drops stale contacts as the feet lift', () => {
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(new Float32Array(8 * 3), 3));
  for (const n of [4, 6, 8, 4, 0]) {
    const hull = Array.from({length:n}, (_, i) => [i, i % 2]);
    updateSupportOutline(geometry, hull, {x:2, h:0.05});
    assert.equal(geometry.drawRange.count, n);
    if (n > 0) {
      const pos = geometry.getAttribute('position');
      assert.equal(pos.getX(n - 1), n - 1);
      assert.ok(Math.abs(pos.getZ(n - 1) - 0.053) < 1e-7);
    }
  }
});
