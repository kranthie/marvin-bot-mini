// Inspect the same meshes the guide loads, including the fitted hardware.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { trials } from '../src/assembly/trials.js';
import { trialActions } from '../src/assembly/trial-actions.js';

const payload = readFileSync(new URL('../public/guide/model/assembly.js', import.meta.url), 'utf8');
const parts = JSON.parse(payload.split('window.MARVIN_ASSEMBLY=')[1].trim().slice(0, -1))
  .parts.filter(p => p.stage === 0);
const steps = Object.fromEntries(trials.map(step => [step.id, step]));
const vector = value => value.length === 3 && value.every(Number.isFinite);
const inView = id => parts.filter(p => steps[id].visible.includes(p.group));
const count = (id, role, pattern = /./) =>
  inView(id).filter(p => p.role === role && pattern.test(p.label)).length;

test('each trial has directions, reachable 3D parts, and an inspectable work area', () => {
  const groups = new Set(parts.map(p => p.group));
  assert.equal(Object.keys(steps).length, trials.length);
  assert.deepEqual(new Set(trials.flatMap(s => s.active)), groups);
  for (const step of trials) {
    const {id, eye, actions, checks, visible, active, focus = visible, moves = {}} = step;
    assert.match(id, /^[a-z][a-z0-9-]+$/);
    assert.match(step.ref, /^\.\.\/(assembly|readiness|fit-kit)\//);
    assert.ok(actions.length >= 2 && actions.length <= 4, id);
    assert.ok(checks.length >= 1 && checks.length <= 3, id);
    assert.ok([step.title, step.brief, step.hardware, ...actions, ...checks].every(s => s.trim()), id);
    assert.ok(vector(eye) && Math.hypot(...eye) > 0, id);
    assert.equal(new Set(visible).size, visible.length, id);
    assert.ok(visible.every(g => groups.has(g)), id);
    assert.ok(active.length && [...active, ...focus].every(g => visible.includes(g)), id);
    assert.ok(inView(id).some(p => focus.includes(p.group) && p.role !== 'screw'), id);
    assert.ok(Object.keys(moves).every(g => active.includes(g)), id);
    for (const part of inView(id).filter(p => active.includes(p.group))) {
      const path = moves[part.group] ?? part.offset;
      const points = Array.isArray(path[0]) ? path : [path];
      assert.ok(points.every(vector), id);
      if (!step.overview) assert.ok(Math.hypot(...points[0]) > 0, id);
    }
    assert.equal(step.start, step.reverse ? 0 : 1, id);
  }
});

test('the two print plates precede the open shin and the assembled trial shows all 28 screws', () => {
  const milestones = ['knee-plate-1', 'knee-case', 'knee-rails', 'knee-drive', 'knee-plate-2',
    'ankle-fixed', 'shin-entry', 'cheek-entry', 'ankle-drive', 'knee-follower', 'knee-horn',
    'cheek-removal', 'shin-removal', 'torso-overview', 'left-entry', 'right-entry', 'neck-entry'];
  assert.deepEqual(trials.map(s => s.id).filter(id => milestones.includes(id)), milestones);
  assert.equal(trials[0].id, 'knee-overview');
  assert.ok(trials[0].overview);
  assert.equal(count('knee-overview', 'print'), 3);
  assert.equal(count('knee-overview', 'servo', /STS3250/), 2);
  assert.equal(count('knee-overview', 'screw'), 0);
  assert.equal(count('knee-plate-1', 'print'), 3);
  assert.equal(count('knee-plate-2', 'print'), 2);
  assert.equal(count('knee-plate-2', 'servo', /STS3250/), 1);
  assert.match(steps['knee-overview'].hardware, /12 M2 × 5/);
  assert.match(steps['knee-plate-2'].hardware, /8 M2 × 5.*8 M3 × 8/);
  assert.equal(count('knee-drive', 'screw', /M2 × 5/), 12);
  assert.equal(count('ankle-fixed', 'screw', /M2 × 5/), 4);
  assert.equal(count('knee-horn', 'screw', /M2 × 5/), 20);
  assert.equal(count('knee-horn', 'screw', /M3 × 8/), 8);
  assert.ok(!steps['knee-case'].visible.includes('rails'));
  assert.ok(!steps['shin-entry'].visible.includes('cheek'));
  assert.deepEqual(steps['shin-entry'].active, ['shin', 'ankle', 'ankle_fixed']);
  assert.deepEqual(steps['cheek-entry'].visible, [...steps['shin-entry'].visible, 'cheek']);
  assert.equal(count('cheek-removal', 'screw'), 16);
});

test('rigid subassemblies enter along the intended axes and withdraw in reverse order', () => {
  assert.deepEqual(trials.filter(s => s.reverse).map(s => s.id),
    ['cheek-removal', 'shin-removal', 'neck-removal', 'right-removal', 'left-removal']);
  for (const [prefix, direction] of Object.entries({
    shin: [0, -1, 0], cheek: [0, 1, 0], left: [0, 1, 0], right: [0, -1, 0], neck: [0, 0, 1],
  })) {
    const entry = steps[prefix + '-entry'];
    const removal = steps[prefix + '-removal'];
    assert.deepEqual(removal.visible, entry.visible);
    assert.deepEqual(removal.active, entry.active);
    assert.deepEqual(removal.moves, entry.moves);
    const offset = entry.moves[entry.active[0]];
    assert.deepEqual(offset.map(Math.sign), direction);
    for (const group of entry.active) assert.deepEqual(entry.moves[group], offset);
  }
});

test('each detached torso servo carries its own pair of seats and screws through the opening', () => {
  assert.equal(count('torso-overview', 'print'), 5);
  assert.equal(count('torso-overview', 'seat'), 6);
  assert.equal(count('neck-inside', 'screw', /M2 × 5/), 20);
  assert.equal(count('neck-inside', 'servo', /STS3215/), 1);
  assert.equal(count('neck-inside', 'servo', /STS3250/), 2);
  let before = ['torso'];
  for (const prefix of ['left', 'right', 'neck']) {
    const unit = ['servo', 'seats', 'bench'].map(s => prefix + '_' + s);
    assert.deepEqual(steps[prefix + '-bench'].visible, unit);
    assert.equal(count(prefix + '-bench', 'seat'), 2);
    assert.equal(count(prefix + '-bench', 'screw'), 2);
    const entry = steps[prefix + '-entry'];
    assert.deepEqual(entry.active, unit);
    assert.deepEqual(entry.visible, [...before, ...unit]);
    before = [...entry.visible, prefix + '_inside'];
    assert.deepEqual(steps[prefix + '-inside'].visible, before);
    if (prefix !== 'neck') {
      before.push(prefix + '_rails', prefix + '_outward');
      assert.deepEqual(steps[prefix + '-outward'].visible, before);
    }
  }
  assert.ok(!parts.some(p => ['neck_rails', 'neck_outward'].includes(p.group)));
});

test('torso inner screws follow the compact tool route in cad/torso_fit.py', () => {
  for (const [prefix, route] of Object.entries({
    left: [[100, -16, 9], [0, -16, 9], [0, -16, 0]],
    right: [[100, 16, 9], [0, 16, 9], [0, 16, 0]],
    neck: [[-60, 0, -58], [0, 0, -58], [0, 0, -16]],
  })) {
    const group = prefix + '_inside';
    assert.deepEqual(steps[prefix + '-inside'].moves[group], route);
    const screws = parts.filter(p => p.group === group);
    assert.equal(screws.length, 2);
    for (const p of screws) assert.deepEqual(p.offset.map(n => n || 0), route.at(-1));
  }
});

const actionsFor = id => trialActions(steps[id]);
const moving = actions => actions.filter(a=>!a.scene.overview && !a.scene.still);
const partKey = ({sourceId,scene}) => sourceId + '/' + (scene.single?.index ?? 'unit');

test('each bench action has an identified part, directions and a compatible camera', () => {
  for (const step of trials) {
    const actions = trialActions(step);
    assert.ok(actions.length > 0,step.id);
    assert.equal(new Set(actions.map(a=>a.id)).size,actions.length,step.id);
    for (const {id,scene,title,text,hardware,sourceId} of actions) {
      assert.ok([id,title,text,hardware].every(v=>typeof v === 'string' && v.trim()),id);
      assert.ok(steps[sourceId] && scene.id === step.id && scene.phase === step.phase,id);
      assert.ok(vector(scene.eye) && scene.active.length,id);
      assert.ok([...(scene.focus ?? []),...scene.active].every(g=>scene.visible.includes(g)),id);
      if (!scene.still) assert.equal(scene.start,scene.reverse ? 0 : 1,id);
      if (scene.single) {
        const {index,count,group} = scene.single;
        assert.deepEqual(scene.active,[group],id);
        assert.equal(parts.filter(p=>p.group===group).length,count,id);
        assert.ok(Number.isInteger(index) && index>=0 && index<count,id);
      }
    }
  }
});

test('all thigh hardware is withdrawn and re-fitted before the second plate', () => {
  const throughFirstPlate = trials.slice(0,trials.indexOf(steps['knee-plate-2']));
  const actions = moving(throughFirstPlate.flatMap(trialActions));
  const first = actions.findIndex(a=>a.scene.reverse);
  const refit = actions.findIndex((a,i)=>i>first && !a.scene.reverse);
  assert.equal(first,16); // two cases, two rails and twelve screws
  const original = actions.slice(0,first).map(partKey);
  assert.deepEqual(actions.slice(first,refit).map(partKey),[...original].reverse());
  assert.deepEqual(actions.slice(refit).map(partKey),original);
  const separated = actionsFor('knee-drive').find(a=>a.id==='inspect-thigh').scene;
  assert.ok(separated.still && separated.start===1);
  assert.deepEqual(separated.visible,steps['knee-overview'].visible);
  const recovered = actionsFor('shin-removal').at(-1).scene;
  assert.ok(recovered.still && recovered.start===1);
  assert.equal(parts.filter(p=>recovered.visible.includes(p.group)).length,8);
});

test('every fitted part leaves in reverse order and no fastener vanishes before removal', () => {
  for (const phase of ['knee','torso']) {
    const actions = moving(trials.filter(s=>s.phase===phase).flatMap(trialActions));
    const stack = [];
    const handled = new Set();
    for (const action of actions) {
      const {single,reverse,visible} = action.scene;
      const key = partKey(action);
      if (reverse) assert.equal(stack.pop(),key,action.id);
      else {
        assert.ok(!stack.includes(key),action.id);
        stack.push(key);
      }
      if (!single) continue;
      const part = parts.filter(p=>p.group===single.group)[single.index];
      const location = single.group + '/' + single.index;
      handled.add(location);
      // Earlier members stay seated, later members are absent. Assemblies
      // parked away from the bench can disappear from the current view.
      for (const [i,p] of parts.filter(p=>p.group===single.group).entries()) {
        if (p===part) continue;
        assert.equal(stack.includes(action.sourceId + '/' + i),i<single.index,action.id);
      }
      assert.ok(visible.includes(part.group));
    }
    assert.deepEqual(stack,[]);
    // Unique fasteners, rails and seats. The thigh undergoes two complete cycles.
    assert.equal(handled.size,phase==='knee' ? 28+2 : 20+4+6);
  }
  const cheek = actionsFor('cheek-removal');
  assert.equal(cheek.length,13);
  assert.deepEqual(cheek.slice(0,12).map(a=>a.scene.single.group),[
    ...Array(4).fill('horn_drive'),...Array(4).fill('horn_follower'),...Array(4).fill('ankle_drive'),
  ]);
  assert.equal(cheek.at(-1).sourceId,'cheek-entry');
  for (const joint of ['left','right','neck']) {
    const removal = actionsFor(joint+'-removal');
    const inner = removal.filter(a=>a.sourceId===joint+'-inside');
    assert.deepEqual(inner.map(a=>a.scene.single.index),[1,0]);
    for (const a of inner) assert.deepEqual(a.scene.moves,steps[a.sourceId].moves);
    assert.deepEqual(removal.slice(-5).map(a=>a.sourceId),
      ['entry','bench','bench','seats','seats'].map(s=>joint+'-'+s));
  }
});
