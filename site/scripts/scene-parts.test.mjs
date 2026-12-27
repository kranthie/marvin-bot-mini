import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { partNames, sceneParts } from '../src/assembly/scene-parts.js';
import { assemblyReview } from '../src/components/assembly-review.js';
import { frameSteps } from '../src/assembly/frame.js';
import { frameActions } from '../src/assembly/frame-actions.js';
import { trials } from '../src/assembly/trials.js';
import { trialActions } from '../src/assembly/trial-actions.js';
import { atPosition } from '../src/assembly/paths.js';

const model = readFileSync(new URL('../public/guide/model/assembly.js',import.meta.url),'utf8');
const {parts} = JSON.parse(model.split('window.MARVIN_ASSEMBLY=')[1].trim().slice(0,-1));
const names = partNames(parts);
const actions = trials.flatMap(trialActions);
const rows = assemblyReview(readFileSync(new URL('../../docs/assembly.md',import.meta.url),'utf8'));

test('every action frames some visible geometry after access omissions',()=>{
  for (const {scene,title} of [...actions,...frameSteps(rows).flatMap(frameActions)]) {
    const rendered = sceneParts(parts,scene).filter(item=>item.shown);
    assert.ok(rendered.some(item=>item.active),title);
    assert.ok(rendered.some(item=>!scene.focus || scene.focus.includes(item.p.group)),title);
  }
});

test('inspection distinguishes all frame fasteners and keeps trial rail signs and locations',()=>{
  for (const stage of [false,true]) {
    const labels = parts.filter(p=>!!p.stage === stage).map(p=>names.get(p).label);
    assert.equal(new Set(labels).size,labels.length);
  }
  const tags = group=>parts.filter(p=>p.group===group).map(p=>names.get(p).tag);
  assert.deepEqual(tags('rails'),['+ Front rail','− Rear rail']);
  assert.deepEqual(tags('neck_seats'),['− Left seat','+ Right seat']);
  for (const side of ['left','right']) {
    assert.deepEqual(tags(side+'_rails'),['+ Rear rail','− Front rail']);
    assert.deepEqual(tags(side+'_seats'),['− Front seat','+ Rear seat']);
  }
});

test('single-piece actions move just their target and keep the full path for camera fitting',()=>{
  for (const {scene,title} of actions.filter(action=>action.scene.single)) {
    const {group,index,count} = scene.single;
    const all = sceneParts(parts,scene);
    const same = all.filter(item=>item.p.group===group);
    assert.equal(same.length,count,title);
    assert.equal(same.filter(item=>item.shown).length,index+1,title);
    assert.deepEqual(all.filter(item=>item.active),[same[index]],title);
    assert.ok(same.every(item=>item.framePath.length>=2),title);
    for (const item of all) if (!item.active) {
      assert.deepEqual(atPosition(item.path,.33),[0,0,0],title);
    }
    const selected = same[index];
    const layout = names.get(selected.p);
    if (selected.p.role==='screw') assert.ok(title.includes(layout.place),title + ' expected ' + layout.place);
    if (layout.sign) assert.ok(title.includes(layout.sign),title);
    if (group.endsWith('_inside')) {
      assert.deepEqual(all.filter(item=>item.path.length>2),[selected]);
      assert.equal(selected.path.length,4);
    }
  }
});

test('inspection actions hold their layout and omit filters apply to original CAD labels',()=>{
  for (const {scene} of actions.filter(action=>action.scene.still)) {
    const view = sceneParts(parts,scene);
    assert.ok(view.every(item=>item.path.length===1));
    assert.equal(view.some(item=>Math.hypot(...item.path[0])>0),!!scene.start);
  }
  const before = {visible:['frame-1'],active:['frame-1'],omit:/waist yaw/i};
  const frame = sceneParts(parts,before);
  assert.ok(frame.length>0);
  assert.ok(!frame.some(item=>before.omit.test(item.p.label)));
});
