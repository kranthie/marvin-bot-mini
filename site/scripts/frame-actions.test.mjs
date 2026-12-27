// Exercise the hardware table, per-instruction cameras, mesh selectors and
// zero-pose cable routes together, using the actual guide payload.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { assemblyReview } from '../src/components/assembly-review.js';
import { frameSteps } from '../src/assembly/frame.js';
import { frameActions } from '../src/assembly/frame-actions.js';
import { sceneParts } from '../src/assembly/scene-parts.js';

const read = path => readFileSync(new URL(path, import.meta.url),'utf8');
const model = read('../public/guide/model/assembly.js').split('window.MARVIN_ASSEMBLY=')[1];
const {parts,routes} = JSON.parse(model.trim().slice(0,-1));
const steps = frameSteps(assemblyReview(read('../../docs/assembly.md')));
const actions = steps.flatMap(frameActions);
const views = new Map(actions.map(({id,scene})=>[id.slice(6),{
  scene,
  shown:sceneParts(parts,scene).filter(m=>m.shown).map(m=>m.p),
  leads:routes.filter(r=>scene.routes?.test(r.name)),
}]));

function expectParts(id, pattern, count) {
  const matches = views.get(id).shown.filter(p=>pattern.test(p.label));
  assert.equal(matches.length,count,id+' '+pattern);
  return matches;
}

test('every frame instruction has a distinct, renderable CAD view and a visible focal point',()=>{
  assert.equal(steps.length,18);
  assert.equal(views.size,actions.length);
  for (const step of steps) {
    const sequence = frameActions(step);
    assert.deepEqual(sequence.map(a=>a.text),step.actions);
    assert.equal(new Set(sequence.map(a=>a.title)).size,sequence.length);
    assert.throws(()=>frameActions({...step,actions:step.actions.slice(1)}),/Missing view/);
    for (const {id,title,hardware,scene} of sequence) {
      assert.ok(title.trim() && hardware===step.hardware,id);
      assert.equal(scene.id,step.id);
      assert.equal(scene.phase,'frame');
      assert.ok(!scene.reverse && !scene.single,id);
      assert.ok(scene.eye.length===3 && scene.eye.every(Number.isFinite) && Math.hypot(...scene.eye)>0,id);
      assert.ok(scene.start===0 || scene.start===1,id);
      assert.ok(scene.focus.length && scene.active.length,id);
      const {shown,leads} = views.get(id.slice(6));
      assert.ok(shown.every(p=>p.stage>0),id);
      assert.deepEqual(new Set(shown.map(p=>p.group)),new Set(scene.visible),id);
      for (const group of [...scene.active,...scene.focus]) {
        assert.ok(shown.some(p=>p.group===group && p.role!=='screw'),id+' '+group);
      }
      if (scene.omit) {
        assert.ok(parts.some(p=>scene.visible.includes(p.group) && scene.omit.test(p.label)),id);
        assert.ok(shown.every(p=>!scene.omit.test(p.label)),id);
      }
      if (scene.routes) assert.ok(leads.length>0,id+' empty route filter');
      if (scene.showRoutes) assert.ok(leads.length && scene.start===0,id+' wires require a seated view');
    }
  }
});

test('cable endpoints use the guide’s world coordinates and stay on their own servo',()=>{
  const servos = parts.filter(p=>p.stage && p.role==='servo');
  const targets = new Map(servos.map(p=>[p.label.split(' · ')[0].toLowerCase(),p]));
  const inside = (pt,p)=>pt.every((n,i)=>n>=p.lo[i]-1e-6 && n<=p.lo[i]+p.span[i]+1e-6);
  const linked = new Set();
  for (const {name,points,kind} of routes) {
    assert.ok(points.length>1 && points.every(p=>p.length===3 && p.every(Number.isFinite)),name);
    assert.ok(points.some(p=>p.some((x,i)=>x!==points[0][i])),name);
    if (kind!=='servo') continue;
    const [from,to] = name.toLowerCase().split(' → ');
    assert.ok(targets.has(to) && inside(points.at(-1),targets.get(to)),name);
    if (targets.has(from)) assert.ok(inside(points[0],targets.get(from)),name);
    linked.add(to);
  }
  assert.equal(linked.size,27);
  assert.deepEqual(views.get('1-1').leads.map(r=>r.name),['IMU cable']);
  for (const id of ['14-2','15-2','18-2']) {
    assert.ok(views.get(id).scene.showRoutes);
    assert.deepEqual(views.get(id).leads.map(r=>r.kind),['ribbon']);
  }
  const [camera] = expectParts('15-2',/^Camera envelope$/,1);
  assert.ok(inside(views.get('15-2').leads[0].points[0],camera));
});

test('pelvis, hip and knee access views expose the parts called out by the text',()=>{
  expectParts('1-1',/^IMU$/,1);
  expectParts('1-1',/waist yaw/i,0);
  expectParts('1-2',/^M2 .*Waist yaw$/,4);
  expectParts('1-2',/^M2 .*hip roll$/,16);
  expectParts('2-2',/hip pitch/i,0);
  expectParts('2-2',/hip roll bracket$/,2);
  expectParts('3-1',/^M3 .*hip yaw$/,8);
  expectParts('3-2',/^M3 .*hip pitch$/,16);
  expectParts('4-1',/^M2 .*knee$/,16);
  expectParts('4-2',/ knee · STS/,2);
  expectParts('5-1',/ shin$/,2);
  expectParts('5-1',/ knee · STS/,0);
  expectParts('5-2',/ knee · STS/,2);
  expectParts('6-1',/ ankle roll · STS/,2);
  expectParts('6-2',/ ankle pitch · STS/,2);
});

test('foot access uses the rear follower holes with the shin absent',()=>{
  expectParts('7-1',/foot sole$/,2);
  const front = expectParts('7-1',/^M3 × 8 .*drive horn.*ankle roll$/,8);
  const rear = expectParts('7-1',/^M3 × 6 .*follower horn.*ankle roll$/,8);
  assert.ok(Math.min(...front.map(p=>p.lo[0])) > Math.max(...rear.map(p=>p.lo[0])));
  assert.ok(views.get('7-2').scene.eye[2]>0);
  expectParts('7-2',/ shin$|ankle pitch|foot sole/i,0);
  assert.equal(views.get('7-2').leads.length,0);
  expectParts('7-2',/ ankle roll · STS/,2);
  expectParts('7-2',/^M3 × 6 .*follower horn.*ankle roll$/,8);
});

test('torso, shoulder and hand actions preserve access conditions and both mirrored arms',()=>{
  expectParts('8-1',/ shoulder pitch · STS/,2);
  expectParts('8-1',/^Neck yaw · STS/,1);
  expectParts('8-2',/^bus adapter/,3);
  expectParts('8-2',/^power board$/,1);
  expectParts('8-3',/^M3 × 12 .*Waist yaw$/,4);
  expectParts('8-4',/^Jetson envelope$|^battery pack$/,2);
  expectParts('8-4',/^hook-and-loop strap/,2);
  for (const id of ['9-1','9-2']) {
    expectParts(id,/shoulder roll/i,0);
    expectParts(id,/ shoulder bracket$/,2);
    expectParts(id,/^M3 × 6 .*shoulder pitch$/,8);
    assert.equal(views.get(id).leads.length,0);
  }
  expectParts('10-1',/shoulder roll/i,0);
  assert.equal(views.get('10-1').leads.length,0);
  expectParts('10-1',/ shoulder yoke$/,2);
  expectParts('10-1',/ upper arm$/,2);
  expectParts('10-1',/ shoulder yaw · STS/,2);
  expectParts('10-1',/^M3 × 8 .*shoulder yaw$/,8);
  assert.ok(views.get('10-2').scene.showRoutes);
  assert.deepEqual(new Set(views.get('10-2').leads.map(r=>r.name)),new Set([
    'Left shoulder roll → left shoulder yaw','Right shoulder roll → right shoulder yaw',
  ]));
  expectParts('10-2',/ shoulder (?:roll|yaw) · STS/,4);
  expectParts('11-1',/ elbow · STS/,2);
  expectParts('11-2',/elbow/i,0);
  expectParts('11-2',/^M2 .*shoulder yaw$/,16);
  expectParts('12-1',/^(Left|Right) (palm|forearm)$/,4);
  expectParts('12-1',/ elbow · STS/,0);
  expectParts('12-2',/^M3 × 6 .*drive horn.*elbow$/,8);
  expectParts('12-2',/^M3 × 8 .*follower horn.*elbow$/,8);
  expectParts('13-1',/gripper|jaw/i,0);
  expectParts('13-1',/^M3 × 6 .*wrist yaw$/,8);
  expectParts('13-2',/^TPU finger pad/,4);
});

test('neck, covers and head retain the reference openings and hardware',()=>{
  expectParts('14-1',/^M3 .*Neck yaw$/,4);
  expectParts('14-1',/^Head frame$/,0);
  expectParts('14-2',/^M3 .*Neck pitch$/,8);
  expectParts('15-1',/^Neck pitch · STS|^Camera envelope$/,2);
  expectParts('16-1',/^(Left|Right) (toe|heel) cover$/,4);
  expectParts('16-1',/^(Left|Right) (hip|pelvis).*cover/i,0);
  expectParts('16-2',/^(Left|Right) (hand|forearm) cover$/,4);
  expectParts('17-1',/^Torso (cover|belly) (front|back)$/,4);
  expectParts('17-2',/^M6 eye bolt|^M6 hex nut/,4);
  expectParts('18-1',/^Head face panel$|^Head ear pod/,3);
  expectParts('18-2',/^Camera envelope$/,1);
});
