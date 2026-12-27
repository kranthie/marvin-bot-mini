import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { trials } from '../src/assembly/trials.js';
import { frameSteps } from '../src/assembly/frame.js';
import { assemblyReview } from '../src/components/assembly-review.js';
import { makePlan, actionGroups, passed, prerequisite, resumeTarget } from '../src/assembly/plan.js';
import { blankLog, readLog } from '../src/assembly/log.js';

const doc = readFileSync(new URL('../../docs/assembly.md',import.meta.url),'utf8');
const source = [...trials,...frameSteps(assemblyReview(doc))];
const plan = makePlan(source);
const steps = plan.flatMap(p=>p.steps);
const [knee,torso,frame] = plan;
const byId = id=>steps.find(s=>s.id===id);

test('each step and action occurs once in its phase map and jump menu',()=>{
  assert.deepEqual(steps.map(s=>s.id),source.map(s=>s.id));
  assert.deepEqual(plan.map(p=>p.steps.length),[18,20,18]);
  assert.deepEqual(plan.map(p=>p.steps.flatMap(s=>s.actions).length),[117,71,38]);
  for(const p of plan) {
    assert.deepEqual(p.groups.flatMap(g=>g.steps),p.steps);
    for(const [i,s] of p.steps.entries()) {
      assert.equal(s.number,i+1);
      assert.ok(p.groups[s.group].steps.includes(s));
      const shown=actionGroups(s).flatMap(({from,to})=>s.actions.slice(from,to+1));
      assert.deepEqual(shown,s.actions,s.id);
      assert.ok(s.summary.length && s.checks.length,s.id);
    }
  }
});

test('the plate list matches the split knee trial and shoulder counts are distinct',()=>{
  assert.deepEqual(knee.groups.map(g=>g.steps[0].id),['knee-overview','knee-plate-2','cheek-removal']);
  assert.deepEqual(knee.steps[0].prints,byId('knee-plate-1').prints);
  assert.deepEqual([...knee.steps[0].prints,...byId('knee-plate-2').prints],
    ['left_thigh','left_knee_plus','left_knee_minus','left_shin','left_ankle_pitch_cheek']);
  for(const side of ['left','right']){
    assert.match(byId(side+'-outward').hardware,/8 case screws per shoulder/);
    assert.ok(byId(side+'-inside').actions.every(a=>a.text.includes('32.9 mm')));
  }
});

test('a trial cannot jump a plate or unresolved problem, while the design remains browsable',()=>{
  const state=blankLog(steps);
  const {entries}=state;
  const gate=s=>prerequisite(steps,s,entries);
  const mark=s=>entries[s.id].marks.fill(true);
  state.last='knee-plate-2';
  assert.equal(resumeTarget(steps,steps,state),knee.steps[0]);
  assert.equal(gate(torso.steps[0]),knee.steps[0]);
  assert.equal(resumeTarget(steps,torso.steps,state),knee.steps[0]);
  assert.equal(gate(frame.steps.at(-1)),undefined);
  knee.groups[0].steps.forEach(mark);
  assert.equal(gate(byId(state.last)),undefined);
  assert.equal(resumeTarget(steps,steps,state),byId(state.last));
  entries['hip-yaw'].blocked='Cannot remove';
  assert.equal(passed(entries['hip-yaw']),false);
  assert.equal(gate(byId('knee-drive')),byId('hip-yaw'));
  assert.equal(resumeTarget(steps,steps,state),byId('hip-yaw'));
  entries['hip-yaw'].blocked='';
  knee.steps.forEach(mark);
  assert.equal(gate(torso.steps[0]),undefined);
  assert.equal(resumeTarget(steps,steps,state),torso.steps[0]);
});

test('a backup preserves the final refit action without passing any checks',()=>{
  const state=blankLog(steps);
  const s=byId('knee-drive');
  state.last=s.id;
  state.entries[s.id].action=s.actions.length-1;
  const data=readLog(JSON.stringify(state),steps);
  assert.equal(resumeTarget(steps,steps,data),s);
  assert.equal(s.actions[data.entries[s.id].action].id,'thigh-ready');
  const groups=actionGroups(s);
  assert.equal(groups.find(g=>g.from===9).title,'Remove rails');
  assert.equal(groups.find(g=>g.from===34).title,'Refit rail screws');
  assert.ok(!Object.values(data.entries).some(passed));
});
