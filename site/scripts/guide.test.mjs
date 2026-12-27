import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { decodeBin, partGeometry } from '../src/scripts/marvin-render.js';
import { trials } from '../src/assembly/trials.js';
import { assemblyReview } from '../src/components/assembly-review.js';
import { frameSteps } from '../src/assembly/frame.js';
import { atPosition, driverMount, pathFor } from '../src/assembly/paths.js';
import { blankLog, readLog } from '../src/assembly/log.js';

const read = path => readFileSync(new URL(path,import.meta.url),'utf8');
const steps = [...trials,...frameSteps(assemblyReview(read('../../docs/assembly.md')))];
const data = JSON.parse(read('../public/guide/model/assembly.js').split('window.MARVIN_ASSEMBLY=')[1].trim().slice(0,-1));

test('every component decodes to its CAD bounds and all 56 steps have distinct IDs', () => {
  assert.equal(new Set(steps.map(s=>s.id)).size,56);
  const binary = decodeBin(data);
  for (const part of data.parts) {
    const geometry = partGeometry(part,binary);
    geometry.computeBoundingBox();
    const {min,max} = geometry.boundingBox;
    for (const [i,axis] of ['x','y','z'].entries()) {
      assert.ok(Math.abs(min[axis] - part.lo[i]) < 1e-6, part.label);
      assert.ok(Math.abs(max[axis] - part.lo[i] - part.span[i]) < 1e-6, part.label);
    }
    geometry.dispose();
  }
});

test('non-moving groups stay seated, including the thigh while the shin slides', () => {
  for (const step of steps) {
    for (const part of data.parts.filter(p=>step.visible.includes(p.group))) {
      const path = pathFor(step,part);
      assert.deepEqual(atPosition(path,1),[0,0,0]);
      if (!step.active.includes(part.group)) assert.deepEqual(atPosition(path,0.25),[0,0,0]);
    }
  }
  const step = steps.find(s=>s.id==='shin-entry');
  for (const p of data.parts.filter(p=>step.active.includes(p.group))) {
    assert.deepEqual(atPosition(pathFor(step,p),.5),[0,-42,0]);
  }
});

test('both compact driver approaches per joint follow the head through all three straight strokes', () => {
  for (const id of ['left-inside','right-inside','neck-inside']) {
    const step = steps.find(s=>s.id===id);
    const screws = data.parts.filter(p=>step.active.includes(p.group));
    assert.equal(screws.length,2);
    for (const screw of screws) {
      const path = pathFor(step,screw);
      assert.equal(path.length,4);
      for (let i=0;i<3;i++) {
        assert.deepEqual(atPosition(path,i/3),path[i]);
        assert.equal(path[i].filter((v,k)=>v!==path[i+1][k]).length,1);
      }
      const {head,direction} = driverMount(screw,path);
      assert.deepEqual(direction,screw.offset.map(v=>Math.sign(v) || 0));
      const axis = direction.findIndex(Boolean);
      assert.equal(screw.span[axis],Math.max(...screw.span));
      assert.equal(head[axis],screw.lo[axis]+(direction[axis]>0 ? screw.span[axis] : 0));
    }
  }
});

test('the step log round-trips without default passes or accepting corrupt records',()=>{
  const log = blankLog(steps);
  assert.equal(Object.values(log.entries).some(e=>e.marks.some(Boolean)),false);
  log.last = 'knee-case';
  const current = log.entries[log.last];
  current.note = 'right side · 0.2 mm';
  current.marks[0] = true;
  const copy = readLog(JSON.stringify(log),steps);
  assert.deepEqual(copy,log);
  for (const bad of [null, {},{...log,last:'missing'},{...log,format:'BOM'}]) {
    assert.throws(()=>readLog(JSON.stringify(bad),steps));
  }
  current.marks[0]='checked';
  assert.throws(()=>readLog(JSON.stringify(log),steps));
  current.marks.pop();
  assert.throws(()=>readLog(JSON.stringify(log),steps));
  assert.equal(copy.entries[log.last].marks[0],true);
});
