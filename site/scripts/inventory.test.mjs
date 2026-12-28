import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { catalog } from '../src/components/parts-catalog.js';
import { inventory } from '../src/assembly/inventory.js';
import { frameSteps } from '../src/assembly/frame.js';
import { trials } from '../src/assembly/trials.js';
import { assemblyReview } from '../src/components/assembly-review.js';

const read = path=>readFileSync(new URL(path,import.meta.url),'utf8');
const steps=[...trials,...frameSteps(assemblyReview(read('../../docs/assembly.md')))];
const manifest=JSON.parse(read('../public/guide/plates/manifest.json'));
const reframe=read('../../docs/reframe.md');
const data=inventory(catalog,manifest,steps,reframe);

test('each step and phase has a BOM and all trial prints resolve to one named plate',()=>{
  const {items,kits,plates}=data;
  assert.equal(Object.keys(kits).length,steps.length+3);
  assert.deepEqual(Object.keys(items),catalog.map(i=>i.key));
  assert.deepEqual(plates.map(p=>p.parts.length),[3,2,11]);
  assert.deepEqual(plates.map(p=>p.phase),['knee','knee','torso']);
  for (const s of steps) {
    const {prints,rows}=kits[s.id];
    assert.ok(rows.length>0,s.id);
    assert.equal(prints.length===0,s.phase==='frame',s.id);
    if(s.prints) assert.deepEqual(prints,s.prints);
    for(const part of prints){
      assert.equal(plates.filter(p=>p.phase===s.phase && p.labels[part]).length,1,part);
    }
  }
  for(const phase of ['knee','torso']) {
    const used=steps.filter(s=>s.phase===phase).flatMap(s=>kits[s.id].prints);
    assert.deepEqual(new Set(used), new Set(kits[phase].prints));
  }
});

test('frame phase aggregates the entire catalog without adding screw kits or doubling reused parts',()=>{
  const rows=data.kits.frame.rows;
  assert.equal(rows.length,catalog.length);
  for(const {id,qty} of rows) {
    if(qty!==null) assert.equal(qty,data.items[id].qty,id);
    assert.ok(!('lineUsd' in data.items[id]));
  }
  const hardware=rows.find(r=>r.id==='buy/hardware');
  assert.equal(hardware.qty,null);
  assert.match(hardware.use,/34 × M2 × 6/);
  assert.match(hardware.use,/32 × M2 × 3/);
  assert.equal(data.filament.trials,Math.round(manifest.reduce((sum,p)=>sum+p.solid_g,0)));
  assert.equal(data.filament.shortfall,data.filament.trials+data.filament.frame-data.filament.spool);
});

test('missing plates, labels and checklist IDs fail before publishing',()=>{
  const changed=structuredClone(manifest);
  delete changed[1].labels.left_shin;
  assert.throws(()=>inventory(catalog,changed,steps,reframe),/Invalid plate/);
  assert.throws(()=>inventory(catalog,manifest.slice(0,2),steps,reframe),/plate sequence/);
  assert.throws(()=>inventory(catalog.filter(i=>i.key!=='buy/sts3250'),manifest,steps,reframe),/BOM item/);
});
