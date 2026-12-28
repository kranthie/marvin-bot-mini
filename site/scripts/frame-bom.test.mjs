// Compare guide allocations with the public workbook, the CAD scene and the
// numbered hardware table. Run with npm test after generating assembly.js.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { frameBom, frameHardwareSummary, frameStock } from '../src/assembly/frame-bom.js';
import { frameSteps } from '../src/assembly/frame.js';
import { assemblyReview } from '../src/components/assembly-review.js';
import { catalog } from '../src/components/parts-catalog.js';

const read = path=>readFileSync(new URL(path,import.meta.url),'utf8');
const steps = frameSteps(assemblyReview(read('../../docs/assembly.md')));
const model = read('../public/guide/model/assembly.js').split('window.MARVIN_ASSEMBLY=')[1];
const {parts} = JSON.parse(model.trim().slice(0,-1));
const drawings = steps.map((step,i)=>({
  step, rows:frameBom(step), shown:parts.filter(p=>p.stage===i+1),
}));
const row = (rows,key)=>rows.find(r=>r.id==='buy/'+key);

test('frame allocation matches all purchase and print keys without spending spares twice',()=>{
  assert.equal(drawings.length,18);
  assert.throws(()=>frameBom({id:'frame-19'}),/Unknown assembly drawing/);
  for (const rows of [...drawings.map(d=>d.rows),frameStock]) {
    assert.equal(new Set(rows.map(r=>r.id)).size,rows.length);
    for (const r of rows) {
      assert.ok(r.qty===null || Number.isInteger(r.qty) && r.qty>0,r.id);
      assert.ok(r.use.trim(),r.id);
    }
  }
  const all = [...drawings.flatMap(d=>d.rows),...frameStock];
  assert.deepEqual(new Set(all.map(r=>r.id)),new Set(catalog.map(c=>c.key)));
  for (const {key,qty} of catalog) {
    const counts = all.filter(r=>r.id===key && r.qty!==null);
    if (counts.length)assert.equal(counts.reduce((n,r)=>n+r.qty,0),qty,key);
  }
  for (const key of ['battery','bms','jst-xh']) {
    assert.equal(row(drawings[7].rows,key).qty,1);
    assert.equal(row(frameStock,key).qty,1);
  }
  assert.equal(row(drawings[7].rows,'eye-bolts').qty,2);
  assert.equal(row(drawings[16].rows,'eye-bolts').qty,null);
  assert.equal(row(drawings[7].rows,'servo-adapter').qty,3);
});

test('each drawing matches its printed models, servo types and bus IDs',()=>{
  const robots = read('../../description/robot.yaml').split('\nservo_ids:\n')[1];
  const ids = Object.fromEntries([...robots.matchAll(/^  (\w+): (\d+)$/gm)].map(m=>[m[1],m[2]]));
  for (const {rows,shown,step} of drawings) {
    const prints = shown.filter(p=>['print','shell'].includes(p.role)).map(p=>
      p.label.startsWith('TPU finger pad') ? 'finger_pad' : p.label.toLowerCase().replaceAll(' ','_'));
    const listed = rows.filter(r=>r.id.startsWith('make/')).flatMap(r=>Array(r.qty).fill(r.id.split('/')[1]));
    assert.deepEqual(listed.sort(),prints.sort(),step.id);
    for (const model of ['STS3215','STS3250']) {
      const servos = shown.filter(p=>p.role==='servo' && p.label.includes(model));
      const entry = row(rows,model.toLowerCase());
      assert.equal(entry?.qty??0,servos.length,step.id);
      for (const servo of servos) {
        const name = servo.label.split(' · ')[0].toLowerCase().replaceAll(' ','_');
        assert.ok(ids[name] && entry.use.split(/\D+/).includes(ids[name]),name);
      }
    }
  }
});

const hardwareCounts = text=>Object.fromEntries([...text.matchAll(/(\d+) × (M\d(?:\.\d)? × \d+)/g)]
  .map(m=>[m[2],Number(m[1])]));

test('kit breakdown matches each assembly drawing and current Reframe insert totals',()=>{
  const total = {};
  for (const {step,rows,shown} of drawings) {
    const kit = row(rows,'hardware');
    assert.equal(kit.qty,null,step.id);
    const expected = hardwareCounts(step.hardware);
    const inserts = shown.filter(p=>p.label.includes('heat-set insert')).length;
    if (inserts)expected['M2 × 3']=inserts;
    assert.deepEqual(hardwareCounts(kit.use),expected,step.id);
    for (const [size,n] of Object.entries(expected))total[size]=(total[size]??0)+n;
  }
  assert.deepEqual(hardwareCounts(frameHardwareSummary),total);
  assert.equal(total['M2 × 5'],192);
  assert.equal(total['M2 × 6'],34);
  assert.equal(total['M2 × 3'],32);
  assert.match(row(drawings[7].rows,'hardware').use,/2 × 12\.7 × 200 mm straps/);
});
