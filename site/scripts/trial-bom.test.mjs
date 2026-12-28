import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { trials } from '../src/assembly/trials.js';
import { trialActions } from '../src/assembly/trial-actions.js';
import { trialBom, trialPhaseBom, trialPrints } from '../src/assembly/trial-bom.js';

const payload = readFileSync(new URL('../public/guide/model/assembly.js', import.meta.url), 'utf8');
const parts = JSON.parse(payload.split('window.MARVIN_ASSEMBLY=')[1].trim().slice(0,-1))
  .parts.filter(p=>p.stage===0);
const byId = id => trials.find(s=>s.id===id);
const stock = rows => rows.find(row=>row.id==='buy/hardware')?.use;
const hardware = id => stock(trialBom(byId(id)));
const count = (rows,model) => rows.find(row=>row.id==='buy/'+model)?.qty ?? 0;
const isPrint = p => p.role==='print' || p.role==='seat';

test('every trial step accounts for the active parts, including later removal actions',()=>{
  assert.equal(trials.length,38);
  for (const step of trials) {
    const {id} = step;
    const rows = trialBom(step);
    const prints = trialPrints(step);
    assert.ok(rows.length && prints.length,id);
    assert.equal(new Set(prints).size,prints.length,id);
    assert.equal(new Set(rows.map(row=>row.id)).size,rows.length,id);
    for (const row of rows) {
      assert.ok(row.use.trim(),id);
      assert.match(row.id,/^buy\/(hardware|filament-pa-cf|sts3250|sts3215)$/,id);
      if (!row.id.startsWith('buy/sts')) assert.equal(row.qty,null,id);
    }
    const groups = new Set(trialActions(step).flatMap(a=>a.scene.active));
    const active = parts.filter(p=>groups.has(p.group));
    assert.ok(prints.length>=active.filter(isPrint).length,id);
    for (const p of active.filter(isPrint)) {
      const name = {thigh:'left_thigh',shin:'left_shin',cheek:'left_ankle_pitch_cheek',torso:'torso'}[p.group]
        ?? (p.role==='seat' ? 'seat_' : '')+p.label.split(' · ')[1].replaceAll(' ','_');
      assert.ok(prints.includes(name),id+' '+name);
    }
    for (const model of ['sts3250','sts3215']) {
      const motors = active.filter(p=>p.role==='servo' && p.label.toLowerCase().includes(model));
      assert.ok(count(rows,model)>=motors.length,id);
    }
    for (const p of active.filter(p=>p.role==='screw')) {
      const size = id.startsWith('neck-') ? 'neck screws' : p.label.split(' · ')[1];
      assert.ok(stock(rows)?.includes(size),id+' '+size);
    }
  }
});

test('phase totals match the unique CAD meshes, independent of removal and refit',()=>{
  for (const phase of ['knee','torso']) {
    const steps = trials.filter(s=>s.phase===phase);
    const groups = new Set(steps.flatMap(s=>s.visible));
    const inventory = parts.filter(p=>groups.has(p.group));
    const rows = trialPhaseBom(phase);
    const prints = new Set(steps.flatMap(trialPrints));
    assert.equal(prints.size,inventory.filter(isPrint).length);
    for (const model of ['sts3250','sts3215']) {
      const servos = inventory.filter(p=>p.role==='servo' && p.label.toLowerCase().includes(model));
      assert.equal(count(rows,model),servos.length);
    }
    const screws = inventory.filter(p=>p.role==='screw');
    assert.equal(screws.length,phase==='knee'?28:20);
    assert.equal(rows.filter(r=>r.id==='buy/hardware').length,1);
    assert.equal(rows.find(r=>r.id==='buy/hardware').qty,null);
    assert.match(rows.find(r=>r.id==='buy/filament-pa-cf').use,/PAHT-CF/);
  }
  assert.match(stock(trialPhaseBom('knee')),/20 M2 × 5.*8 M3 × 8/);
  assert.match(stock(trialPhaseBom('torso')),/20 case positions.*16 M2 × 5.*4 matching neck/);
});

test('the first plate, second plate and teardown use separate screw inventories',()=>{
  assert.deepEqual(trialPrints(byId('knee-overview')),byId('knee-plate-1').prints);
  assert.deepEqual(trialPrints(byId('knee-plate-2')),byId('knee-plate-2').prints);
  assert.equal(count(trialBom(byId('knee-overview')),'sts3250'),2);
  assert.equal(count(trialBom(byId('knee-plate-2')),'sts3250'),1);
  assert.match(hardware('knee-overview'),/12 M2 × 5/);
  assert.match(hardware('knee-drive'),/4 M2 × 5.*reuse all 12/);
  assert.match(hardware('knee-plate-2'),/8 M2 × 5.*8 M3 × 8/);
  assert.match(hardware('cheek-removal'),/8 M3 × 8.*4 M2 × 5/);
  assert.match(hardware('shin-removal'),/16 M2 × 5.*20 M2 × 5.*8 M3 × 8/);
});

test('torso steps identify the correct joint, already fitted screws and case thread exception',()=>{
  for (const step of trials.filter(s=>s.phase==='torso' && s.id!=='torso-overview')) {
    const joint = step.id.split('-')[0];
    const neck = joint==='neck';
    assert.equal(count(trialBom(step),neck?'sts3215':'sts3250'),1);
    assert.ok(trialPrints(step).every(p=>p==='torso' || p.includes(joint+'_')),step.id);
    if (step.id.endsWith('-entry')) assert.match(hardware(step.id),/already fitted/);
    if (step.reverse) assert.match(hardware(step.id),neck?/Recover 4 neck screws/:/Recover 8 M2 × 5/);
  }
  assert.match(hardware('neck-bench'),/PA2.0 self-tappers/);
  assert.deepEqual(trialBom(byId('torso-overview')),trialPhaseBom('torso'));
});
