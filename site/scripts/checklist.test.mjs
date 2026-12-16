import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { merge, packed, phase, totals, unpack } from '../src/scripts/checklist-state.js';

const format = 'marvin-bot-mini.bom-checklist.v1';
const example = {
  'buy/sts3215': {ordered:true, inHand:false, note:'9 of 15'},
  'make/pelvis/reframe': {ordered:false, inHand:true, note:'trial'},
  'make/pelvis': {ordered:true, inHand:true, note:'earlier design'},
};

test('the local tracker and site use the same backup schema, including previous designs', () => {
  for (const file of ['bom/checklist.html', 'tools/bom/checklist.py']) {
    assert.ok(readFileSync(new URL('../../' + file, import.meta.url), 'utf8').includes(format));
  }
  const backup = {format, items:example};
  assert.deepEqual(JSON.parse(packed(unpack(JSON.stringify(backup)))), backup);
});

test('invalid backups cannot replace a valid progress record', () => {
  for (const items of [[], null, {bad:{}}, {'buy/x':{ordered:true}},
    {'make/x':{ordered:true, inHand:2, note:''}}, {'buy/x':{...example['buy/sts3215'], price:4}},
    {'__proto__/key':example['buy/sts3215']}]) {
    assert.throws(() => unpack(JSON.stringify({format, items})));
  }
  assert.throws(() => unpack(JSON.stringify({format:'other', items:example})));
});

test('checkboxes and backup merges preserve other fields and unlisted parts', () => {
  const next = merge(example, {'buy/sts3215':{inHand:true}, 'buy/imu':{ordered:true}});
  assert.deepEqual(next['buy/sts3215'], {ordered:true, inHand:true, note:'9 of 15'});
  assert.deepEqual(next['buy/imu'], {ordered:true, inHand:false, note:''});
  assert.equal(phase(next['buy/sts3215']), 'received');
  assert.equal(phase(example['buy/sts3215']), 'waiting');
  assert.deepEqual(merge(next, example), {...example, 'buy/imu':next['buy/imu']});
});

test('remaining costs include only unowned, unordered lines with their spares', () => {
  const rows = [{key:'buy/sts3250', lineUsd:645}, {key:'buy/sts3215', lineUsd:214.8495},
                {key:'buy/imu', lineUsd:29.5}];
  assert.deepEqual(totals(rows, merge(example, {'buy/imu':{inHand:true}})),
    {needed:1, waiting:1, received:1, cost:645});
  assert.deepEqual(totals([{key:'make/pelvis/reframe'}], example),
    {needed:0, waiting:0, received:1, cost:0});
});
