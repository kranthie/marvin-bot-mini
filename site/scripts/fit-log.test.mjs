import assert from 'node:assert/strict';
import test from 'node:test';
import { createLog, logKey } from '../src/assembly/log.js';

const steps = [
  {id:'knee-drive', checks:['All 12 thigh screw positions are accessible.',
    'Both cases come out without flexing the print.'], actions:['Start','Remove']},
  {id:'next', checks:['No rocking'], actions:['Inspect']},
];

function browser() {
  const db = new Map();
  const environment = new EventTarget();
  environment.localStorage = {
    getItem: key=>db.get(key) ?? null,
    setItem: (key,value)=>db.set(key,value),
  };
  return {db, environment, notify() {
    environment.dispatchEvent(Object.assign(new Event('storage'),{key:logKey}));
  }};
}

test('legacy flags follow their original text and new checks always start unchecked',()=>{
  const {db,environment} = browser();
  const format = 'marvin-mini.assembly.v1';
  const json = JSON.stringify({format,last:'knee-drive',entries:{
    'knee-drive':{marks:[true,false],note:'Test right rail again'},
  }});
  db.set(format,json);
  const changed = [{...steps[0], checks:[...steps[0].checks.toReversed(),'Test again']}, steps[1]];
  const log = createLog(changed,environment);
  assert.equal(log.warning,'');
  assert.deepEqual(log.state.entries['knee-drive'].marks,[false,true,false]);
  assert.equal(log.state.entries['knee-drive'].note,'Test right rail again');
  assert.deepEqual(log.parseBackup(json),log.state);
  assert.equal(db.size,1); // Reading never overwrites the old file.
  log.edit('knee-drive',{blocked:'Rail rocks'});
  assert.equal(db.get(format),json);
  assert.equal(createLog(changed,environment).state.entries['knee-drive'].blocked,'Rail rocks');
});

test('only deliberate changes update the resume point and retrying preserves notes',()=>{
  const {db,environment} = browser();
  const log = createLog(steps,environment);
  assert.equal(log.state.last,'');
  assert.equal(db.size,0);
  log.edit('knee-drive',{marks:[true,false],note:'Loose screw',blocked:'Cannot withdraw case'});
  log.resume('knee-drive',1);
  const reopened = createLog(steps,environment);
  assert.equal(reopened.state.last,'knee-drive');
  assert.equal(reopened.state.entries['knee-drive'].action,1);
  reopened.edit('knee-drive',{blocked:'',marks:[true,true]});
  assert.equal(reopened.state.entries['knee-drive'].note,'Loose screw');
  assert.equal(reopened.state.entries['knee-drive'].blocked,'');
  assert.throws(()=>reopened.resume('knee-drive',2));
  assert.throws(()=>reopened.edit('next',{marks:['yes']}));
});

test('a stale tab merges separate notes and marks, and preserves both drafts of a text conflict',()=>{
  const {db,environment} = browser();
  const a = createLog(steps,environment);
  const b = createLog(steps,environment);
  a.edit('next',{note:'Keep this'});
  a.edit('knee-drive',{marks:[true,false],blocked:'One tab catches'});
  b.edit('knee-drive',{marks:[false,true],note:'First attempt'});
  assert.deepEqual(b.state.entries['knee-drive'].marks,[true,true]);
  assert.equal(b.state.entries.next.note,'Keep this');
  assert.equal(b.state.entries['knee-drive'].blocked,'One tab catches');
  const stored = db.get(logKey);
  a.edit('knee-drive',{note:'Concurrent attempt'});
  assert.match(a.warning,/another tab/i);
  assert.equal(db.get(logKey),stored);
  assert.equal(b.parseBackup(a.exportJSON()).entries['knee-drive'].note,'Concurrent attempt');
  assert.equal(createLog(steps,environment).state.entries['knee-drive'].note,'First attempt');
});

test('cross-tab refresh never writes progress or echoes a local change',()=>{
  const {environment,notify} = browser();
  const a = createLog(steps,environment);
  const b = createLog(steps,environment);
  const changes = [];
  const unsubscribe = a.onChange(state=>changes.push(state.last));
  a.resume('next',0);
  notify();
  assert.deepEqual(changes,[]);
  b.resume('knee-drive',1);
  notify();
  assert.deepEqual(changes,['knee-drive']);
  unsubscribe();
  b.resume('next',0);
  notify();
  assert.deepEqual(changes,['knee-drive']);
});

test('portable backup preserves retired notes and remaps checks without changing the current log during preview',()=>{
  const original = createLog(steps,browser().environment);
  original.edit('next',{note:'Retired step'});
  original.edit('knee-drive',{marks:[true,true],blocked:'Grip catches'});
  const revised = createLog([{...steps[0],checks:['New check',steps[0].checks[0]]}],browser().environment);
  const preview = revised.parseBackup(original.exportJSON());
  assert.equal(revised.state.last,'');
  assert.deepEqual(preview.entries['knee-drive'].marks,[false,true]);
  revised.replace(preview);
  assert.equal(revised.state.archived.next.note,'Retired step');
  assert.equal(original.parseBackup(revised.exportJSON()).entries.next.note,'Retired step');
  preview.entries['knee-drive'].blocked = false;
  assert.throws(()=>revised.replace(preview));
  assert.equal(revised.state.entries['knee-drive'].blocked,'Grip catches');
});

test('corruption and blocked storage keep an exportable in-memory draft',()=>{
  const {db,environment} = browser();
  db.set(logKey,'incomplete');
  const log = createLog(steps,environment);
  assert.match(log.warning,/left untouched/);
  log.edit('next',{note:'Retry'});
  assert.equal(db.get(logKey),'incomplete');
  assert.throws(()=>log.parseBackup('not JSON'));
  log.replace(log.parseBackup(log.exportJSON()));
  assert.equal(log.warning,'');
  assert.equal(createLog(steps,environment).state.entries.next.note,'Retry');
  const disabled = createLog(steps,{ get localStorage() { throw Error('disabled'); }});
  disabled.edit('next',{note:'No persistence'});
  assert.match(disabled.warning,/unavailable/);
  assert.equal(log.parseBackup(disabled.exportJSON()).entries.next.note,'No persistence');
});
