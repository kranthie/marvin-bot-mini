import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { parse, walkSync } from 'ultrahtml';
import { indexSkills } from './sync-docs.mjs';
import { selectSkills } from '../src/scripts/skill-search.js';

const source = readFileSync(new URL('../../docs/skills.md', import.meta.url), 'utf8');
const gallery = indexSkills(source);
const skills = [];
walkSync(parse(gallery), node => {
  if (node.name !== 'a' || !node.attributes.href.startsWith('#skill-')) return;
  const a = node.attributes;
  skills.push({
    skill: node.children[0].value, id: a.href.slice(1),
    category: node.parent.parent.children[0].children[0].value,
    hands: a['data-hands'], feet: a['data-feet'], gripper: a['data-gripper'],
  });
});

test('every original caption, clip, section and skill link survives without JavaScript', () => {
  const files = [...source.matchAll(/!\[.*?\]\(media\/skills\/([\w-]+)\.webp.*?\)/g)];
  assert.ok(files.length > 0);
  assert.deepEqual(skills.map(s => s.id), files.map(m => 'skill-' + m[1].replaceAll('_', '-')));
  for (const [i, {id, skill, hands, feet, gripper, category}] of skills.entries()) {
    const caption = source.split('\n').find(line => line.startsWith(`**${skill}**`));
    const details = caption.slice(skill.length + 4);
    assert.ok(gallery.includes(`id="${id}">${skill}</strong>${details}`));
    assert.ok(gallery.includes(files[i][0]));
    assert.ok(gallery.includes('## ' + category));
    assert.ok(details.includes(`hands ${hands} cm, feet ${feet} cm`));
    assert.equal(details.includes('gripper'), gripper !== undefined);
    if (gripper) assert.ok(details.includes(`gripper ${gripper}° RMS`));
  }
});

test('query and category combine without changing the original order', () => {
  const names = (query, category) => selectSkills(skills, query, category).map(s => s.skill);
  for (const q of [' Pick-Up ', 'pickup', 'PICK_UP', 'up pick']) assert.deepEqual(names(q), ['Pick up']);
  assert.deepEqual(names('turn', 'Wrists and hands'), ['Turn knob']);
  assert.deepEqual(names('turn', 'Whole body'), []);
  assert.deepEqual(names('missing'), []);
  assert.deepEqual(names(''), skills.map(s => s.skill));
});

test('sort numbers, preserve ties and keep unmeasured gripper angles last in both directions', () => {
  const clips = [
    {skill:'A', hands:'2.0'}, {skill:'B', hands:'10.0', gripper:'0.0'},
    {skill:'C', hands:'2.0', gripper:'13.5'}, {skill:'D', hands:'1.0', gripper:'3.1'},
  ];
  const sorted = (key, asc) => selectSkills(clips, '', '', key, asc).map(s => s.skill).join('');
  assert.equal(sorted('hands'), 'DACB');
  assert.equal(sorted('gripper'), 'BDCA');
  assert.equal(sorted('gripper', false), 'CDBA');
  assert.equal(sorted('skill', false), 'DCBA');
  assert.equal(sorted(), 'ABCD');
});

test('fail during sync if the source stops reporting comparable units', () => {
  const wrongUnit = source.replace(/hands [\d.]+ cm/, 'hands 35 mm');
  assert.throws(() => indexSkills(wrongUnit), /tracking error units/);
});
