// Audit the built site from the same subdirectory used by GitHub Pages.
// Run after npm run build. All checks are local, including absolute site URLs.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { ELEMENT_NODE, parse, walkSync } from 'ultrahtml';
import { assembly } from '../src/model/design.js';
import { parseViewerLink } from '../src/model/viewer-state.js';
import { partAnchor } from '../src/scripts/checklist-state.js';

const DIST = fileURLToPath(new URL('../dist/', import.meta.url));
const SITE = new URL('https://kranthie.github.io/marvin-bot-mini/');
const GUIDE = 'build/guide/index.html';
const GALLERY = 'simulation/skills/index.html';
const outputs = new Set(fs.readdirSync(DIST, {recursive:true})
  .filter(file => fs.statSync(path.join(DIST, file)).isFile())
  .map(file => file.split(path.sep).join('/')));
const pages = new Map();
const titles = new Map();
const errors = [];
const fail = (file, problem) => errors.push(`${file}: ${problem}`);
const decode = value => value.replaceAll('&amp;', '&');
const skillIndex = [];
const originals = new Set();
const models = new Set();
const assemblyStages = new Set();
const parts = new Set();

function inspect(file) {
  const ids = new Set(), refs = [], canonical = [], pageTitles = [];
  const url = new URL(file.replace(/(^|\/)index\.html$/, '$1'), SITE);
  let headings = 0, description = '';
  walkSync(parse(fs.readFileSync(path.join(DIST, file), 'utf8')), (node, parent) => {
    if (node.type !== ELEMENT_NODE) return;
    const {name, attributes:a} = node;
    if (file === 'build/checklist/index.html' && name === 'input' &&
        ['note', 'ordered', 'inHand'].includes(a.name) && (a.value || 'checked' in a)) {
      fail(file, 'checklist must ship without saved progress');
    }
    if (file === 'build/checklist/index.html' && a['data-part']) {
      const key = a['data-part'];
      if (parts.has(key)) fail(file, 'duplicate part ' + key);
      parts.add(key);
    }
    if (file === GUIDE && name === 'script' && a.id === 'steps') {
      const steps = JSON.parse(node.children.map(n => n.value).join(''));
      for (const step of steps) refs.push(['step ' + step.id,step.ref]);
    }
    if (file === GUIDE && name === 'script' && a.id === 'inventory') {
      const {items,plates} = JSON.parse(node.children.map(n => n.value).join(''));
      for (const key of Object.keys(items)) refs.push(['BOM '+key,'../checklist/#'+partAnchor(key)]);
      for (const plate of plates) refs.push(['3MF '+plate.id,'../../guide/plates/'+plate.file]);
    }
    if (a.id) {
      const id = decode(a.id);
      if (ids.has(id)) fail(file, `duplicate id "${id}"`);
      ids.add(id);
    }
    if (name === 'h1') headings++;
    if (name === 'title' && parent.name === 'head') {
      pageTitles.push(decode(node.children.map(n => n.value).join('')).trim());
    }
    if (name === 'img' && !Object.hasOwn(a, 'alt')) fail(file, `missing alt on ${a.src}`);
    if (name === 'link' && a.rel === 'canonical') canonical.push(a.href);
    if (name === 'meta' && a.name === 'description') description = a.content?.trim();
    if (name === 'meta' && ['og:image', 'og:url'].includes(a.property)) refs.push([a.property, a.content]);
    if (name === 'video') {
      if (!a.src && !node.children.some(c => c.name === 'source' && c.attributes.src)) fail(file, 'missing video source');
      if (a.src?.includes('/repo-media/') && !a.poster) fail(file, `missing poster on ${a.src}`);
    }
    for (const key of ['href', 'src', 'poster', 'data-model']) {
      if (Object.hasOwn(a, key)) refs.push([`${name}[${key}]`, a[key]]);
    }
    // Treat a data URL, including the comma after its MIME type, as one candidate.
    for (const list of [a.srcset, a.imagesrcset]) {
      if (!list) continue;
      for (const m of list.matchAll(/(?:^|,)\s*(data:\S+|[^\s,]+)/gi)) refs.push(['srcset', m[1]]);
    }
    if (file === GALLERY && name === 'nav' && a.class?.split(/\s+/).includes('skill-index')) {
      walkSync(node, child => {
        if (child.name === 'a') skillIndex.push(child.attributes.href);
      });
    }
  });
  if (file !== '404.html') {
    if (headings !== 1) fail(file, `expected one h1, found ${headings}`);
    if (!description) fail(file, 'missing page description');
    if (!refs.some(([attr]) => attr === 'og:image')) fail(file, 'missing Open Graph image');
    const [title] = pageTitles;
    if (pageTitles.length !== 1 || !title) fail(file, 'expected one nonempty page title');
    else if (titles.has(title)) fail(file, `same page title as ${titles.get(title)}`);
    else titles.set(title, file);
    if (canonical.length !== 1 || canonical[0] !== url.href) fail(file, `expected canonical ${url.href}`);
  }
  pages.set(file, {ids, refs, url});
}

let checked = 0;
function checkLink(file, from, attribute, value) {
  const bad = reason => fail(file, `${attribute} ${value} (${reason})`);
  if (!value?.trim()) return bad('empty URL');
  let target, id;
  try {
    const url = new URL(decode(value), from);
    if (attribute === 'og:url' && file !== '404.html' && url.href !== from.href) return bad('wrong page URL');
    if (url.origin !== SITE.origin) return;
    // Absolute links to sibling projects on the same GitHub Pages host are external.
    if (!url.pathname.startsWith(SITE.pathname)) {
      if (attribute === 'a[href]' && /^(?:https?:)?\/\//i.test(value)) return;
      return bad('outside the site base');
    }
    target = decodeURIComponent(url.pathname.slice(SITE.pathname.length));
    id = decodeURIComponent(url.hash.slice(1));
  } catch {
    return bad('invalid URL or encoding');
  }
  checked++;
  // Starlight emits /404/ in the error page's own metadata, but writes 404.html.
  if (file === '404.html' && target === '404/') target = '404.html';
  if (!target || target.endsWith('/')) target += 'index.html';
  else if (!outputs.has(target) && outputs.has(target + '/index.html')) target += '/index.html';
  if (!outputs.has(target)) return bad('missing file');
  if (target === 'model/index.html' && id.startsWith('tab=assembly&step=')) {
    const {step} = parseViewerLink(id, {views:{}, skills:{}, wireTypes:{}, stepCount:assembly.length});
    if (step === null) return bad('unknown assembly stage');
    if (file === 'build/assembly/index.html') assemblyStages.add(step);
    return;
  }
  if (id && pages.has(target) && !pages.get(target).ids.has(id)) return bad(`missing #${id}`);
  if (file === GALLERY && attribute === 'a[href]') originals.add(target);
  const viewerAsset = file === 'index.html' ? attribute.endsWith('[data-model]') : attribute === 'script[src]';
  if (viewerAsset && target === 'guide/model/marvin_model.js') models.add(file);
}

for (const file of outputs) {
  if (/^(?:checklist\.local\.json|marvin-mini-progress-|marvin-mini-personal-checklist|bom\.xlsx$)/i.test(path.basename(file))) {
    fail(file, 'unexpected local checklist or purchase workbook in Pages output');
  }
  if (file.endsWith('.html')) inspect(file);
}
for (const [file, {refs, url}] of pages) {
  for (const [attribute, value] of refs) checkLink(file, url, attribute, value);
}
if (!pages.get(GUIDE)?.refs.some(([attr,href]) =>
  attr === 'script[src]' && href.endsWith('/guide/model/assembly.js'))) fail(GUIDE, 'missing assembly meshes');
const guideRefs = pages.get(GUIDE)?.refs ?? [];
if (guideRefs.filter(([attr])=>attr.startsWith('BOM ')).length!==parts.size) fail(GUIDE, 'incomplete guide BOM');
if (guideRefs.filter(([attr,href])=>attr==='a[href]' && href.endsWith('.3mf')).length!==3) fail(GUIDE, 'expected three trial plates');
for (const file of ['index.html', 'model/index.html']) {
  if (!models.has(file)) fail(file, 'missing 3-D model reference');
}
if (assemblyStages.size !== assembly.length) fail('assembly', 'missing links to 3-D assembly stages');
for (const prefix of ['buy/', 'make/']) {
  if (![...parts].some(key => key.startsWith(prefix))) fail('checklist', 'missing ' + prefix + ' entries');
}

// Derive the expected clips from the source, so a skipped caption or a missing
// index entry cannot pass just because all remaining links happen to resolve.
const source = fs.readFileSync(new URL('../../docs/skills.md', import.meta.url), 'utf8');
const clips = [...source.matchAll(/!\[[^\]]*\]\(media\/skills\/([\w-]+)\.webp(?:\s+"[^"]*")?\)/g)].map(m => m[1]);
if (!clips.length) fail(GALLERY, 'no source skills found');
const index = new Set(skillIndex);
if (index.size !== skillIndex.length || index.size !== clips.length) fail(GALLERY, 'skill index count mismatch');
for (const clip of clips) {
  const link = '#skill-' + clip.replaceAll('_', '-');
  if (!index.has(link)) fail(GALLERY, `missing skill index entry ${link}`);
  if (!originals.has(`repo-media/docs/media/skills/${clip}.webp`)) fail(GALLERY, `missing original for ${clip}`);
}

for (const error of errors) console.error(error);
console.log(`${pages.size} pages, ${checked} local references, ${parts.size} parts, ${assemblyStages.size} assembly stages and ${clips.length} skills checked, ${errors.length} issues`);
if (errors.length) process.exitCode = 1;
