import { empty, merge, packed, phase, totals, unpack, storageKey } from './checklist-state.js';

const root = document.getElementById('parts');
const $ = id => document.getElementById('parts-' + id);
const rows = Array.from(root.querySelectorAll('[data-part]'), row => ({
  row, key:row.dataset.part, group:row.querySelector('.group').textContent,
  lineUsd:Number(row.dataset.usd ?? 0),
  text:row.querySelector('details').textContent.toLowerCase(),
  fields:row.querySelectorAll('input'),
}));
const sections = root.querySelectorAll('[data-type]');
const search = $('search'), group = $('group'), status = $('status');
const dollars = new Intl.NumberFormat('en-US', {style:'currency', currency:'USD', maximumFractionDigits:0});
let section = 'buy', items = {}, temporary = false;

function notice(message, warning = false) {
  $('save').textContent = message;
  $('save').toggleAttribute('data-warning', warning);
}

function load() {
  const stored = localStorage.getItem(storageKey);
  return stored === null ? {} : unpack(stored);
}

function refresh() {
  const current = rows.filter(r => r.key.startsWith(section + '/'));
  const counts = totals(current, items);
  for (const id of ['received','needed','waiting']) $(id).textContent = counts[id];
  $('cost').textContent = dollars.format(counts.cost);
  $('estimate').hidden = section === 'make';
  const bars = root.querySelectorAll('.bar i');
  bars[0].style.width = 100 * counts.received / current.length + '%';
  bars[1].style.width = 100 * counts.waiting / current.length + '%';

  const query = search.value.trim().toLowerCase();
  let shown = 0;
  for (const {key, row, text, group:category, fields} of rows) {
    const state = items[key] ?? empty;
    row.hidden = !key.startsWith(section + '/') || (group.value && group.value !== category) ||
      (status.value && status.value !== phase(state)) ||
      (query && ![text, key, state.note.toLowerCase()].some(s => s.includes(query)));
    if (!row.hidden) shown++;
    for (const input of fields) {
      if (input.type === 'checkbox') input.checked = state[input.name];
      else if (input.value !== state.note) input.value = state.note;
    }
  }
  $('count').textContent = shown + ' of ' + current.length + ' ' + (section === 'buy' ? 'purchases' : 'printed parts');
  $('empty').hidden = shown > 0;
  $('clear').hidden = !search.value && !group.value && !status.value;
}

function restoreSaved() {
  try { items = load(); }
  catch {
    // Never replace an unreadable save with empty progress.
    temporary = true;
    notice('Cannot read browser storage. Changes last only until reload. Back up to keep them.', true);
  }
  refresh();
}

function save(edits) {
  if (!temporary) {
    try {
      // Merge only edited fields with the latest save from any other tab.
      items = merge(load(), edits);
      localStorage.setItem(storageKey, packed(items));
      notice('Saved in this browser only.');
      return;
    } catch {
      temporary = true;
      notice('Browser storage unavailable. Back up before leaving to keep your changes.', true);
    }
  }
  items = merge(items, edits);
}

function choose(type) {
  section = type;
  for (const button of sections) button.setAttribute('aria-pressed', String(button.dataset.type === type));
  const groups = new Set(rows.filter(r => r.key.startsWith(type + '/')).map(r => r.group));
  group.replaceChildren(new Option(type === 'buy' ? 'All groups' : 'All materials', ''),
    ...Array.from(groups, name => new Option(name, name)));
  search.value = status.value = '';
  refresh();
}

root.addEventListener('input', event => {
  const field = event.target;
  const row = field.closest('[data-part]');
  if (!row) return;
  const value = field.type === 'checkbox' ? field.checked : field.value;
  save({[row.dataset.part]:{[field.name]:value}});
  // Avoid moving focus or hiding a row mid-keystroke when searching notes.
  if (field.type === 'checkbox') refresh();
});
root.addEventListener('change', event => { if (event.target.name === 'note') refresh(); });
window.addEventListener('storage', event => {
  if (!temporary && (event.key === storageKey || event.key === null)) restoreSaved();
});
for (const button of sections) button.onclick = () => choose(button.dataset.type);
search.oninput = group.onchange = status.onchange = refresh;
$('clear').onclick = () => { choose(section); search.focus(); };

$('export').onclick = () => {
  const link = document.createElement('a');
  link.href = URL.createObjectURL(new Blob([packed(items)], {type:'application/json'}));
  link.download = 'marvin-mini-progress-' + new Date().toISOString().slice(0,10) + '.json';
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
};

const file = $('file'), dialog = $('confirm');
$('import').onclick = () => file.click();
file.onchange = async () => {
  const backup = file.files[0];
  if (!backup) return;
  file.value = '';
  try {
    const restored = unpack(await backup.text());
    const count = Object.keys(restored).length;
    if (!count) throw new Error('Empty backup');
    $('preview').textContent = 'Apply ' + count + (count === 1 ? ' record' : ' records') +
      ' from ' + backup.name + '? Matching checkboxes and notes will be replaced. Other entries will be kept.';
    dialog.returnValue = '';
    dialog.onclose = () => {
      if (dialog.returnValue !== 'restore') return;
      save(restored);
      choose(section);
      if (!temporary) notice('Backup restored in this browser.');
    };
    dialog.showModal();
  } catch {
    notice('Choose a non-empty Marvin Mini JSON backup. Your entries are unchanged.', true);
  }
};

restoreSaved();
choose(section);
for (const block of root.querySelectorAll('[data-js]')) block.hidden = false;

// Open the exact purchase or printed part linked from the assembly guide.
function revealPart() {
  const match = rows.find(({row}) => row.id === location.hash.slice(1));
  if (!match) return;
  choose(match.key.split('/')[0]);
  match.row.querySelector('details').open = true;
  match.row.scrollIntoView({block:'center'});
}
window.addEventListener('hashchange', revealPart);
revealPart();
