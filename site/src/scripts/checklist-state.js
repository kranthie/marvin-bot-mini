// Keep backups interchangeable with tools/bom/checklist.py and bom/checklist.html.
// Preserve unlisted IDs, including parts from previous design revisions.
export const format = 'marvin-bot-mini.bom-checklist.v1';
export const storageKey = 'marvin-bot-mini.pages.checklist.v1';
export const partAnchor = key => 'part-' + key.replaceAll('/', '-');
export const empty = {ordered:false, inHand:false, note:''};

export function unpack(text) {
  const doc = JSON.parse(text);
  if (doc?.format !== format || !doc.items || typeof doc.items !== 'object' || Array.isArray(doc.items)) {
    throw new Error('Invalid checklist');
  }
  for (const [key, fields] of Object.entries(doc.items)) {
    if (!/^(buy|make)\/.+/.test(key) || !fields || Object.keys(fields).length !== 3 ||
        typeof fields.ordered !== 'boolean' || typeof fields.inHand !== 'boolean' || typeof fields.note !== 'string') {
      throw new Error('Invalid item');
    }
  }
  return doc.items;
}

export function packed(items) {
  return JSON.stringify({format,items}, null, 2);
}

export function merge(items, edits) {
  const next = {...items};
  for (const [key, fields] of Object.entries(edits)) {
    next[key] = {...empty, ...items[key], ...fields};
  }
  return next;
}

export function phase(item = empty) {
  return item.inHand ? 'received' : item.ordered ? 'waiting' : 'needed';
}

export function totals(rows, items) {
  const counts = {received:0, waiting:0, needed:0, cost:0};
  for (const {key, lineUsd} of rows) {
    const status = phase(items[key]);
    counts[status]++;
    if (status === 'needed') counts.cost += lineUsd ?? 0;
  }
  return counts;
}
