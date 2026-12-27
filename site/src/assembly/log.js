const previousKey = 'marvin-mini.assembly.v1';
export const logKey = 'marvin-mini.assembly.v2';

// The original guide stored positional flags only. Freeze the actual v1 labels
// here so a future reorder or new check cannot inherit a previous pass.
const originalChecks = {
  'knee-overview': ["All power and bus cables are disconnected.", "The measured cases, horns and screws match the fit kit."],
  'knee-plate-1': ["The two rails are identified.", "The sleeve and tabs are clear and intact."],
  'hip-yaw': ["The case clears the rim without bending a tab.", "All four fixed holes line up."],
  'hip-screws': ["All four screws start without forcing.", "The driver clears the sleeve."],
  'knee-case': ["Both horns clear the sleeve.", "The case rests against its seats without rocking."],
  'knee-fixed': ["All four holes align.", "The case sits flat without screw tension."],
  'knee-rails': ["Both rails sit flat on their own.", "Two holes on each rail align with the case."],
  'knee-drive': ["All 12 thigh screw positions are accessible.", "Both cases come out without flexing the print."],
  'knee-plate-2': ["The cheek has a solid face and rear recess.", "Both pieces are free of damage at the split."],
  'ankle-case': ["The ankle case seats without force.", "The four fixed holes line up."],
  'ankle-fixed': ["The four inner screws start freely.", "The outer ankle face is clear."],
  'shin-entry': ["The inner plate seats without side pressure.", "The centre screw clears the recess."],
  'cheek-entry': ["Both ends make contact together.", "The split stays flat without the screws."],
  'ankle-drive': ["All eight ankle screw positions align.", "The driver can turn and withdraw."],
  'knee-follower': ["All four holes align without flexing.", "The centre screw and follower clear the plate."],
  'knee-horn': ["Eight knee horn positions are accessible.", "Both halves remain supported and free of binding."],
  'cheek-removal': ["The cheek comes off without prying.", "The open shin stays supported."],
  'shin-removal': ["All three cases came out without force.", "Fit observations and any blocked tools are recorded."],
  'torso-overview': ["All 11 pieces match the alternate torso.", "I checked the actual grip, holder and shaft against the trial envelope."],
  'left-seats': ["Both tails point along the plugs.", "The outer edges are flush with the case."],
  'left-bench': ["Both seats stay aligned.", "The farther rear holes are clear."],
  'left-entry': ["The case enters with both seats attached.", "Both heads clear their pockets and the tails stay flat."],
  'left-inside': ["Both screws can be presented to the fixed tabs.", "The actual driver can turn and come out."],
  'left-rails': ["The rails seat without pressure.", "All four case holes line up."],
  'left-outward': ["All eight case screw positions are accounted for.", "The rails remain flat."],
  'right-seats': ["Both tails point along the plugs.", "The outer edges are flush with the case."],
  'right-bench': ["Both seats stay aligned.", "The farther rear holes are clear."],
  'right-entry': ["The case enters with both seats attached.", "Both heads clear their pockets and the tails stay flat."],
  'right-inside': ["Both screws can be presented to the fixed tabs.", "The actual driver can turn and come out."],
  'right-rails': ["The rails seat without pressure.", "All four case holes line up."],
  'right-outward': ["All eight case screw positions are accounted for.", "The rails remain flat."],
  'neck-seats': ["Both tails point along the plugs.", "The outer edges are flush with the case."],
  'neck-bench': ["Both seats stay aligned.", "The farther rear holes are clear."],
  'neck-entry': ["The case enters with both seats attached.", "Both heads clear their pockets and the tails stay flat."],
  'neck-inside': ["Both screws can be presented to the fixed tabs.", "The actual driver can turn and come out."],
  'neck-removal': ["The case and both rear seats came out together.", "Wear, rocking and tool clearance are recorded."],
  'right-removal': ["The case and both rear seats came out together.", "Wear, rocking and tool clearance are recorded."],
  'left-removal': ["The case and both rear seats came out together.", "Wear, rocking and tool clearance are recorded."],
  'frame-1': ["I found the IMU lead exit and the rear screws that could pinch the lead.", "I identified both trapped hip cases."],
  'frame-2': ["I can distinguish the roll horn fasteners from the pitch case screws on each side."],
  'frame-3': ["I identified the four yaw positions and eight pitch positions on each bracket."],
  'frame-4': ["I found the closed wall that prevents the knee case from sliding into place."],
  'frame-5': ["I located the follower centre screw that blocks the closed shin."],
  'frame-6': ["I can trace the foot-to-roll joint and the later bracket-to-pitch joint on both legs."],
  'frame-7': ["I identified the two lower screws that a straight driver cannot reach."],
  'frame-8': ["I located the blocked case screws and the rear board access window.", "I found the computer bay, pack ledge and both side windows."],
  'frame-9': ["I located the pitch screw heads behind each roll case."],
  'frame-10': ["I identified the last joint in the arm sequence and the screw beside the lead."],
  'frame-11': ["I found the four blocked case screw positions per arm."],
  'frame-12': ["I located both elbow plates and the lead exit beside the wrist."],
  'frame-13': ["I found the wrist fasteners, jaw pivot and both pad faces on each hand."],
  'frame-14': ["I identified the yaw plate, both pitch plates and the ribbon passage."],
  'frame-15': ["I located the camera plate and both edges of the ribbon passage."],
  'frame-16': ["I found both cuff gaps and the shoulder cable clearances.", "I verified that the pelvis and hips remain uncovered."],
  'frame-17': ["I found the rear openings and the nuts in the frame beneath them."],
  'frame-18': ["I found the visor seat, side caps and camera opening.", "I understand that completing the review does not clear the frame for printing or power."],
};

export function blankLog(steps) {
  return {
    format:logKey, last:'', archived:{},
    entries:Object.fromEntries(steps.map(({id,checks}) => [id,{
      checks:[...checks], marks:checks.map(()=>false), note:'', blocked:'', action:0,
    }])),
  };
}

const record = obj => !!obj && typeof obj === 'object' && !Array.isArray(obj);
const text = value => typeof value === 'string' && value.length <= 4000;
const validMarks = (marks,n) => Array.isArray(marks) && marks.length === n &&
  marks.every(value=>typeof value === 'boolean');
const validIndex = index => Number.isSafeInteger(index) && index >= 0;
const actionCount = step => step.actions?.length || 1;

function readStep(id,entry,legacy) {
  const checks = legacy ? originalChecks[id] : entry?.checks;
  if (!/^[a-z][a-z0-9-]*$/.test(id) || !record(entry) ||
      !Array.isArray(checks) || !checks.length || !checks.every(label=>text(label) && label.trim()) ||
      new Set(checks).size !== checks.length || !validMarks(entry.marks,checks.length) ||
      !text(entry.note) || (!legacy && (!text(entry.blocked) || !validIndex(entry.action)))) {
    throw Error('Invalid step');
  }
  return {checks:[...checks], marks:[...entry.marks], note:entry.note,
    blocked:legacy ? '' : entry.blocked, action:legacy ? 0 : entry.action};
}

// Validate the whole backup before changing anything. Keep retired steps in
// exported JSON and recover their observations if they return to the guide.
export function readLog(json,steps) {
  const input = JSON.parse(json);
  const legacy = input?.format === previousKey;
  if ((!legacy && input?.format !== logKey) || !record(input.entries) ||
      (!legacy && !record(input.archived)) ||
      (input.last !== '' && (!text(input.last) || !Object.hasOwn(input.entries,input.last)))) {
    throw Error('Incompatible log');
  }
  const log = blankLog(steps);
  const retired = legacy ? {} : input.archived;
  const index = new Map(steps.map(step=>[step.id,step]));
  if (!Object.keys(input.entries).some(id=>index.has(id))) throw Error('No matching steps');
  for (const [id,item] of [...Object.entries(input.entries),...Object.entries(retired)]) {
    if (Object.hasOwn(retired,id) && Object.hasOwn(input.entries,id)) throw Error('Duplicate step');
    const old = readStep(id,item,legacy);
    const step = index.get(id);
    if (!step) {
      log.archived[id] = old;
      continue;
    }
    const entry = log.entries[id];
    entry.marks = step.checks.map(label=>old.marks[old.checks.indexOf(label)] === true);
    entry.note = old.note;
    entry.blocked = old.blocked;
    entry.action = old.action < actionCount(step) ? old.action : 0;
  }
  if (index.has(input.last)) log.last = input.last;
  return log;
}

const unavailable = 'Local storage is unavailable. Export your fit log before leaving.';
const invalid = 'The saved fit log could not be read and was left untouched. Export any new notes before leaving.';
const conflict = 'Another tab changed this entry. Its saved version is intact. Export this tab’s draft before reloading.';

// Only submit changed marks. A stale tab may still have an older copy of
// the other checks in the array. Text conflicts require an explicit choice.
function applyEdit(entry,base,patch) {
  let collision = false;
  if (patch.marks !== undefined) {
    entry.marks = patch.marks.map((value,i) => value === base.marks[i] ? entry.marks[i] : value);
  }
  for (const key of ['note','blocked']) {
    if (patch[key] === undefined || patch[key] === base[key]) continue;
    if (entry[key] !== base[key] && entry[key] !== patch[key]) collision = true;
    entry[key] = patch[key];
  }
  if (patch.action !== undefined) entry.action = patch.action;
  return collision;
}

export function createLog(steps,environment = globalThis) {
  let state = blankLog(steps);
  let warning = '';
  let storage, snapshot = null;
  const parseBackup = json => readLog(json,steps);
  const subscribers = new Set();
  function load() {
    try {
      if (!storage) storage = environment.localStorage;
      const json = storage.getItem(logKey) ?? storage.getItem(previousKey);
      if (json === snapshot) return null;
      if (json === null) {
        warning = 'Saved progress was cleared in another tab. Export this copy before leaving.';
        return null;
      }
      try {
        const result = parseBackup(json);
        snapshot = json;
        return result;
      } catch {
        warning = invalid;
        return null;
      }
    } catch {
      warning = unavailable;
      return null;
    }
  }
  state = load() ?? state;

  function save() {
    if (warning) return;
    try {
      const json = JSON.stringify(state);
      storage.setItem(logKey,json);
      snapshot = json;
    } catch {
      warning = unavailable;
    }
  }

  function edit(id,patch) {
    const step = steps.find(s=>s.id===id);
    if (!step || !record(patch) ||
        (patch.marks !== undefined && !validMarks(patch.marks,step.checks.length)) ||
        (patch.note !== undefined && !text(patch.note)) ||
        (patch.blocked !== undefined && !text(patch.blocked)) ||
        (patch.action !== undefined && (!validIndex(patch.action) || patch.action >= actionCount(step)))) {
      throw Error('Invalid fit observation');
    }
    const base = state.entries[id];
    if (!warning) state = load() ?? state;
    if (applyEdit(state.entries[id],base,patch)) warning = conflict;
    state.last = id;
    save();
  }

  function refresh(event) {
    if (warning || ![logKey,previousKey,null].includes(event.key)) return;
    // Read the latest version even when multiple storage events were queued.
    const external = load();
    if (external) state = external;
    if (external || warning) for (const fn of subscribers) fn(state);
  }

  return {
    get state() { return state; },
    get warning() { return warning; },
    edit,
    resume(id,action) { edit(id,{action}); },
    exportJSON() { return JSON.stringify(state,null,2); },
    parseBackup,
    replace(parsed) {
      state = parseBackup(JSON.stringify(parsed));
      warning = '';
      save();
    },
    onChange(fn) {
      if (!subscribers.size) environment.addEventListener?.('storage',refresh);
      subscribers.add(fn);
      return () => {
        subscribers.delete(fn);
        if (!subscribers.size) environment.removeEventListener?.('storage',refresh);
      };
    },
  };
}
