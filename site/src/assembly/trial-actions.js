// Reuse the trial's CAD scenes for insertion, withdrawal and re-fit. Indexes
// below follow guide_fit.collect's order within each group, never screen order.
// All directions are relative to the robot in its upright pose.
import { trials } from './trials.js';

const scenes = new Map(trials.map(s => [s.id, s]));
const thighOrder = ['hip-yaw', 'hip-screws', 'knee-case', 'knee-fixed', 'knee-rails', 'knee-drive'];
const legTabs = ['lower rear', 'lower front', 'upper rear', 'upper front'];
const hornCircle = ['top', 'front', 'bottom', 'rear'];
const M2 = '1 M2 × 5 pan head · #0 cross-head driver';
const M3 = '1 M3 × 8 button head · 2 mm hex key';
const neckScrew = '1 matching STS3215 case screw · verify thread type';

const screws = {
  'hip-screws': {
    name: 'hip screw', holes: ['rear inner', 'rear outer', 'front inner', 'front outer'],
    insert: 'Start from below through the 2.2 mm tab. Check the driver clears the sleeve. Nominal engagement is 2.8 mm. Leave the head loose.',
    remove: 'Support the hip case and withdraw the screw through the empty knee sleeve.',
  },
  'knee-fixed': {
    name: 'inner knee screw', holes: legTabs,
    insert: 'Hold the knee flat. Start straight through the inner tab on the follower side. Leave the head loose.',
    remove: 'Support the knee and back the screw out towards the inside of the leg. Keep both horns attached.',
  },
  'knee-drive': {
    name: 'rail screw', holes: legTabs,
    insert: 'Check the rail lies flat before starting the screw from outside. Test driver access and leave the screw loose.',
    remove: 'Support the loose rail and withdraw the screw towards the outside. Keep both rails in place until all four are out.',
  },
  'ankle-fixed': {
    name: 'inner ankle screw', holes: legTabs,
    insert: 'Hold the ankle case against the open shin and start through the inner tab. Leave the drive side open.',
    remove: 'Support the ankle and back the screw out from the inner tab. Keep the follower attached.',
  },
  'ankle-drive': {
    name: 'outer ankle screw', holes: legTabs,
    insert: 'Start through the outer plate. Check the driver can turn and withdraw without lifting the plate. Leave the head loose.',
    remove: 'Hold the long plate against the case as you withdraw this outer screw. Leave the four inner screws in place.',
  },
  'knee-follower': {
    name: 'follower screw', holes: hornCircle, hardware: M3,
    insert: 'Start through the inner plate on the 14 mm circle. Keep the centre screw in place. Leave this button head loose.',
    remove: 'Use the hex key on the inner plate. Remove only the highlighted button head. Keep the centre screw in place.',
  },
  'knee-horn': {
    name: 'drive screw', holes: hornCircle, hardware: M3,
    insert: 'Start through the long outer plate into the drive horn. Check key clearance. Leave this button head loose.',
    remove: 'Keep the thigh and shin supported separately. Withdraw this button head through the outer plate. Leave the centre screw in place.',
  },
};

function torsoScrews(joint, type) {
  const neck = joint === 'neck';
  const holes = neck ? ['robot’s left', 'robot’s right'] : ['front', 'rear'];
  const hardware = neck ? neckScrew : M2;
  if (type === 'bench') return {
    name: 'bench screw', holes, hardware,
    insert: 'Hold the seat flat. Start the screw through it into the near hole, 8.4 mm along the case. Keep the tail aligned and the farther hole clear.',
    remove: 'With the case on the bench, hold the loose seat flat as you withdraw its screw. Keep both seats in place for inspection.',
  };
  if (type === 'inside') return {
    name: 'inner screw', holes,
    hardware: (neck ? neckScrew : '1 M2 × 5 pan head') + ' · compact driver',
    insert: neck
      ? 'Enter at the lower rear opening. Lift 42 mm into line, 16 mm below the seat. Advance up to the fixed tab 32.9 mm from the shaft. Check tool withdrawal.'
      : 'Enter the front battery window 9 mm above the axis. Drop into line, 16 mm from the seat. Advance out to the fixed tab 32.9 mm from the shaft. Check tool withdrawal.',
    remove: neck
      ? 'Release the screw and lower its head 16 mm clear of the tab. Lower another 42 mm, then exit through the rear opening. Keep both bench screws attached.'
      : 'With the case supported, release the screw. Bring its head 16 mm inwards, lift 9 mm and exit through the front battery window. Keep both bench screws attached.',
  };
  if (type === 'outward') return {
    name: 'outer screw', holes: ['upper front', 'upper rear', 'lower front', 'lower rear'],
    insert: 'Start from the drive side through the shoulder rail. Test that the driver turns and clears the rail. Do not pull a rail flat with a screw.',
    remove: 'Support the rail and back the screw out from the drive side. Keep both rails in place until the four outer screws are clear.',
  };
}

// The plus and minus files follow each servo's local axes. The order of the
// seats differs from that of the rails in the exported geometry.
function splitParts(id, joint, type) {
  if (id === 'knee-rails') return {
    names: ['Front rail (+)', 'Rear rail (−)'],
    insert: 'Offer the rail from the outside of the left leg. Allow the nominal 0.20 mm gap at each end. Check both holes align and the rail sits flat without pressure.',
    remove: 'With all four rail screws out, support the knee and lift the rail straight out from the drive side. Keep the two rails identified.',
  };
  if (type === 'rails') return {
    names: ['Rear rail (+)', 'Front rail (−)'],
    insert: 'Bring the rail in from the robot’s ' + joint + ' side. Check both ends bear evenly and both holes line up before fitting screws.',
    remove: 'Support the shoulder case and lift the rail away from the drive side. Leave the two inner screws in place until both rails are off.',
  };
  if (type === 'seats') return {
    names: joint === 'neck' ? ['Left seat (−)', 'Right seat (+)'] : ['Front seat (−)', 'Rear seat (+)'],
    insert: 'On the detached case, line up the near hole. Face the curved edge towards the shaft and the tail along the plug. Check the straight edge sits flush.',
    remove: 'With the case on the bench and both screws out, lift this seat off. Inspect the tail and the bearing face for wear or cracks.',
  };
}

const withdraw = {
  'hip-yaw': 'After the four hip screws are out, lift the case straight up through the top of the thigh. Check the rim and label for rub marks.',
  'knee-case': 'With the rails and fixed screws out, slide the knee out towards the drive side. Check that the follower and its centre screw clear the sleeve.',
  'ankle-case': 'With the four fixed screws out, slide the ankle case towards the outside of the leg. Keep the horns on and check the label for contact.',
  'cheek-entry': 'With eight horn and four outer ankle screws removed, slide the long plate straight outwards. Watch both ends for drag.',
  'shin-entry': 'Slide the open shin towards the inside of the leg along the knee shaft. Keep the ankle case and its four screws with the shin.',
  'neck-entry': 'Lift the case out through the top with both seats and both bench screws attached. Stop if either head catches.',
  'left-entry': 'Withdraw the case to the robot’s left. Keep both seats and both bench screws attached until the heads and tails clear the frame.',
  'right-entry': 'Withdraw the case to the robot’s right. Keep both seats and both bench screws attached until the heads and tails clear the frame.',
};
const removalNames = {
  'hip-yaw': 'Lift out the hip yaw case', 'knee-case': 'Withdraw the knee case',
  'ankle-case': 'Withdraw the ankle case', 'cheek-entry': 'Slide off the side plate',
  'shin-entry': 'Separate the open shin', 'neck-entry': 'Lift out the neck case',
  'left-entry': 'Withdraw the left shoulder', 'right-entry': 'Withdraw the right shoulder',
};
const layouts = {
  'knee-overview': ['Disconnect power and bus', 'Check the two servos', 'Use the recorded measurements', 'Sort the twelve case screws'],
  'knee-plate-1': ['Prepare black PAHT-CF', 'Preview the three parts', 'Identify the two rails', 'Inspect the open sleeve'],
  'knee-plate-2': ['Print the shin and side plate', 'Check the reinforced plate', 'Set out the ankle hardware'],
  'torso-overview': ['Clear the work area', 'Match all eleven prints', 'Sort by joint and sign', 'Check the compact driver'],
};

export function trialActions(step) {
  const result = [];
  function add(source, key, title, text, settings = {}) {
    const hardware = settings.hardware ?? source.hardware;
    const {menu, ...sceneSettings} = settings;
    const scene = {...source, id:step.id, phase:step.phase, ...sceneSettings, hardware};
    result.push({id:key, title, text, hardware, scene, sourceId:source.id,menu});
  }
  function inspect(source, key, title, text) {
    add(source, key, title, text, {still:true, start:source.overview ? 1 : 0, reverse:false});
  }
  function perform(id, mode = 'insert') {
    const source = scenes.get(id);
    const [joint, type] = id.split('-');
    const reverse = mode === 'remove';
    const settings = {reverse, start:reverse ? 0 : 1};
    const key = mode + '-' + id;
    const fasteners = screws[id] ?? torsoScrews(joint, type);
    const pair = splitParts(id, joint, type);
    if (fasteners || pair) {
      const config = fasteners ?? pair;
      const count = fasteners ? fasteners.holes.length : pair.names.length;
      for (let i = 0; i < count; ++i) {
        const index = reverse ? count - 1 - i : i;
        const single = {group:source.active[0], index, count};
        const location = fasteners ? fasteners.holes[index] : pair.names[index];
        const title = fasteners
          ? fasteners.name + ' ' + (index + 1) + ' · ' + location
          : location.toLowerCase();
        const verb = reverse ? 'Remove' : mode === 'refit' ? 'Refit' : fasteners ? 'Test' : 'Fit';
        const hardware = fasteners ? fasteners.hardware ?? M2 : location + ' · ' + (joint === 'knee' ? 'Left knee' : source.title.split(' · ')[0]);
        let text=reverse ? config.remove : config.insert;
        if (!reverse && id==='knee-follower' && i===0) {
          text='Check the follower turns freely without rubbing or side load. '+text;
        }
        if (!reverse && id==='knee-horn' && i===count-1) {
          text+=' Check the lead path. Note the smallest gap, screw engagement and any rocking before removal.';
        }
        const item = fasteners ? fasteners.name+'s' : type==='seats' ? 'rear seats' : 'rails';
        add(source, key + '-' + index, verb + ' ' + title, text, {...settings, single, hardware, menu:verb+' '+item});
      }
      return;
    }
    const title = reverse ? removalNames[id] : mode === 'refit' ? 'Refit · ' + source.title : source.title;
    add(source, key, title, reverse ? withdraw[id] : source.actions.join(' '), settings);
  }
  const remove = id => perform(id, 'remove');
  const undoThigh = () => [...thighOrder].reverse().forEach(remove);

  if (layouts[step.id]) {
    layouts[step.id].forEach((title,i) => add(step, step.id + '-' + i, title, step.actions[i]));
  } else if (step.id === 'knee-drive') {
    perform(step.id);
    inspect(step, 'check-rails', 'Check both rails', 'Confirm all twelve thigh screw positions are accessible. Support both cases before reversing the fit.');
    undoThigh();
    inspect(scenes.get('knee-overview'), 'inspect-thigh', 'Check the disassembled parts',
      'Count twelve recovered M2 screws. Inspect the sleeve and case labels for wear. Record the first contact or any rocking. Stop if either case needed force.');
    for (const id of thighOrder) perform(id, 'refit');
    inspect(step, 'thigh-ready', 'Set the thigh aside',
      'Keep the loosely refitted thigh supported for the next plate. Only proceed if the first fit and removal checks passed.');
  } else if (step.id === 'cheek-removal') {
    for (const id of ['knee-horn', 'knee-follower', 'ankle-drive', 'cheek-entry']) remove(id);
  } else if (step.id === 'shin-removal') {
    remove('shin-entry');
    remove('ankle-fixed');
    remove('ankle-case');
    undoThigh();
    const visible = ['thigh', 'hip', 'knee', 'rails', 'shin', 'ankle', 'cheek'];
    const bothTrays = {...scenes.get('knee-overview'), visible, active:visible, hardware:step.hardware,
      moves:{...scenes.get('knee-overview').moves, shin:[0,-85,0], ankle:[0,0,0], cheek:[0,145,0]}};
    inspect(bothTrays, 'count-knee', 'Reconcile the two trays',
      'Recover 20 M2 × 5 and 8 M3 × 8 screws. Keep both print sets separate from working parts. Record the smallest gap, first contact and any wear.');
  } else if (step.reverse) {
    const joint = step.id.split('-')[0];
    if (joint !== 'neck') {
      remove(joint + '-outward');
      remove(joint + '-rails');
    }
    for (const type of ['inside', 'entry', 'bench', 'seats']) remove(joint + '-' + type);
  } else {
    if (step.id === 'neck-bench') {
      inspect(scenes.get('neck-seats'), 'neck-threads', 'Check the case threads', step.actions[0]);
    }
    perform(step.id);
  }
  return result;
}
