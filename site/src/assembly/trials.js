// World coordinates in mm, matching cad/layout.py. The robot faces +X, its
// left is +Y and up is +Z. The exploded layouts are inventories. Only the
// individual rehearsal steps represent a direction of travel.
const firstTray = ['thigh', 'hip', 'knee', 'rails'];
const plateOne = ['left_thigh','left_knee_plus','left_knee_minus'];
const thigh = ['thigh', 'hip', 'hip_screws'];
const knee = [...thigh, 'knee', 'knee_fixed', 'rails', 'knee_drive'];
const shin = ['shin', 'ankle', 'ankle_fixed'];
const joined = [...knee, ...shin];
const closed = [...joined, 'cheek', 'ankle_drive'];
const lower = [...closed, 'horn_follower', 'horn_drive'];
const inner = [0.72, -1, 0.36];
const outer = [0.72, 1, 0.36];
const fit = '../fit-kit/#rehearse-insertion-and-removal';
const caseScrews = '4 × M2 × 5 pan head';
const hornScrews = '4 × M3 × 8 button head';
const together = (ids, offset) => Object.fromEntries(ids.map(id => [id, offset]));

// With the ankle case and fixed screws seated, move the entire shin from
// inside the leg. The long cheek travels along the same axis from outside.
// See cad/knee_access.py and the illustrated sequence in docs/fit-kit.md.
const bringShin = {visible: joined, active: shin, moves: together(shin, [0, -84, 0])};
const bringCheek = {visible: [...joined, 'cheek'], active: ['cheek'], moves: {cheek: [0, 75, 0]}};

const kneeSteps = [
  {
    id: 'knee-overview', title: 'Plate 1 · Prepare the thigh trial',
    prints: plateOne,
    brief: 'Start with the thigh and two rails. Save the shin, long side plate and third servo for Plate 2.',
    hardware: '3 black PAHT-CF prints · 2 STS3250-C002 servos · 12 M2 × 5 pan heads · #0 cross-head driver',
    actions: [
      'Disconnect the battery, bench supply and servo bus. Keep covers and adjacent joints clear.',
      'Keep the drive horn on the hip yaw case. Keep both horns and centre screws on the knee case.',
      'Use your recorded measurements. Check plug clearance, case threads and at least 3 mm of usable screw depth.',
      'Match the thigh and two rail files to one fit_only.json report. Set out four hip screws and eight knee screws.',
    ],
    checks: ['All power and bus cables are disconnected.', 'The measured cases, horns and screws match the fit kit.'],
    stop: 'Keep the prints unloaded. Skip glue, inserts, threadlocker and final tightening. Never reuse trial parts in a working robot.',
    visible: firstTray, active: firstTray, overview: true, eye: [1, 0.55, 0.4],
    moves: {thigh: [0, 0, 0], hip: [0, 0, 60], knee: [0, 72, 0], rails: [0, 130, 0]},
    ref: '../fit-kit/#prepare-one-set',
  },
  {
    id: 'knee-plate-1', title: 'Plate 1 · Thigh and rails',
    prints: plateOne,
    brief: 'Identify the two removable rails before fitting the knee servo.',
    hardware: 'Left thigh · left knee plus · left knee minus',
    actions: [
      'Use black PAHT-CF, dried per the spool instructions, with a hardened nozzle.',
      'Keep the supplied orientation. Use millimetres at 100% scale. Preview the three pieces with solid walls using enough perimeters or 100% infill.',
      'Match left_knee_plus to the front and left_knee_minus to the rear. Keep them separate as you lift them off the bed.',
      'Inspect the tabs, bores and rail bearing faces. Leave both rails off for case insertion.',
    ],
    checks: ['The two rails are identified.', 'The sleeve and tabs are clear and intact.'],
    stop: 'The standard one-piece knee sleeve traps the servo. Do not force it through the tabs.',
    visible: ['thigh', 'rails'], active: ['rails'], moves: {rails: [0, 46, 0]}, eye: outer, overview: true,
    ref: '../fit-kit/#prepare-one-set',
  },
  {
    id: 'hip-yaw', title: 'Seat the hip yaw servo',
    brief: 'Start at the top of the loose thigh while the lower sleeve is still empty.',
    hardware: '1 STS3250-C002 · drive horn',
    actions: [
      'Support the thigh with the hip opening up. Align the drive horn above that opening.',
      'Lower the unplugged case straight into the seat. Watch the raised end and the label as they pass the rim.',
    ],
    checks: ['The case clears the rim without bending a tab.', 'All four fixed holes line up.'],
    stop: 'Stop for resistance. The nominal case entry allowance is just 0.10 mm per side.',
    visible: ['thigh', 'hip'], active: ['hip'], eye: [0.85, 1, 0.83],
  },
  {
    id: 'hip-screws', title: 'Check the hip screw paths',
    brief: 'Check access from below while the knee sleeve is empty.',
    hardware: caseScrews + ' · #0 cross-head driver',
    actions: [
      'Test each screw through its fixed tab. A nominal 2.2 mm tab leaves 2.8 mm of screw in the servo.',
      'Test that the driver reaches the head, turns and comes back out. The CAD assumes a 3 mm shaft.',
    ],
    checks: ['All four screws start without forcing.', 'The driver clears the sleeve.'],
    stop: 'Leave the heads loose. Stop if a screw bottoms out or the plastic distorts.',
    visible: thigh, active: ['hip_screws'], focus: ['hip', 'hip_screws'], eye: [0.38, 0.72, -1],
    ref: '../assembly/#before-printing',
  },
  {
    id: 'knee-case', title: 'Slide in the knee servo',
    brief: 'The drive horn faces the outside of the left leg. The follower is the second horn on the inside.',
    hardware: '1 STS3250-C002 · drive and follower horns',
    actions: [
      'Keep the drive side open with both rails removed. Align the servo shaft with the opening at the bottom of the thigh.',
      'Bring the case in from the outside, follower first. Check the label, both horns and the follower centre screw as it seats.',
    ],
    checks: ['Both horns clear the sleeve.', 'The case rests against its seats without rocking.'],
    stop: 'Do not pry the sleeve apart or remove the horns to clear a trapped case.',
    visible: [...thigh, 'knee'], active: ['knee'], eye: [1, 0.6, 0.4],
  },
  {
    id: 'knee-fixed', title: 'Check the fixed knee tabs',
    brief: 'Use the four fixed holes on the follower side before closing the drive side.',
    hardware: caseScrews,
    actions: [
      'Support the loose case. Offer each screw straight through its fixed tab and start it gently.',
      'Check the driver angle and record the actual screw engagement. Leave the screws loose.',
    ],
    checks: ['All four holes align.', 'The case sits flat without screw tension.'],
    visible: [...thigh, 'knee', 'knee_fixed'], active: ['knee_fixed'],
    focus: ['knee', 'knee_fixed'], eye: [0.27, -1, 0.24],
  },
  {
    id: 'knee-rails', title: 'Fit the two knee rails',
    brief: 'The removable rails close the drive side after the case is seated.',
    hardware: 'Forward rail (+) · rear rail (−)',
    actions: [
      'Bring both rails in from the drive side. Match the forward and rear slots to their respective rails.',
      'Check each end. The CAD leaves 0.20 mm per end. Feel for rocking and inspect the bearing faces for uneven contact.',
    ],
    checks: ['Both rails sit flat on their own.', 'Two holes on each rail align with the case.'],
    stop: 'Never pull a misaligned rail into place with its screws.',
    visible: [...thigh, 'knee', 'knee_fixed', 'rails'], active: ['rails'],
    focus: ['knee', 'rails'], eye: outer,
  },
  {
    id: 'knee-drive', title: 'Verify the first print',
    brief: 'Test both rails, reverse the entire thigh trial, then repeat the loose fit if both cases came out cleanly.',
    hardware: caseScrews + ' · 2 per rail · 12 thigh screws in total',
    actions: [
      'Try the two screws in each rail. Check that the driver can engage, turn and withdraw at all four heads.',
      'Test removal in reverse. Remove the rails before the knee case, then remove the hip case last.',
      'Record any marks on the case or tabs. If the checks pass, repeat the loose fit before joining the shin.',
    ],
    checks: ['All 12 thigh screw positions are accessible.', 'Both cases come out without flexing the print.'],
    stop: 'Resolve any interference before using material on Plate 2.',
    visible: knee, active: ['knee_drive'], focus: ['knee', 'rails', 'knee_drive'], eye: [0.42, 1, 0.26],
  },
  {
    id: 'knee-plate-2', title: 'Plate 2 · Shin and cheek',
    prints: ['left_shin','left_ankle_pitch_cheek'],
    brief: 'Start once the thigh comes apart freely and has been loosely reassembled. The cheek spans the knee and ankle.',
    hardware: 'Open left shin · long side plate · 1 STS3250-C002 · 8 M2 × 5 pan heads · 8 M3 × 8 button heads · 2 mm hex key',
    actions: [
      'Print the two fit-only files in black PAHT-CF at 100% scale. Use the same revision and settings as the thigh.',
      'Identify the reinforced cheek by its solid outer face and the curved recess halfway down the rear edge.',
      'Set aside the cheek. Keep both horns and centre screws on the ankle servo. Separate the eight M2 case screws from the eight M3 horn screws.',
    ],
    checks: ['The cheek has a solid face and rear recess.', 'Both pieces are free of damage at the split.'],
    stop: 'An older cheek with two triangular openings lacks the reinforcement.',
    visible: ['shin', 'ankle', 'cheek'], active: ['ankle', 'cheek'], moves: {ankle: [0, 64, 0], cheek: [0, 125, 0]}, eye: [-1, 0.84, 0.3],
    overview: true, ref: '../fit-kit/#prepare-one-set',
  },
  {
    id: 'ankle-case', title: 'Seat the ankle pitch servo',
    brief: 'Work on the open shin by itself. Keep the long cheek off.',
    hardware: '1 STS3250-C002 · drive and follower horns',
    actions: [
      'Align the ankle case at the bottom of the open shin. Its drive horn faces out like the knee drive horn.',
      'Slide the unplugged case in from the drive side. Support it as the label and follower pass through the opening.',
    ],
    checks: ['The ankle case seats without force.', 'The four fixed holes line up.'],
    visible: ['shin', 'ankle'], active: ['ankle'], eye: [1, 0.58, 0.38],
  },
  {
    id: 'ankle-fixed', title: 'Check the inner ankle tabs',
    brief: 'Only the four fixed-side ankle screws belong in this subassembly.',
    hardware: caseScrews,
    actions: [
      'Offer the screws from the follower side. Check each head and the clearance behind the driver.',
      'Support the open shin and the case together. Keep the other four ankle screws aside until the cheek is fitted.',
    ],
    checks: ['The four inner screws start freely.', 'The outer ankle face is clear.'],
    visible: shin, active: ['ankle_fixed'], focus: ['ankle', 'ankle_fixed'], eye: [0.35, -1, 0.22],
  },
  {
    id: 'shin-entry', title: 'Meet the knee from inside',
    brief: 'The ankle servo and its four screws travel with the open shin.',
    hardware: 'Supported thigh · open shin with ankle case',
    actions: [
      'Support the thigh and shin separately with the leg straight. Line up the fixed shin plate with the knee follower on the inside of the left leg.',
      'Slide the open shin sideways along the knee shaft. Keep the plate square while the follower centre screw enters its recess.',
    ],
    checks: ['The inner plate seats without side pressure.', 'The centre screw clears the recess.'],
    stop: 'A closed shin slid up the leg catches the follower centre screw. Keep the cheek off.',
    ...bringShin, eye: [1, -0.49, 0.26],
  },
  {
    id: 'cheek-entry', title: 'Close the outer cheek',
    brief: 'The plate has to meet the knee drive horn and the ankle case at the same time.',
    hardware: '1 reinforced ankle pitch cheek',
    actions: [
      'Keep both sections supported. Bring the cheek in from the outside along the knee shaft, opposite the previous movement.',
      'Watch the upper hub and the lower ankle tabs together. Check the split for rocking and the edges for lead clearance.',
    ],
    checks: ['Both ends make contact together.', 'The split stays flat without the screws.'],
    stop: 'Stop if one end lifts, the plate needs to flex or the shaft takes side load.',
    ...bringCheek, eye: [1, 0.52, 0.28],
  },
  {
    id: 'ankle-drive', title: 'Check the outer ankle screws',
    brief: 'The cheek carries the four remaining ankle case screws.',
    hardware: caseScrews,
    actions: [
      'Start each screw through the drive-side tabs. Keep both sections supported and the screws loose.',
      'Test driver access at each head and check that the plate stays flat against the case.',
    ],
    checks: ['All eight ankle screw positions align.', 'The driver can turn and withdraw.'],
    visible: closed, active: ['ankle_drive'], focus: ['ankle', 'ankle_drive'], eye: [0.4, 1, 0.3],
  },
  {
    id: 'knee-follower', title: 'Check the follower horn',
    brief: 'The inner shin plate uses the four mounting holes around the knee follower.',
    hardware: hornScrews,
    actions: [
      'Align the four M3 holes on the 14 mm circle. Leave the follower centre screw in place.',
      'Try each button head with the 2 mm hex key. Check that the follower can turn freely without rubbing or side load.',
    ],
    checks: ['All four holes align without flexing.', 'The centre screw and follower clear the plate.'],
    stop: 'Do not clamp the follower or force rotation.',
    visible: [...closed, 'horn_follower'], active: ['horn_follower'],
    focus: ['knee', 'horn_follower'], eye: [0.4, -1, 0.21],
  },
  {
    id: 'knee-horn', title: 'Check the drive horn',
    brief: 'Inspect the four outer horn screws and the space around the knee.',
    hardware: hornScrews,
    actions: [
      'Try each button head through the cheek into the drive horn. Check key engagement, turning space and withdrawal.',
      'Look for a pinched lead path or contact at the seam. Record the narrowest gap and the pose. Note any horn indexing error.',
    ],
    checks: ['Eight knee horn positions are accessible.', 'Both halves remain supported and free of binding.'],
    stop: 'Keep the joint unloaded. A clean fit cannot establish the strength of the split.',
    visible: lower, active: ['horn_drive'], focus: ['knee', 'horn_drive'], eye: [0.4, 1, 0.21],
  },
  {
    id: 'cheek-removal', title: 'Release the cheek',
    brief: 'Check disassembly with the same independent supports under the thigh and shin.',
    hardware: 'Remove 8 knee horn screws and 4 outer ankle screws',
    actions: [
      'Withdraw the four drive and four follower screws at the knee, then the outer ankle case screws. Leave the inner ankle screws in place.',
      'With these screws out as shown, slide the long cheek directly outwards. Check both ends for drag.',
    ],
    checks: ['The cheek comes off without prying.', 'The open shin stays supported.'],
    ...bringCheek, reverse: true, eye: [1, 0.52, 0.28],
  },
  {
    id: 'shin-removal', title: 'Separate and record the fit',
    brief: 'Finish the trial by reversing the mating path and checking every case for signs of contact.',
    hardware: 'Recover 20 M2 × 5 and 8 M3 × 8 screws in total',
    actions: [
      'Slide the open shin towards the inside of the leg. Free the four fixed ankle screws before taking the case out through the drive side.',
      'Remove the knee rails and remaining knee case screws. Withdraw the knee, then release the hip yaw case.',
      'Record the first contact point, smallest gap, screw engagement and any rocking. Photograph wear or cracks and keep the trial prints separate.',
    ],
    checks: ['All three cases came out without force.', 'Fit observations and any blocked tools are recorded.'],
    stop: 'Resolve any interference before the torso trial. Hold the full frame print run and powered assembly.',
    ...bringShin, reverse: true, eye: [1, -0.49, 0.26], ref: '../fit-kit/#strength-of-the-split-parts',
  },
];

const driver = '../readiness/#torso-driver-check';
const torsoFit = '../assembly/#torso-fit-trial';

// Opposite shoulder signs apply only to world Y. Both compact drivers enter
// through the same +X window before dropping onto their respective axes.
// Each waypoint is relative to the seated screw (cad/torso_fit.driver_path).
function torsoJoint(prefix, before) {
  const neck = prefix === 'neck';
  const side = prefix === 'left' ? 1 : -1;
  const name = neck ? 'Neck yaw' : side === 1 ? 'Left shoulder' : 'Right shoulder';
  const motor = neck ? 'STS3215-C018' : 'STS3250-C002';
  const screwPair = neck ? '2 case screws · M2 × 5 in CAD' : '2 × M2 × 5 pan head';
  const servo = prefix + '_servo', seats = prefix + '_seats', bench = prefix + '_bench';
  const inside = prefix + '_inside', rails = prefix + '_rails', outward = prefix + '_outward';
  const unit = [servo, seats, bench];
  const installed = [...before, ...unit];
  const fixed = [...installed, inside];
  const complete = neck ? fixed : [...fixed, rails, outward];
  const driveEye = neck ? [0.8, 0.66, 1.05] : [0.78, side, 0.52];
  const benchEye = neck ? [-0.6, 0.48, -1] : [0.62, -side, 0.45];
  const entry = {
    visible: installed, active: unit, eye: neck ? [1, 0.68, 0.48] : [1, side * 0.6, 0.4],
    moves: together(unit, neck ? [0, 0, 75] : [0, side * 76, 0]),
  };
  const start = neck ? [-60, 0, -58] : [100, -16 * side, 9];
  const bend = neck ? [0, 0, -58] : [0, -16 * side, 9];
  const axial = neck ? [0, 0, -16] : [0, -16 * side, 0];
  const steps = [
    {
      id: prefix + '-seats', title: name + ' · Pair the seats',
      brief: 'Work on the detached servo. Two loose rear seats travel into the torso with the case.',
      hardware: '1 ' + motor + ' · drive horn · 2 matching rear seats',
      actions: [
        'Find the two rear holes nearest the shaft, 8.4 mm along the case. Match one seat to each side.',
        neck ? 'With the case in its installed orientation, the plus seat goes on the robot’s right and the minus on its left.'
          : 'With the case in its installed orientation, the plus seat goes towards the back of the robot and the minus towards the front.',
        'Face the curved edges towards the shaft and run the tails along the plug positions. Check the straight edges against the case sides.',
      ],
      checks: ['Both tails point along the plugs.', 'The outer edges are flush with the case.'],
      stop: 'A rotated seat can catch in the opening. Do not glue the seats to the servo.',
      visible: [servo, seats], active: [seats], eye: benchEye,
    },
    {
      id: prefix + '-bench', title: name + ' · Bench screws',
      brief: 'The torso would block these two screws. Check them before the case enters the frame.',
      hardware: screwPair + ' · loose rear seats',
      actions: [
        ...(neck ? ['Check the STS3215 case first. It may take its own PA2.0 self-tappers. Verify head clearance and usable depth before starting either screw.'] : []),
        'Hold each seat flat and start the screw through it into the near pair of rear holes. Leave the farther pair open.',
        'Check that each head bears on its seat without twisting the tail. Keep both screws and seats on the case for entry.',
      ],
      checks: ['Both seats stay aligned.', 'The farther rear holes are clear.'],
      stop: neck ? 'Do not force M2 machine screws into a case made for self-tappers.'
        : 'Stop if a seat rocks, twists or moves outside the case width.',
      visible: unit, active: [bench], eye: benchEye,
    },
    {
      id: prefix + '-entry', title: name + ' · Seat the case',
      brief: neck ? 'The neck enters from above after both shoulder trials.' : 'Keep the shoulder rails out until the inner screws have been checked.',
      hardware: motor + ' with 2 rear seats and 2 bench screws',
      actions: [
        neck ? 'Support the torso and lower the case through the top opening, drive horn up.'
          : 'Support the torso. Slide the case in from the robot’s ' + prefix + ' side, drive horn facing out.',
        'Watch both heads enter their pockets. The model allows a 4 mm head in a 4.6 mm opening. Check that both tails land flat on the fixed ledges.',
      ],
      checks: ['The case enters with both seats attached.', 'Both heads clear their pockets and the tails stay flat.'],
      stop: 'If a head catches, withdraw the assembly and check seat alignment. Never pry the sleeve open.',
      ...entry,
    },
    {
      id: prefix + '-inside', title: name + ' · Inner screws',
      brief: 'The two farther rear holes sit 32.9 mm along the case. The screw heads rest on fixed tabs.',
      hardware: screwPair + ' · compact driver',
      actions: [
        'Try one screw at a time. The green driver traces the selected route. Keep the head 16 mm back from its seated position along the screw axis.',
        neck ? 'Enter through the lower rear opening, 42 mm below that starting level. Lift the screw 42 mm into line, then advance upwards to the tab.'
          : 'Enter the front battery window 9 mm above the screw axis. Drop the screw 9 mm into line, then advance outwards to the tab.',
        'Check engagement, turning space and withdrawal. Record any contact with the grip, fingers or holder.',
      ],
      checks: ['Both screws can be presented to the fixed tabs.', 'The actual driver can turn and come out.'],
      stop: 'Do not drill the frame or force the tool. The model omits fingers and screw retention on the bit.',
      visible: fixed, active: [inside], focus: [servo, inside], moves: {[inside]: [start, bend, axial]},
      eye: neck ? [-1, 0.64, -0.54] : [0.72, -1.05 * side, 0.45], ref: driver,
    },
  ];
  if (!neck) steps.push(
    {
      id: prefix + '-rails', title: name + ' · Fit the rails',
      brief: 'Close the drive side only after proving access to both inner screws.',
      hardware: '2 ' + prefix + ' shoulder pitch rails · plus and minus',
      actions: [
        'Keep the case supported. Fit both rails from the drive side with the plus rail towards the back of the robot and the minus towards the front.',
        'Check that both rest along the sleeve and the two holes on each align with the servo.',
      ],
      checks: ['The rails seat without pressure.', 'All four case holes line up.'],
      stop: 'Do not pull the rails into place with the screws.',
      visible: [...fixed, rails], active: [rails], focus: [servo, rails], eye: driveEye,
    },
    {
      id: prefix + '-outward', title: name + ' · Outer screws',
      brief: 'Check the four drive-side screws while the adjacent shoulder bracket is off.',
      hardware: caseScrews + ' · 2 per rail · 8 case screws per shoulder',
      actions: [
        'Test the four outer screw positions. Keep fasteners loose and check that neither rail lifts.',
        'Confirm the driver can engage, turn and withdraw at both ends of each rail.',
      ],
      checks: ['All eight case screw positions are accounted for.', 'The rails remain flat.'],
      visible: complete, active: [outward], focus: [servo, rails, outward], eye: driveEye,
    },
  );
  const remove = {
    id: prefix + '-removal', title: name + ' · Withdraw the case',
    brief: 'Keep both bench screws and rear seats on the case until it clears the torso.',
    hardware: neck ? '4 case screw positions · no neck rails' : '8 M2 × 5 positions · 2 removable rails',
    actions: [
      ...(neck ? [] : ['Remove the four outward screws and both rails while supporting the servo.']),
      'Withdraw the two inner screws along the reverse driver path. Only the two bench screws remain on this case in the view.',
      'Slide the case back out through the drive opening. Remove the seat pair on the bench and check for wear or broken edges.',
    ],
    checks: ['The case and both rear seats came out together.', 'Wear, rocking and tool clearance are recorded.'],
    stop: prefix === 'left' ? 'Keep these parts separate. Fit checks cannot certify strength or clear the robot for power.'
      : 'Stop for a trapped head, a twisted seat or any need to pry.',
    ...entry, reverse: true,
  };
  return {steps, complete, remove};
}

const left = torsoJoint('left', ['torso']);
const right = torsoJoint('right', left.complete);
const neck = torsoJoint('neck', right.complete);
const torsoPrints = ['torso', 'left_rails', 'right_rails', 'left_seats', 'right_seats', 'neck_seats'];
const torsoSteps = [
  {
    id: 'torso-overview', title: 'Plate 3 · Lay out the torso trial',
    brief: 'After the knee fit check, rehearse the two shoulder pitch mounts and the neck yaw mount in the alternate torso.',
    hardware: '11 black PAHT-CF prints · 2 STS3250-C002 · 1 STS3215-C018 · 20 case screws (M2 × 5 in CAD)',
    actions: [
      'Keep the torso supported, unplugged and separate from the pack, boards, switch, wiring, covers and adjacent joints.',
      'Use one fit_only.json set. Print the trial frame, four shoulder rails and six rear seats at 100% scale in millimetres.',
      'Sort the seats by joint and sign. Start with the left shoulder, then the right, then the neck.',
      'Measure your compact driver. The CAD assumes a 28 mm tool with 9 mm of exposed 3 mm shaft and a 19 mm grip of 10 mm diameter.',
    ],
    checks: ['All 11 pieces match the alternate torso.', 'I checked the actual grip, holder and shaft against the trial envelope.'],
    stop: 'A 15 mm grip failed both shoulder checks in CAD. Review different tool dimensions before testing.',
    visible: torsoPrints, active: torsoPrints, overview: true, eye: [1, 0.52, 0.54],
    moves: {torso: [0, 0, 0], left_rails: [0, 102, 0], right_rails: [0, -102, 0],
      left_seats: [0, 75, 0], right_seats: [0, -75, 0], neck_seats: [0, 0, 94]},
  },
  ...left.steps, ...right.steps, ...neck.steps,
  neck.remove, right.remove, left.remove,
];

function phaseSteps(steps, phase, ref) {
  return steps.map(step => ({phase, ref, start: step.reverse ? 0 : 1, ...step}));
}

export const trials = [
  ...phaseSteps(kneeSteps, 'knee', fit),
  ...phaseSteps(torsoSteps, 'torso', torsoFit),
];
