// These are bench inventories, not a shopping list. The fit kit uses different
// prints from the standard make/* parts. Only the material and purchased parts
// map to the shared checklist. Hardware comes from one mixed kit.
const carbon = use => ({id:'buy/filament-pa-cf', qty:null, use});
const screws = use => ({id:'buy/hardware', qty:null, use});
const sts3250 = (qty, use) => ({id:'buy/sts3250', qty, use});
const sts3215 = use => ({id:'buy/sts3215', qty:1, use});
const kit = (prints, ...items) => ({prints, items});

const thigh = ['left_thigh'];
const plateOne = [...thigh, 'left_knee_plus', 'left_knee_minus'];
const shin = ['left_shin'];
const plateTwo = [...shin, 'left_ankle_pitch_cheek'];
const kneePrints = [...plateOne, ...plateTwo];

const phaseItems = {
  knee: [
    carbon('Black PAHT-CF for five trial prints. Print the thigh and two rails first, then the shin and side plate after the removal check.'),
    sts3250(3, 'Use two for hip yaw and knee on Plate 1. Add the ankle pitch servo on Plate 2.'),
    screws('20 M2 × 5 pan heads for the cases (4 hip, 8 knee, 8 ankle) and 8 M3 × 8 button heads for the knee horns (4 per horn). Reuse the same screws for the refit.'),
  ],
  torso: [
    carbon('Black PAHT-CF for the open torso, four shoulder rails and six rear seats.'),
    sts3250(2, 'One per shoulder pitch joint. Reuse two undamaged units from the knee trial.'),
    sts3215('Neck yaw. Check the case thread, head clearance and depth before choosing the four screws. Some cases use PA2.0 self-tappers.'),
    screws('20 case positions. Use 16 M2 × 5 pan heads for the shoulders (8 per side) and 4 matching neck screws. The CAD models M2 × 5 for the neck.'),
  ],
};

const steps = {
  'knee-overview': kit(plateOne,
    carbon('Black PAHT-CF for the thigh and two rails only. Leave the shin and cheek for Plate 2.'),
    sts3250(2, 'Hip yaw with the drive horn and knee with both horns. Use your recorded dimensions and check plug clearance.'),
    screws('12 M2 × 5 pan heads. Set aside 4 for hip yaw and 8 for the knee. Verify the thread and at least 3 mm of usable depth.')),
  'knee-plate-1': kit(plateOne,
    carbon('Print the black PAHT-CF thigh, front rail (+) and rear rail (−) once each. Keep the rails separate.')),
  'hip-yaw': kit(thigh,
    sts3250(1, 'Hip yaw, drive horn up. The knee opening must stay empty.')),
  'hip-screws': kit(thigh,
    sts3250(1, 'Hip yaw case already seated in the thigh.'),
    screws('4 M2 × 5 pan heads through the fixed tabs. Use the #0 cross-head driver from below.')),
  'knee-case': kit(thigh,
    sts3250(1, 'Knee servo with both horns and centre screws in place. Insert follower first with both rails off.')),
  'knee-fixed': kit(thigh,
    sts3250(1, 'Support the seated knee case.'),
    screws('4 M2 × 5 pan heads for the inner fixed tabs on the follower side.')),
  'knee-rails': kit(plateOne,
    sts3250(1, 'Knee case already in place. Check both rails on the drive side before adding screws.')),
  'knee-drive': kit(plateOne,
    sts3250(2, 'Remove the knee case first, then hip yaw. Refit the same pair in reverse order if both come out freely.'),
    screws('4 M2 × 5 pan heads for the rails (2 per rail). Recover and reuse all 12 thigh screws, including the 8 already fitted.')),
  'knee-plate-2': kit(plateTwo,
    carbon('Print the open shin and reinforced side plate in black PAHT-CF after Plate 1 passes.'),
    sts3250(1, 'Add the ankle pitch servo with both horns and centre screws attached.'),
    screws('8 M2 × 5 pan heads for the ankle case and 8 M3 × 8 button heads for the knee horns. Use a 2 mm hex key on the button heads.')),
  'ankle-case': kit(shin,
    sts3250(1, 'Ankle pitch, drive horn facing out. Leave the cheek off the shin.')),
  'ankle-fixed': kit(shin,
    sts3250(1, 'Support the ankle pitch case in the open shin.'),
    screws('4 M2 × 5 pan heads through the inner tabs. Reserve the other 4 for the outer cheek.')),
  'shin-entry': kit([...plateOne, ...shin],
    sts3250(3, 'Hip yaw and knee are in the thigh. Move the ankle servo with the shin onto the knee follower.'),
    screws('16 M2 × 5 pan heads already fitted (12 in the thigh and 4 in the shin). Add none here.')),
  'cheek-entry': kit(plateTwo,
    sts3250(2, 'Match the cheek to the fitted knee drive horn and ankle case together. Check contact before fitting screws.')),
  'ankle-drive': kit(plateTwo,
    sts3250(1, 'Ankle case already in the shin. Keep the side plate supported.'),
    screws('4 remaining M2 × 5 pan heads through the outer tabs. This brings the ankle to 8 screws.')),
  'knee-follower': kit(shin,
    sts3250(1, 'Knee follower horn already fitted. Leave the centre screw in place.'),
    screws('4 M3 × 8 button heads through the inner shin plate on the 14 mm circle. Use the 2 mm hex key.')),
  'knee-horn': kit(['left_ankle_pitch_cheek'],
    sts3250(1, 'Knee drive horn already fitted. Check lead clearance.'),
    screws('4 M3 × 8 button heads through the outer cheek. With the 4 follower screws this completes the 8 horn positions.')),
  'cheek-removal': kit(plateTwo,
    sts3250(2, 'Keep the knee and ankle servos supported as the cheek comes off.'),
    screws('Recover 8 M3 × 8 button heads from the two knee horns, then 4 M2 × 5 pan heads from the outer ankle tabs. Leave the inner screws in place.')),
  'shin-removal': kit(kneePrints,
    sts3250(3, 'Recover ankle pitch, knee, then hip yaw. Inspect all three cases.'),
    screws('Recover the last 16 M2 × 5 pan heads. Together with the screws from the cheek step, count 20 M2 × 5 and 8 M3 × 8.')),
};

// Seat names follow cad.torso_fit.seat_names. The signs are in servo axes,
// so their physical locations change between a shoulder and the neck.
const torsoPrints = ['torso'];
for (const side of ['left', 'right', 'neck']) {
  const neck = side === 'neck';
  const joint = neck ? 'neck_yaw' : side + '_shoulder_pitch';
  const seats = ['seat_' + joint + '_minus', 'seat_' + joint + '_plus'];
  const rails = neck ? [] : [joint + '_plus', joint + '_minus'];
  const fitted = ['torso', ...seats];
  const unit = [...fitted, ...rails];
  torsoPrints.push(...rails, ...seats);

  const motor = neck ? sts3215 : use => sts3250(1, use);
  const name = neck ? 'Neck yaw' : side === 'left' ? 'Left shoulder pitch' : 'Right shoulder pitch';
  const pair = neck ? '2 matching neck screws' : '2 M2 × 5 pan heads';
  steps[side + '-seats'] = kit(seats,
    motor(name + ' with drive horn. Match the rear seats ' + (neck
      ? 'to the robot’s left (−) and right (+).'
      : 'to the front (−) and rear (+).')));
  steps[side + '-bench'] = kit(seats,
    motor(name + ' on the bench. Keep both seats flat.'),
    screws(pair + ' through the seats 8.4 mm from the shaft.' + (neck
      ? ' Verify the thread first. Never force M2 into a case made for PA2.0 self-tappers.' : '')));
  steps[side + '-entry'] = kit(fitted,
    motor(name + ' with both seats attached.'),
    screws(pair + ' already fitted on the bench. Keep both attached during insertion.'));
  steps[side + '-inside'] = kit(fitted,
    motor(name + ' in its sleeve. Keep the two bench screws in place.'),
    screws(pair + ' through the fixed tabs 32.9 mm from the shaft. Use the compact driver.'));
  if (!neck) {
    steps[side + '-rails'] = kit(['torso', ...rails],
      motor(name + ' already seated. Fit the rear (+) and front (−) rails before adding screws.'));
    steps[side + '-outward'] = kit(['torso', ...rails],
      motor(name + ' with 4 rear screws already fitted.'),
      screws('4 M2 × 5 pan heads, 2 per drive rail. This shoulder now has 8 case screws.'));
  }
  steps[side + '-removal'] = kit(unit,
    motor(name + '. Withdraw the case with both seats attached.'),
    screws(neck
      ? 'Recover 4 neck screws. Remove the 2 inner screws first and the 2 seat screws on the bench.'
      : 'Recover 8 M2 × 5 pan heads. Remove 4 rail screws, then 2 inner screws. Remove the 2 seat screws on the bench.'));
}
steps['torso-overview'] = kit(torsoPrints, ...phaseItems.torso);

export function trialBom(step) {
  return steps[step.id].items;
}

export function trialPrints(step) {
  return steps[step.id].prints;
}

export function trialPhaseBom(phaseId) {
  return phaseItems[phaseId];
}
