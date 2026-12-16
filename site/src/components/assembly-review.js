import { assembly } from '../model/design.js';

// The hardware sheet groups parts into 18 drawings. The 3D viewer combines
// related parts and splits the torso across four separate fitting stages.
const notes = [
  ['Pelvis', [1], 'The waist servo sits in front of the IMU. Its case and rear screws need to clear the IMU cable. Both hip roll cases are trapped by the standard sleeves.', '#before-printing', 'Servo measurements'],
  ['Hip roll brackets', [2], 'The empty brackets leave both hip roll horns accessible. The hip pitch servos occupy that space later in the proposed sequence.', '#off-robot-fit-sequence', 'Fit sequence'],
  ['Hip pitch brackets', [2], 'These brackets connect the hip yaw horns on the loose thighs to the hip pitch horns. The order matters for tool access.', '#off-robot-fit-sequence', 'Fit sequence'],
  ['Thighs', [2], 'The hip yaw case precedes the knee case in each thigh. The standard knee sleeve blocks insertion even without the horns.', '../fit-kit/', 'Unpowered knee trial'],
  ['Shins', [2], 'The closed shin catches the knee follower screw. The alternate trial separates the fixed plate and the outer cheek so they can approach from opposite sides.', '../fit-kit/#rehearse-insertion-and-removal', 'Split knee trial'],
  ['Ankle brackets', [2], 'The ankle roll brackets connect each foot to the ankle pitch horns. The shin obstructs access to the foot screws once joined.', '#off-robot-fit-sequence', 'Fit sequence'],
  ['Feet and soles', [2], 'A straight tool cannot reach the two lower ankle roll follower screws. The side entry shown in the trial still needs a physical fit check.', '#trial-key-routes', 'Key access trial'],
  ['Torso and electronics', [3, 4, 5, 6], 'The standard torso blocks six screws. The 3D views separate the rear bay, waist joint, computer and disconnected pack. The alternate torso trial excludes the electronics.', '#torso-fit-trial', 'Unpowered torso trial'],
  ['Shoulder brackets', [7], 'The shoulder pitch screws face into the empty shoulder roll sleeves. The proposed tool path needs that space before the roll servos go in.', '#trial-key-routes', 'Key access trial'],
  ['Shoulder yokes', [7], 'Each yoke connects the shoulder yaw horn to the roll horns. The lead runs behind the yoke, close to a screw head.', '#wiring', 'Shoulder cable route'],
  ['Upper arms', [7], 'Each upper arm houses the shoulder yaw and elbow servos. Four inward-facing screws per arm need the alternate access ports.', '../readiness/#straight-driver-access', 'Tool clearance'],
  ['Forearms', [7], 'The wrist case sits in the forearm. The fixed cuff and the rotating palm cuff leave a gap for the gripper lead.', '#shells', 'Wrist clearance'],
  ['Palms and jaws', [7], 'The palm attaches to the wrist horn before the gripper case occupies the space. The moving jaw misses the strength target at full stall.', '../readiness/#load-limits-to-verify', 'Gripper load limits'],
  ['Neck yoke', [7], 'The yoke connects the neck yaw horn on the torso to the pitch joint in the head. The camera ribbon also passes through this space.', '#wiring', 'Camera cable route'],
  ['Head frame', [7], 'The head frame carries the pitch servo and camera. The ribbon needs enough slack to follow neck movement without pulling on its connectors.', '../readiness/#interfaces-and-wiring', 'Ribbon clearance'],
  ['Limb shells', [8], 'The first leg covers start at the thighs. The pelvis and hip brackets stay exposed. The moving cuffs need clearance at the wrists.', '#shells', 'Cover clearances'],
  ['Torso shells', [8], 'The abdomen panels sit below the chest covers. The rear cover has openings for the two eye bolts. The restraint attachment still needs independent validation.', '../readiness/#load-limits-to-verify', 'Load limits'],
  ['Head shells', [8], 'The visor enters the front shell from inside. The side caps sit in the rear shell. Camera framing and cable clearance remain open checks.', '#shells', 'Shell attachments'],
];

export function assemblyReview(markdown) {
  const table = markdown.match(/^\| Step \| Parts \| Hardware \|(?:\r?\n\|[^\n]+\|)+/m)?.[0] ?? '';
  const rows = [...table.matchAll(/^\|\s*(\d+)\s*\|[^|\n]+\|([^|\n]+)\|\s*$/gm)];
  if (rows.length !== notes.length) throw new Error('Update the assembly review to match the hardware table.');
  return notes.map(([name, stages, note, href, link], index) => {
    const [, number, hardware] = rows[index];
    if (Number(number) !== index + 1) throw new Error(`Missing hardware step ${index + 1}`);
    return {
      name, note, href, link, number,
      hardware: hardware.trim().replaceAll(' x ', ' × ').replaceAll('; ', ', '),
      views: stages.map(stage => ({title: assembly[stage - 1].t, hash: `#tab=assembly&step=${stage}`})),
    };
  });
}
