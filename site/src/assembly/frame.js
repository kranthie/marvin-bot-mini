// Drawing numbers track the hardware table. The review points flag where a
// loose subassembly has to be prepared before the preceding drawing can close.
const reviews = [
  {
    eye: [1, 0.65, 1.2],
    actions: [
      'Separate the pelvis parts. Find the IMU recess on the inside of the rear wall. Its orientation and cable route need recording before the waist case could cover it.',
      'Find the four waist yaw screws and the eight screws on each hip roll case. Check where the sleeve walls surround the cases.',
    ],
    checks: ['I found the IMU lead exit and the rear screws that could pinch the lead.', 'I identified both trapped hip cases.'],
    stop: 'The standard frame traps 21 servo cases. These 18 drawings are for review only. Keep the full build and power-up on hold.',
  },
  {
    eye: [1, 0.85, 0.45],
    actions: [
      'Start with the robot’s left hip. Follow the front drive plate and rear follower plate to the two hip roll horns. Each plate has four M3 screws.',
      'Trace the space a driver would need with the bracket empty. The pitch case and its M2 screws come later. Compare the right bracket in the mirrored position.',
    ],
    checks: ['I can distinguish the roll horn fasteners from the pitch case screws on each side.'],
  },
  {
    eye: [0.65, 1, -0.72],
    actions: [
      'Look underneath for the four holes facing the thigh. These meet the yaw horn on the loose thigh in drawing 4.',
      'Find the other eight positions on the two side plates. The proposed sequence joins these to the pitch horns after the yaw joint is secured.',
    ],
    checks: ['I identified the four yaw positions and eight pitch positions on each bracket.'],
  },
  {
    eye: [0.8, 1, 0.25],
    actions: [
      'Follow the loose thigh down from the four hip yaw case screws to the eight knee case screws. The upper case comes first in the access study.',
      'Compare this continuous knee sleeve with the removable rails in the knee trial. Look for a path for the rigid case and its plugs in both directions.',
    ],
    checks: ['I found the closed wall that prevents the knee case from sliding into place.'],
    stop: 'Only the separate knee trial has removable rails. A successful trial does not clear the standard thigh.',
  },
  {
    eye: [-0.7, 1, 0.4],
    actions: [
      'Find the ankle pitch case at the lower end. The proposed sequence seats it while the upper knee joint is open.',
      'Rotate around the knee to compare the inward follower plate and the outward drive plate. The split trial brings the fixed plate in from inside the leg, then the loose cheek from outside.',
    ],
    checks: ['I located the follower centre screw that blocks the closed shin.'],
    stop: 'Do not flex the closed plates over the knee. Review the split trial separately.',
  },
  {
    eye: [0.9, 1, -0.6],
    actions: [
      'Identify the front and rear horns of the roll case in the loose ankle bracket. These face the foot plates in drawing 7.',
      'Compare them with the pair of pitch plates at the shin. The foot needs access to the roll horns before those pitch plates close around the shin.',
    ],
    checks: ['I can trace the foot-to-roll joint and the later bracket-to-pitch joint on both legs.'],
  },
  {
    eye: [-1, 0.72, -0.5],
    actions: [
      'Compare the bare foot and the separate TPU sole. Locate the M3 × 8 drive screws at the front and the shorter M3 × 6 follower screws at the rear.',
      'Look down from above at the lowest follower screw. The trial assumes the shin is absent and a 27 mm short leg on the L key, measured to the long arm’s centreline.',
    ],
    checks: ['I identified the two lower screws that a straight driver cannot reach.'],
    stop: 'The side-entry key route still needs a physical test. Keep soles loose and adhesive out of the fit trials.',
  },
  {
    eye: [-1, 0.7, 0.45],
    brief: 'This is the standard torso. The separate torso trial checks shoulder and neck access with all electronics removed. Here the equipment shows the space needed behind and ahead of the waist.',
    actions: [
      'Find the left shoulder pitch, right shoulder pitch and neck yaw cases in that order. Six case screws are blocked in this frame. Compare the alternate rear seats in the torso trial.',
      'Inspect the rear window. The loose switch block needs the upper pocket. The upper adapter and power board enter 11.5 mm below their seats, then rise. Both leg adapters enter directly.',
      'The bezel gives access to the upper board screws before the switch closes it. Find the four longer M3 screws at the waist hub and the space for a cable loop below the boards.',
      'At the front, find the Jetson envelope, USB window on the robot’s left and IMU window on its right. The disconnected pack sits on the chest ledge last, with both straps around the posts.',
    ],
    checks: ['I located the blocked case screws and the rear board access window.', 'I found the computer bay, pack ledge and both side windows.'],
    stop: 'The computer and board screws appear in the hardware list only. The switch latch, plugs and strap thickness still need real clearance checks. Keep the pack disconnected.',
  },
  {
    eye: [0.8, 1, 0.65],
    actions: [
      'Find the four M3 × 6 pitch screws per side. The empty bracket leaves a path through the shoulder roll sleeve before the roll case occupies it.',
      'Compare that opening with the proposed 19.5 mm short leg of the L key. The driver needs room to enter sideways, turn through 60° and withdraw.',
    ],
    checks: ['I located the pitch screw heads behind each roll case.'],
    stop: 'The modeled side entry has very little margin. A real key and fastener still need a separate fit check.',
  },
  {
    eye: [1, 0.65, -0.72],
    actions: [
      'Locate the lower plate for the yaw horn on the loose upper arm in drawing 11. The assembly study joins that plate first.',
      'Trace the green lead past the rear screw heads. Toggle Wiring to compare the clearance. The roll plates meet the shoulder after the forearm and elbow are together.',
    ],
    checks: ['I identified the last joint in the arm sequence and the screw beside the lead.'],
  },
  {
    eye: [-0.65, 1, 0.45],
    actions: [
      'Find the shoulder yaw case at the top and the elbow case below. Follow a driver toward the yaw screws through the space the elbow case will occupy.',
      'Compare this solid wall with the alternate port trial. Even with the elbow absent, the standard wall obstructs the inward-facing screws.',
    ],
    checks: ['I found the four blocked case screw positions per arm.'],
    stop: 'The proposed access ports belong only to the separate trial.',
  },
  {
    eye: [1, 0.85, -0.5],
    actions: [
      'Trace the wrist case inside the loose forearm. The wrist horn needs access for the palm in drawing 13 before the forearm joins the elbow.',
      'At the elbow compare the M3 × 6 drive hardware with the M3 × 8 follower hardware. Follow the gripper lead exit toward the palm.',
    ],
    checks: ['I located both elbow plates and the lead exit beside the wrist.'],
  },
  {
    eye: [0.85, 1, -0.4],
    actions: [
      'Identify the wrist plate at the top of the palm. Its four screws need access before the gripper case and then the moving jaw fill the opening.',
      'Inspect the fixed and moving finger faces. Each TPU pad is centred across its face and ends 1 mm back from the tip.',
    ],
    checks: ['I found the wrist fasteners, jaw pivot and both pad faces on each hand.'],
    stop: 'The moving jaw falls short of the strength target at full stall. Do not load the grip.',
  },
  {
    eye: [-0.6, 1, 0.85],
    actions: [
      'Find the four screws facing down toward the neck yaw horn. This connection precedes the head in the proposed sequence.',
      'Trace the two upright plates around the opening for the camera ribbon. The eight side screws meet the pitch horns after the pitch case is seated in the head frame.',
    ],
    checks: ['I identified the yaw plate, both pitch plates and the ribbon passage.'],
  },
  {
    eye: [1, -0.85, 0.38],
    actions: [
      'Locate the neck pitch case inside the head frame and compare the two horns with the yoke below. Find the camera envelope behind the lens opening.',
      'Follow the intended ribbon path through the yoke toward CAM1 on the Jetson’s top edge, nearest its ports. Both neck axes need slack without a sharp fold.',
    ],
    checks: ['I located the camera plate and both edges of the ribbon passage.'],
    stop: 'The camera is shown as an envelope. Its two screws are listed only. Cable clearance needs physical verification.',
  },
  {
    eye: [1, 0.8, 0.12],
    actions: [
      'Compare the thigh and shin fronts with their rear pieces. The fronts precede the backs. Find the toe and heel caps and the exposed hip brackets above.',
      'Trace the shoulder cap around the yoke and the forearm cuff toward the moving palm cuff. Check the gap for the gripper lead and the space between the hand and hip.',
    ],
    checks: ['I found both cuff gaps and the shoulder cable clearances.', 'I verified that the pelvis and hips remain uncovered.'],
    stop: 'This is a cover clearance review. Keep calibration and powered motion on hold.',
  },
  {
    eye: [-1, 0.55, 0.25],
    actions: [
      'Locate the ventilated front and rear abdomen panels below the two chest covers. Compare their frame hooks and screw positions from below.',
      'Inspect the openings in the back panel. The eye bolts would need to come out to clear this panel, then pass through to the captive nuts behind it.',
    ],
    checks: ['I found the rear openings and the nuts in the frame beneath them.'],
    stop: 'The covers carry no restraint load. The attachment still needs independent validation. Do not suspend the robot.',
  },
  {
    eye: [1, 0.87, 0.34],
    actions: [
      'Look inside the front shell. The visor fits up and forward at 45° while the front is detached. Both side caps enter the rear shell from outside.',
      'Compare the camera opening with the visor edge and the rear shell with the neck ribbon passage. Glued inserts would limit access for corrections.',
    ],
    checks: ['I found the visor seat, side caps and camera opening.', 'I understand that completing the review does not clear the frame for printing or power.'],
    stop: 'Camera framing, cable motion and service access still need physical checks.',
  },
];

const mirrored = new Set([2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 13, 16]);

export function frameSteps(rows) {
  if (rows.length !== reviews.length) throw new Error('Update the frame guide to match the hardware drawings.');
  let visible = [];
  return rows.map(({ number, name, note, hardware, href }, index) => {
    const stage = index + 1;
    if (Number(number) !== stage) throw new Error(`Missing frame drawing ${stage}`);
    const id = `frame-${stage}`;
    const active = mirrored.has(stage) ? [`${id}-left`, `${id}-right`] : [id];
    visible = [...visible, ...active];
    return {
      id, phase: 'frame', title: name, brief: note, hardware,
      ref: href.startsWith('#') ? `../assembly/${href}` : href,
      visible, active, focus: stage === 16 ? active : [active[0]], start: 0,
      ...reviews[index],
    };
  });
}
