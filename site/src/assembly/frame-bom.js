// Each drawing owns its parts for both sides. Shared stock and references to
// earlier steps have no unit count. This is the standard frame review only.
const buy = (key,qty,use)=>({id:'buy/'+key,qty,use});
const stock = (key,use)=>buy(key,null,use);
const make = (name,use,qty=1)=>({id:'make/'+name+'/reframe',qty,use});
const pair = (name,use)=>['left','right'].map(side=>make(side+'_'+name,use));
const leads = use=>stock('servo-cables',use);
const nylon = stock('filament-pa-cf','Black PAHT-CF for the structural prints.');
const black = stock('filament-petg-black','Black PETG for the frame pieces.');
const white = stock('filament-petg','White PETG for the outer covers.');
const threadlocker = stock('threadlocker','Metal horn screws only in the final design. Omit in fit trials.');

// The hardware line buys one assorted kit. Keep the CAD counts separate from
// purchase quantities, including the three extra shell screw and insert pairs.
const labels = {
  case:'M2 × 5 pan heads', short:'M3 × 6 button heads', long:'M3 × 8 button heads',
  waist:'M3 × 12 button heads', insert:'M2 × 3 heat-set inserts', screw:'M2 × 6 screws',
  computer:'M2.5 × 6 screws', boards:'M2.5 × 8 screws', strap:'12.7 × 200 mm straps',
};
const sizes = [
  {case:20},
  {case:16,long:16},
  {long:24},
  {case:24},
  {case:16,long:16},
  {case:16,long:16},
  {long:8,short:8},
  {case:20,waist:4,computer:4,boards:16,strap:2},
  {case:8,short:8},
  {short:8,long:16},
  {case:32},
  {case:16,short:8,long:8},
  {case:16,short:16},
  {short:12},
  {case:8,screw:2},
  {insert:24,screw:24},
  {insert:5,screw:5},
  {insert:3,screw:3},
];
const hardware = parts=>Object.entries(parts).map(([key,n])=>n+' × '+labels[key]).join(' · ');
export const frameHardwareSummary = hardware(Object.fromEntries(Object.keys(labels).map(key=>[
  key,sizes.reduce((sum,row)=>sum+(row[key]??0),0),
])))+'. Three M2 × 6 screws and three inserts remain spare. STS3215 cases may use their supplied PA2.0 screws instead of M2 × 5. Check the actual threads.';

// The workbook includes a second pack and accessories. The frame contains
// just one pack at a time. Bench equipment stays outside all of the drawings.
export const frameStock = [
  buy('battery',1,'Second pack, stored separately.'),
  buy('bms',1,'For the second pack, pending the protection review.'),
  buy('jst-xh',1,'Balance extension for the second pack.'),
  buy('bench-supply',1,'Separate bench equipment. Keep disconnected.'),
  buy('charger',1,'Off-robot equipment, outside this review.'),
];

const frameRows = [
  // 1–7 · Pelvis and legs
  [
    buy('sts3215',1,'Waist yaw · ID 31.'),
    buy('sts3250',2,'Hip roll · left 11, right 21.'),
    make('pelvis','Waist seat, two hip sleeves and the rear IMU recess.'),nylon,
    buy('imu',1,'Behind the waist servo on the rear wall.'),
    buy('imu-cable',1,'From the pelvis through the waist to the Jetson header.'),
    stock('foam-tape','IMU recess. The same roll covers the torso equipment.'),
    leads('300 mm each for the two hip roll leads and the waist lead.'),
  ],
  [
    buy('sts3250',2,'Hip pitch · left 12, right 22. Each uses a supplied lead for the 200 mm run.'),
    ...pair('hip_roll_bracket','Two hip roll horn plates and one pitch servo sleeve.'),nylon,threadlocker,
  ],
  [
    ...pair('hip_pitch_bracket','Four yaw horn screws and eight pitch horn screws per bracket.'),
    stock('sts3250','Hip pitch horns from drawing 2 and yaw horns from drawing 4. No additional servos.'),
    nylon,threadlocker,
  ],
  [
    buy('sts3250',4,'Hip yaw · left 13, right 23. Knee · left 14, right 24.'),
    ...pair('thigh','Standard closed sleeve. The split knee trial uses separate prints.'),nylon,
    leads('Two 400 mm hip yaw leads. The 100 mm knee runs use supplied leads.'),
  ],
  [
    buy('sts3250',2,'Ankle pitch · left 15, right 25. Supplied leads cover the 200 mm runs.'),
    ...pair('shin','Closed knee yoke and ankle pitch sleeve. Held for review.'),nylon,threadlocker,
  ],
  [
    buy('sts3250',2,'Ankle roll · left 16, right 26. Supplied leads cover the 150 mm runs.'),
    ...pair('ankle_bracket','Two pitch horn plates and the roll servo sleeve.'),nylon,threadlocker,
  ],
  [
    ...pair('foot','M3 × 8 on the drive side, M3 × 6 on the follower side.'),
    ...pair('foot_sole','One sole per foot. Adhesive has no separate BOM line. Omit in trials.'),nylon,
    stock('sts3250','Ankle roll horns on the two cases from drawing 6.'),
    stock('filament-tpu','TPU 95A soles. The finger pads share this spool.'),threadlocker,
  ],
  // 8 · Standard torso. These electronics stay out of the alternate fit trial.
  [
    buy('sts3250',2,'Shoulder pitch · left 41, right 51. Supplied leads cover the 150 mm runs.'),
    buy('sts3215',1,'Neck yaw · ID 32. Supplied lead for the 150 mm run.'),
    make('torso','Chest ledge, waist hub and rear board bay. Standard sleeves only.'),nylon,
    buy('eye-bolts',2,'Each eye includes an M6 hex nut. The restraint is unverified.'),
    buy('orin-nano',1,'Front computer bay. Four M2.5 × 6 screws.'),
    buy('ssd',1,'Storage for the Jetson carrier.'),
    buy('servo-adapter',3,'One per leg and one upper bus board. Four M2.5 × 8 screws each.'),
    buy('usb-leads',3,'One per adapter through the left side window.'),
    buy('power-board',1,'Upper right board with four bus headers and a terminal strip. Four M2.5 × 8 screws.'),
    buy('relay',1,'Power board relay for the servo rail.'),
    buy('power-fuses',1,'Two fuse holders and the 20 A servo and 5 A computer fuses.'),
    buy('estop',1,'Panel switch and detachable contact block in the rear pocket.'),
    buy('buck-boost',1,'Computer regulator on the left side frame.'),
    buy('dc-plug',1,'Right-angle pigtail between regulator and computer.'),
    buy('battery',1,'One disconnected chest pack with two straps from the hardware kit.'),
    buy('bms',1,'Protection board shown on the pack. Actual protection needs verification.'),
    buy('jst-xh',1,'Balance extension for the chest pack.'),
    stock('xt60','Pack connector stock, five pairs in the BOM. Keep disconnected.'),
    stock('foam-tape','Regulator and BMS, shared with the pelvis IMU.'),
    stock('power-wire','Shared stock for the pack, board and leg harness.'),
    stock('hook-loop-ties','18 of 20 cable ties modeled across the robot. Battery straps are separate.'),
    stock('cable-ties','Small ties for loop anchors and the power board.'),
    stock('threadlocker','Waist horn screws and eye bolts in the final design. Omit in trials.'),
  ],
  // 9–13 · Arms and hands
  [
    buy('sts3215',2,'Shoulder roll · left 42, right 52.'),
    ...pair('shoulder_bracket','Four pitch horn screws per bracket behind the roll case.'),black,
    leads('Two 300 mm leads from shoulder pitch to roll.'),threadlocker,
  ],
  [
    ...pair('shoulder_yoke','Connects the shoulder roll horns to the yaw horn on the upper arm.'),nylon,
    stock('sts3215','Shoulder roll and yaw servos counted in drawings 9 and 11.'),
    leads('Two 400 mm leads behind the yokes from shoulder roll to yaw.'),threadlocker,
  ],
  [
    buy('sts3215',4,'Shoulder yaw · left 43, right 53. Elbow · left 44, right 54. Supplied leads cover the 100 mm elbow runs.'),
    ...pair('upper_arm','Yaw and elbow sleeves. Four case screws blocked per arm.'),black,
  ],
  [
    buy('sts3215',2,'Wrist yaw · left 45, right 55. Supplied leads cover the 150 mm runs.'),
    ...pair('forearm','M3 × 6 on the elbow drive side, M3 × 8 on the follower side.'),black,threadlocker,
  ],
  [
    buy('sts3215',2,'Gripper · left 46, right 56. Supplied leads cover the 200 mm runs.'),
    ...pair('palm','Wrist plate, gripper sleeve and fixed finger.'),
    ...pair('jaw','Moving finger on the gripper horn. Keep unloaded.'),
    make('finger_pad','One per fixed and moving finger, two per hand.',4),black,
    stock('filament-tpu','TPU 95A finger pads, shared with the soles.'),threadlocker,
  ],
  // 14–15 · Neck and head
  [
    make('neck_yoke','Four yaw screws, eight pitch screws and a ribbon passage.'),black,threadlocker,
    stock('sts3215','Neck yaw from drawing 8 and neck pitch from drawing 15.'),
  ],
  [
    buy('sts3215',1,'Neck pitch · ID 33.'),make('head_frame','Neck pitch sleeve and camera plate.'),black,
    buy('camera',1,'Lens opening and two M2 × 6 screws.'),
    buy('camera-cable',1,'Long ribbon through the yoke to CAM1. The short supplied ribbon cannot reach.'),
    leads('One 400 mm lead between neck yaw and pitch.'),
  ],
  // 16–18 · Covers. There are no hip pods or pelvis cover on Reframe.
  [
    ...pair('thigh_cover','Front thigh panel.'),...pair('thigh_back','Rear thigh panel.'),
    ...pair('shin_cover','Front shin panel.'),...pair('shin_back','Rear shin panel.'),
    ...pair('toe_cover','Front foot cap.'),...pair('heel_cover','Rear foot cap.'),
    ...pair('shoulder_cover','Shoulder cap with clearance for the roll yoke.'),
    ...pair('upper_arm_cover','Upper arm band.'),...pair('forearm_cover','Fixed cuff, two screws.'),
    ...pair('hand_cover','Rotating palm cuff, two screws.'),white,
    stock('filament-petg-black','Optional shoulder accents, from the same black PETG spool.'),
  ],
  [
    make('torso_belly_front','Black front abdomen panel, one screw.'),
    make('torso_belly_back','Black rear abdomen panel.'),
    make('torso_cover_front','White chest front, two screws.'),
    make('torso_cover_back','White back panel, two screws and two eye openings.'),white,
    stock('filament-petg-black','Abdomen panels and optional front chest accent.'),
    stock('eye-bolts','Reuse both eyes and captive nuts from drawing 8. The cover carries no load.'),
  ],
  [
    make('head_cover_face','White front shell, two screws.'),make('head_cover_back','White rear shell, one screw.'),
    make('head_face_panel','Black visor insert with optional two-colour finish.'),
    make('head_ear_pod_l','Black left side insert.'),make('head_ear_pod_r','Black right side insert.'),white,
    stock('filament-petg-black','Visor and side inserts.'),
  ],
];

export function frameBom(step) {
  const index = Number(step.id.slice(6))-1;
  if (step.id!=='frame-'+(index+1) || !frameRows[index] || !sizes[index]) {
    throw Error('Unknown assembly drawing '+step.id);
  }
  return [stock('hardware',hardware(sizes[index])), ...frameRows[index]];
}
