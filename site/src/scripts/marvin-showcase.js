// Scripted home-page gestures. Angles are in robot.yaml degrees, and pelvis
// displacement is in metres from the grounded stance. No policy runs here.
import { clap, raiseArms } from './marvin-gestures.js';

const playlist = [
  ['Wave', wave], ['Walk', walk], ['Squat', squat], ['Clap', clap],
  ['Look around', lookAround], ['Arm raise', raiseArms], ['Wrist turn', wristTurn],
];
export const SKILL_DURATION = 5;
export const SKILL_NAMES = playlist.map(([label]) => label);
export const SHOWCASE_DURATION = SKILL_DURATION * playlist.length;
const rad = Math.PI / 180;

// Ease into and out of each action with zero velocity at its boundaries.
function ramp(t, start, end) {
  const u = Math.max(0, Math.min(1, (t - start) / (end - start)));
  return u * u * (3 - 2 * u);
}

function legLengths(model) {
  const length = name => -model.joints.find(j => j.name === 'left_' + name).xyz[2];
  return {thigh: length('hip_yaw') + length('knee'), shin: length('ankle_pitch'), ankle: length('ankle_roll')};
}

function walk(t, model) {
  // Six forward steps, then bring the trailing foot level. Track the pelvis
  // with the camera, easing into and out of 0.4 m of travel over seven steps.
  const s = model.stance, step = 0.4 / 6;
  const period = SKILL_DURATION / 8; // half a step at either end to transfer weight
  const phase = t / period - 0.5;
  const p = Math.max(0, Math.min(7, phase));
  const travel = step * (p < 1 ? p * p / 2 : p > 6 ? 6 - (7 - p) ** 2 / 2 : p - 0.5);
  const active = ramp(phase, -0.5, 0) - ramp(phase, 7, 7.5);
  const sway = -0.036 * active * Math.sin(Math.PI * phase);
  const drop = active * (0.010 + 0.002 * Math.cos(2 * Math.PI * phase));
  const q = {};
  // Foot targets are in floor coordinates. Only one foot swings at a time.
  const feet = {left: {x:0, z:0}, right: {x:0, z:0}};
  for (let i = 0; i < 7; i++) {
    const f = feet[i % 2 ? 'right' : 'left'];
    // Keep both feet down during the first and last fifth of each step.
    const swing = Math.max(0, Math.min(1, (p - i - 0.2) / 0.6));
    if (!swing) break;
    f.x += step * (i === 0 || i === 6 ? 1 : 2) * ramp(swing, 0, 1);
    f.z = swing === 1 ? 0 : 0.028 * Math.sin(Math.PI * swing) ** 2;
  }
  const arms = (feet.right.x - feet.left.x) / step;
  q.waist_yaw = -4 * arms;
  q.neck_yaw = -q.waist_yaw;
  const {thigh, shin, ankle} = legLengths(model);
  const depth = thigh * Math.cos(s.hip_pitch * rad) + shin * Math.cos(s.ankle_pitch * rad) + ankle;
  for (const [side, foot] of Object.entries(feet)) {
    // Undo the lateral hip roll, then solve the two-link leg in the sagittal
    // plane. Cancel both angles at the ankle so each sole stays parallel to the floor.
    const sign = side === 'left' ? 1 : -1;
    const dz = depth - drop - foot.z, x = foot.x - travel;
    const down = Math.hypot(dz, sway) - ankle;
    const knee = Math.acos((down ** 2 + x ** 2 - thigh ** 2 - shin ** 2) / (2 * thigh * shin));
    const hip = Math.atan2(x, down) + Math.atan2(shin * Math.sin(knee), thigh + shin * Math.cos(knee));
    q[side + '_hip_roll'] = sign * Math.atan2(-sway, dz) / rad;
    q[side + '_ankle_roll'] = -q[side + '_hip_roll'];
    q[side + '_hip_pitch'] = hip / rad;
    q[side + '_knee'] = knee / rad;
    q[side + '_ankle_pitch'] = (knee - hip) / rad;
    q[side + '_shoulder_roll'] = s.shoulder_roll + 6 * active;
    q[side + '_shoulder_pitch'] = sign * 16 * arms;
    q[side + '_elbow'] = s.elbow + 6 * active;
  }
  return {q, offset:[0, sway, -drop], travel};
}

function squat(t, model) {
  const s = model.stance;
  const bend = ramp(t, 0.35, 2.15) - ramp(t, 2.85, 4.65);
  const reach = ramp(t, 0, 1.65) - ramp(t, 3.15, 5);
  const hip = s.hip_pitch + (62 - s.hip_pitch) * bend;
  const ankle = s.ankle_pitch + (42 - s.ankle_pitch) * bend;
  const q = {neck_pitch: 7 * bend};
  for (const side of ['left', 'right']) {
    q[side + '_hip_pitch'] = hip;
    q[side + '_knee'] = hip + ankle; // opposite pitch axis, so the sole stays flat
    q[side + '_ankle_pitch'] = ankle;
    q[side + '_shoulder_pitch'] = 69 * reach;
    q[side + '_shoulder_roll'] = s.shoulder_roll + 5 * reach;
    q[side + '_elbow'] = s.elbow - 6 * reach;
  }
  // Both legs make the same planar motion. Cancel the ankle's displacement
  // from stance. The pitch-to-roll offset stays vertical throughout.
  const {thigh, shin} = legLengths(model);
  const dx = thigh * (Math.sin(s.hip_pitch * rad) - Math.sin(hip * rad)) +
    shin * (Math.sin(ankle * rad) - Math.sin(s.ankle_pitch * rad));
  const dz = thigh * (Math.cos(hip * rad) - Math.cos(s.hip_pitch * rad)) +
    shin * (Math.cos(ankle * rad) - Math.cos(s.ankle_pitch * rad));
  return {q, offset: [dx, 0, dz]};
}

export function showcase(seconds, model) {
  const elapsed = ((seconds % SHOWCASE_DURATION) + SHOWCASE_DURATION) % SHOWCASE_DURATION;
  const [label, sample] = playlist[Math.floor(elapsed / SKILL_DURATION)];
  return {label, offset:[0, 0, 0], ...sample(elapsed % SKILL_DURATION, model)};
}

function wave(t, {stance:s}) {
  const up = ramp(t, 0, 1.45) - ramp(t, 3.55, 5);
  // Turn toward the raised pincer, then make two lateral sweeps.
  const swing = Math.sin((t - 1.25) * 1.6 * Math.PI) *
    (ramp(t, 1, 1.55) - ramp(t, 3.45, 4));
  return {q: {
    right_shoulder_pitch: 66 * up,
    right_shoulder_roll: s.shoulder_roll + 36 * up - 7 * swing,
    right_shoulder_yaw: -14 * up,
    right_elbow: s.elbow + 82 * up + 17 * swing,
    right_wrist_yaw: 28 * up + 13 * swing,
    right_gripper: 18 * up,
    neck_yaw: -14 * up, neck_pitch: -5 * up,
  }};
}

function lookAround(t, {stance:s}) {
  const up = ramp(t, 0, 1.45) - ramp(t, 3.55, 5);
  const turn = ramp(t, 0, 1.25) - 2 * ramp(t, 1.55, 3.55) + ramp(t, 3.85, 5);
  return {q: {
    neck_yaw: 38 * turn, neck_pitch: 7 * turn,
    waist_yaw: 9 * turn,
    left_shoulder_roll: s.shoulder_roll + 5 * up,
    right_shoulder_roll: s.shoulder_roll + 5 * up,
  }};
}

function wristTurn(t, {stance:s}) {
  const up = ramp(t, 0, 1.45) - ramp(t, 3.55, 5);
  const twist = ramp(t, 1.25, 2.35) - ramp(t, 2.7, 3.8);
  const q = {
    left_shoulder_pitch: 34 * up,
    left_shoulder_roll: s.shoulder_roll + 9 * up,
    left_shoulder_yaw: 16 * up,
    left_elbow: s.elbow + 42 * up,
    left_wrist_yaw: 92 * twist,
    left_gripper: 44 * (ramp(t, 1, 1.75) - ramp(t, 2.2, 2.9)),
    neck_yaw: 17 * up, neck_pitch: 16 * up,
  };
  return {q};
}
