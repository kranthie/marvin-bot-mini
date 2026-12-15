// Scripted home-page gestures. Angles are in robot.yaml degrees, and pelvis
// displacement is in metres from the grounded stance. No policy runs here.
export const SHOWCASE_DURATION = 20;
const rad = Math.PI / 180;

// Ease into and out of each action with zero velocity at its boundaries.
function ramp(t, start, end) {
  const u = Math.max(0, Math.min(1, (t - start) / (end - start)));
  return u * u * (3 - 2 * u);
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
  const length = name => -model.joints.find(j => j.name === 'left_' + name).xyz[2];
  const thigh = length('hip_yaw') + length('knee'), shin = length('ankle_pitch');
  const dx = thigh * (Math.sin(s.hip_pitch * rad) - Math.sin(hip * rad)) +
    shin * (Math.sin(ankle * rad) - Math.sin(s.ankle_pitch * rad));
  const dz = thigh * (Math.cos(hip * rad) - Math.cos(s.hip_pitch * rad)) +
    shin * (Math.cos(ankle * rad) - Math.cos(s.ankle_pitch * rad));
  return {label: 'Squat', q, offset: [dx, 0, dz]};
}

export function showcase(seconds, model) {
  const elapsed = ((seconds % SHOWCASE_DURATION) + SHOWCASE_DURATION) % SHOWCASE_DURATION;
  const t = elapsed % 5, s = model.stance;
  const up = ramp(t, 0, 1.45) - ramp(t, 3.55, 5);
  const offset = [0, 0, 0];
  if (elapsed < 5) {
    // Turn toward the raised pincer, then make two lateral sweeps.
    const swing = Math.sin((t - 1.25) * 1.6 * Math.PI) *
      (ramp(t, 1, 1.55) - ramp(t, 3.45, 4));
    const q = {
      right_shoulder_pitch: 66 * up,
      right_shoulder_roll: s.shoulder_roll + 36 * up - 7 * swing,
      right_shoulder_yaw: -14 * up,
      right_elbow: s.elbow + 82 * up + 17 * swing,
      right_wrist_yaw: 28 * up + 13 * swing,
      right_gripper: 18 * up,
      neck_yaw: -14 * up, neck_pitch: -5 * up,
    };
    return {label: 'Wave', q, offset};
  }
  if (elapsed < 10) return squat(t, model);
  if (elapsed < 15) {
    const turn = ramp(t, 0, 1.25) - 2 * ramp(t, 1.55, 3.55) + ramp(t, 3.85, 5);
    const q = {
      neck_yaw: 38 * turn, neck_pitch: 7 * turn,
      waist_yaw: 9 * turn,
      left_shoulder_roll: s.shoulder_roll + 5 * up,
      right_shoulder_roll: s.shoulder_roll + 5 * up,
    };
    return {label: 'Look around', q, offset};
  }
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
  return {label: 'Wrist turn', q, offset};
}
