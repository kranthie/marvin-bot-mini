// Paired arm motions. Both sides use the same anatomical joint angles.
function ease(t, a, b) {
  const u = Math.max(0, Math.min(1, (t - a) / (b - a)));
  return (1 - Math.cos(Math.PI * u)) / 2;
}

function bothArms(q, arm) {
  for (const [joint, angle] of Object.entries(arm)) {
    q['left_' + joint] = q['right_' + joint] = angle;
  }
  return {q, offset: [0, 0, 0]};
}

export function clap(t, model) {
  const s = model.stance;
  const lift = ease(t, 0, 1.3) - ease(t, 3.7, 5);
  // Three claps with the pincers closed. Stop just short of contact.
  const beat = t > 1.3 && t < 3.7 ? Math.sin(Math.PI * (t - 1.3) / 0.8) ** 2 : 0;
  return bothArms({neck_pitch: 14 * lift + 3 * beat}, {
    shoulder_pitch: 57 * lift,
    shoulder_roll: s.shoulder_roll + (18 - s.shoulder_roll) * lift - 22 * beat,
    shoulder_yaw: 34 * lift,
    elbow: s.elbow + (55 - s.elbow) * lift,
    wrist_yaw: -18 * lift,
  });
}

export function raiseArms(t, model) {
  const s = model.stance;
  const lift = ease(t, 0, 1.85) - ease(t, 3.15, 5);
  const turn = ease(t, 0.4, 1.6) - 2 * ease(t, 1.65, 3.35) + ease(t, 3.4, 4.6);
  return bothArms({neck_pitch: -8 * lift, neck_yaw: 20 * turn}, {
    shoulder_pitch: 12 * lift,
    shoulder_roll: s.shoulder_roll + (104 - s.shoulder_roll) * lift,
    elbow: s.elbow + (5 - s.elbow) * lift,
    wrist_yaw: 35 * lift,
    gripper: 36 * (ease(t, 1, 2.25) - ease(t, 2.75, 4)),
  });
}
