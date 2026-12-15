// robot.yaml specifies a piecewise-linear minimum in degrees. Each end value
// continues beyond the curve until the pitch joint reaches its own stop.
export function coupledMinimum(points, pitch) {
  if (pitch <= points[0][0]) return points[0][1];
  for (let i = 1; i < points.length; i++) {
    const [x1, y1] = points[i];
    if (pitch > x1) continue;
    const [x0, y0] = points[i - 1];
    return y0 + (y1 - y0) * (pitch - x0) / (x1 - x0);
  }
  return points.at(-1)[1];
}

// The viewer groups the operations in docs/assembly.md into modules. The
// rear bay is fitted before the waist joint, the computer and pack afterwards.
const steps = [
  {
    t: 'Pelvis',
    d: 'Check the IMU fit behind the waist servo. Install the IMU, waist servo and both hip roll servos.',
    add: ['pelvis'],
  },
  {
    t: 'Legs',
    d: 'Build each leg from the hip roll bracket down to the foot. Route the servo leads through the clips.',
    add: ['leg'], anim: {legs: true},
  },
  {
    t: 'Torso and rear bay',
    d: 'Fit the shoulder pitch and neck yaw servos. Stage the switch contact block, fit the boards from the rear, then seat the switch.',
    add: ['torso'], anim: {torsoLift: true},
  },
  {
    t: 'Join torso to pelvis',
    d: 'Route the leads with slack at the waist. Attach the torso to the waist servo horn.',
    hi: ['torso'], anim: {torsoJoin: true},
  },
  {
    t: 'Computer and regulator',
    d: 'Fit the computer from the front, then route the USB leads and mount the boost regulator on the left.',
    add: ['compute'], anim: {compute: true},
  },
  {
    t: 'Battery',
    d: 'Strap the disconnected pack to the front ledge. Check the cable path through the chest plate.',
    add: ['battery'], anim: {battery: true},
  },
  {
    t: 'Arms and head',
    d: 'Fit the shoulder brackets, yokes, arms and grippers. Fit the neck and head, then route the camera ribbon.',
    add: ['arm', 'head'], anim: {arms: true},
  },
  {
    t: 'Covers',
    d: 'After wiring checks and calibration, fit the limb, torso and head covers. The pelvis and hip joints remain exposed.',
    add: ['cover'], anim: {covers: true},
  },
];
export const assembly = steps.map(({t, d, add, hi = add, anim = {}}, i) => ({
  t, d, hi, anim, show: steps.slice(0, i + 1).flatMap(step => step.add ?? []),
}));
