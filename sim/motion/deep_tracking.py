"""Servo feedforward and ankle feedback for deep, two-footed motion references.

The planner fits a stance on private MuJoCo data and predicts motor torques for it.
Only joint angle commands reach the delayed servo simulation. The planner has no
access to simulated global translation, contact forces or the replay's MjData.
"""

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from sim.servo_model import joint_servos

_SIDES = ("left", "right")
_LEG = ("hip_roll", "hip_pitch", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")


def deep_stance(height, feet, knee_angles):
    """Select a deep bend from standing with both feet planted throughout.

    Distances are metres, angles radians. The frozen retargets include common
    sliding of both feet and some change in stance width, even in a stationary
    squat. Bound these separately and reject raised feet, steps and travel.
    """
    if len(height) < 3:
        return False
    bottom = np.argmin(height)
    stand = min(height[0], height[-1])
    xy = feet[:, :, :2]
    stance = xy[:, 0] - xy[:, 1]
    return bool(
        stand > 0.24
        and stand - height[bottom] > 0.09
        and np.min(knee_angles[bottom]) > np.deg2rad(100)
        and np.all((feet[:, :, 2] > 0.02) & (feet[:, :, 2] < 0.04))
        and np.max(np.ptp(feet[:, :, 2], axis=0)) < 0.005
        and np.max(np.linalg.norm(stance - stance[0], axis=1)) < 0.05
        and np.max(np.linalg.norm(xy - xy[:1], axis=2)) < 0.07
    )


def _bounded_leg_fit(reference, fitted, limits):
    """Limit each leg's total IK correction while preserving the coupled bend.

    Flat soles with fixed headings can demand large roll and yaw changes at
    flexed hips. Restrict the largest correction to 22 degrees per leg, a
    compromise between reproducing the bend and allowing some sole rotation.
    The simulator still resolves actual motion against ground friction.
    """
    anchor = np.clip(reference, limits[:, :, 0], limits[:, :, 1])
    change = fitted - anchor
    largest = np.max(np.abs(change), axis=1)
    budget = np.deg2rad(22.0)
    # Scale all six angles together. Clipping just one breaks the foot fit.
    outside = largest > budget
    result = fitted.copy()
    result[outside] = anchor[outside] + change[outside] * (budget / largest[outside, None])
    return result


def _fit_stance(model, poses, feet, positions, rotations):
    """Fit two flat soles at their starting XY and heading using damped leg IK."""
    data = mujoco.MjData(model)
    joints = [[model.joint(f"{side}_{name}") for name in _LEG] for side in _SIDES]
    qadr = np.array([[j.qposadr[0] for j in leg] for leg in joints])
    dofs = np.array([[j.dofadr[0] for j in leg] for leg in joints])
    limits = np.array([[j.range for j in leg] for leg in joints])
    # Preserve room for momentum at the end stops, especially on a delayed descent.
    limits += np.deg2rad([2.5, -2.5])
    target = positions[0].astype(float)
    for i, foot in enumerate(feet):
        # The replay model represents each sole with an axis-aligned box.
        geom = model.body_geomadr[foot]
        target[i, 2] = model.geom_size[geom, 2] - model.geom_pos[geom, 2]
    yaw = Rotation.from_quat(rotations).as_euler("xyz")[:, 2]
    desired = Rotation.from_euler("z", yaw[:, None])
    poses[:, :2] -= positions[:, :, :2].mean(axis=1) - target[:, :2].mean(axis=0)

    # Weight one radian of foot tilt like a 40 mm position error at the toe.
    # Penalize changing the recorded joint angles to regularize near straight knees.
    radius, penalty = 0.04, 0.01**2
    jac = np.empty((6, model.nv))
    legs = np.empty((2, 6, 6))
    error = np.empty((2, 6, 1))
    for pose in poses:
        data.qpos[:] = pose
        for _ in range(6):
            mujoco.mj_kinematics(model, data)
            mujoco.mj_comPos(model, data)
            current = Rotation.from_quat(data.xquat[feet][:, [1, 2, 3, 0]])
            error[:, :3, 0] = target - data.xpos[feet]
            error[:, 3:, 0] = (desired * current.inv()).as_rotvec() * radius
            for i, foot in enumerate(feet):
                mujoco.mj_jacBody(model, data, jac[:3], jac[3:], foot)
                legs[i] = jac[:, dofs[i]]
            legs[:, 3:] *= radius
            transpose = legs.transpose(0, 2, 1)
            rhs = transpose @ error + penalty * (pose[qadr] - data.qpos[qadr])[:, :, None]
            delta = np.linalg.solve(transpose @ legs + penalty * np.eye(6), rhs)[:, :, 0]
            data.qpos[qadr] = np.clip(
                data.qpos[qadr] + np.clip(delta, -0.3, 0.3), limits[:, :, 0], limits[:, :, 1]
            )
        pose[qadr] = _bounded_leg_fit(pose[qadr], data.qpos[qadr], limits)


def _inverse_dynamics(model, poses, feet, dt):
    """Return velocity and motor torque with the base wrench split over two feet."""
    data = mujoco.MjData(model)
    velocity = np.empty((len(poses), model.nv))
    for k, row in enumerate(velocity):
        a, b = max(0, k - 1), min(len(poses) - 1, k + 1)
        mujoco.mj_differentiatePos(model, row, (b - a) * dt, poses[a], poses[b])
    acceleration = np.gradient(velocity, dt, axis=0)
    torque = np.empty_like(velocity)
    jac = np.empty((6, model.nv))
    pelvis = model.body("pelvis").id
    for k, pose in enumerate(poses):
        data.qpos[:] = pose
        data.qvel[:] = velocity[k]
        data.qacc[:] = acceleration[k]
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_comVel(model, data)
        mujoco.mj_rne(model, data, 1, torque[k])
        # The free joint expresses linear force in world axes, moment in body
        # axes. Transfer the wrench to the ground before applying J^T at each foot.
        force = torque[k, :3].copy()
        moment = data.xmat[pelvis].reshape(3, 3) @ torque[k, 3:6]
        midpoint = data.xpos[feet].mean(axis=0)
        midpoint[2] = 0
        moment += np.cross(pose[:3] - midpoint, force)
        for foot in feet:
            mujoco.mj_jac(model, data, jac[:3], jac[3:], midpoint, foot)
            torque[k] -= (jac[:3].T @ force + jac[3:].T @ moment) / 2
    # mj_rne covers the moving links, but excludes reflected motor inertia.
    return velocity, torque + model.dof_armature * acceleration


def servo_gains(names, voltage):
    """Linear servo stiffness and rate damping in the requested joint order."""
    servos = joint_servos()
    motors = [servos[name][1] for name in names]
    stiffness = np.array([p.stiffness_per_volt * voltage for p in motors])
    damping = np.array([p.kt**2 / p.R + p.friction_viscous for p in motors])
    return stiffness, damping


def servo_plan(model, poses, feet, control_dt, voltage, delay_s, names):
    """Return joint goals in names order and pelvis angular rates in body axes.

    Poses are the planned floating-base trajectory in MuJoCo qpos order.
    The feet are the two supporting body IDs. No servo or contact state is changed.
    """
    hinges = [model.joint(n) for n in names]
    qadr = [joint.qposadr[0] for joint in hinges]
    dofs = [joint.dofadr[0] for joint in hinges]
    velocity, torque = _inverse_dynamics(model, poses, feet, control_dt)
    stiffness, damping = servo_gains(names, voltage)
    # Aim for the center of the interval after the bus delay, adding the
    # angle error needed for the servo to supply the estimated torque.
    speed = velocity[:, dofs]
    goals = poses[:, qadr] + speed * (delay_s + control_dt / 2)
    goals += (torque[:, dofs] + damping * speed) / stiffness
    return goals, velocity[:, 3:6]


def planted_gesture(pos, feet):
    """Reject travel, stepping, a raised foot or a large change of stance.

    Some fitted gestures have up to 4 cm of common foot drift. Check height
    on each foot separately so small differences between sole heights are OK.
    """
    stance = feet[:, 0, :2] - feet[:, 1, :2]
    return bool(
        len(pos) >= 3
        and feet[:, :, 2].min() > 0.02
        and feet[:, :, 2].max() < 0.044
        and np.ptp(feet[:, :, 2], axis=0).max() < 0.008
        and np.linalg.norm(feet[:, :, :2] - feet[:1, :, :2], axis=2).max() < 0.05
        and np.linalg.norm(stance - stance[:1], axis=1).max() < 0.08
        and np.linalg.norm(pos[:, :2] - pos[:1, :2], axis=1).max() < 0.09
    )


def rate_envelope(angles, step):
    """Center a prerecorded path between its upper and lower rate envelopes.

    A forward sweep propagates past limits and a backward sweep anticipates
    reversals. The midpoint bounds speed without changing a feasible path.
    """
    if not np.isfinite(step) or step <= 0:
        raise ValueError("expected a positive finite step")
    upper = np.asarray(angles, dtype=float).copy()
    lower = upper.copy()
    for seq in (range(1, len(upper)), range(len(upper) - 2, -1, -1)):
        for i in seq:
            upper[i] = min(upper[i], upper[i - seq.step] + step)
            lower[i] = max(lower[i], lower[i - seq.step] - step)
    return (upper + lower) / 2


def _reference(names, bodies, player):
    frames = [player.get_state_at_frame(k) for k in range(player.total_frames)]
    pos = np.stack([frame["body_pos"] for frame in frames]).astype(float)
    angles = np.stack([frame["dof_pos"] for frame in frames]).astype(float)
    knees = [names.index(f"{side}_knee") for side in _SIDES]
    pelvis = bodies.index("pelvis")
    foot_names = [f"{side}_foot_link" for side in _SIDES]
    indices = [bodies.index(name) for name in foot_names]
    feet = pos[:, indices]
    deep = deep_stance(pos[:, pelvis, 2], feet, angles[:, knees])
    return frames, pos[:, pelvis], feet, angles, deep


def _fit(model, names, bodies, control_dt, reference):
    frames, root, foot_pos, angles, _ = reference
    pelvis = bodies.index("pelvis")
    foot_names = [f"{side}_foot_link" for side in _SIDES]
    indices = [bodies.index(name) for name in foot_names]
    hinges = [model.joint(n) for n in names]
    qadr = [joint.qposadr[0] for joint in hinges]
    xyzw = np.stack([frame["body_rot"][pelvis] for frame in frames]).astype(float)
    poses = np.zeros((len(frames), model.nq))
    poses[:, :3] = root
    poses[:, 3:7] = xyzw[:, [3, 0, 1, 2]]
    poses[:, qadr] = angles
    feet = [model.body(name).id for name in foot_names]
    _fit_stance(model, poses, feet, foot_pos, frames[0]["body_rot"][indices])
    poses[:, qadr] = gaussian_filter1d(poses[:, qadr], 0.045 / control_dt, axis=0)
    return poses, feet


def stance_trajectory(model, names, bodies, player, control_dt):
    """Return only the deep-bend references used by the experimental trainer."""
    reference = _reference(names, bodies, player)
    return _fit(model, names, bodies, control_dt, reference) if reference[-1] else None


class MovingArms:
    """Assist arm tracking during travel without overwriting the balance policy."""

    def __init__(self, names, angles, feet, control_dt, delay_s):
        # Retain the policy through in-place turns and when carrying both
        # arms forward. Pulling these arms in can unbalance the next step.
        pitch = [names.index(f"{side}_shoulder_pitch") for side in _SIDES]
        self.active = bool(
            np.ptp(feet[:, :, 2], axis=0).max() >= 0.008
            and not np.all(angles[:, pitch].mean(axis=0) > np.deg2rad(28))
        )
        if not self.active:
            return
        weights = dict(
            shoulder_pitch=0.35,
            shoulder_roll=0.24,
            shoulder_yaw=0.35,
            elbow=0.35,
            wrist_yaw=0.7,
            gripper=0.9,
            neck_yaw=0.65,
            neck_pitch=0.65,
        )
        self.weights = np.array(
            [weights.get(n.removeprefix("left_").removeprefix("right_"), 0.0) for n in names]
        )
        self.arm = gaussian_filter1d(angles, 0.04 / control_dt, axis=0)
        self.lead = round((delay_s + 0.020) / control_dt)
        self.level = 1.0

    def command(self, k, target, path_error_m=0.0):
        if not self.active:
            return target
        result = target.copy()
        ref = self.arm[min(len(self.arm) - 1, k + self.lead)]
        result += self.weights * (ref - target)
        # Favor the policy's balance strategy if the torso leaves the
        # intended horizontal path. Smooth the transition over several ticks.
        fraction = np.clip((0.065 - path_error_m) / 0.040, 0.33, 1.0)
        self.level += 0.25 * (fraction - self.level)
        return target + np.float32(self.level) * (result - target)


class DeepTracking:
    """Prepare a reference once, then issue a servo command per control frame."""

    def __init__(
        self,
        model,
        names,
        player,
        control_dt,
        voltage,
        delay_s,
        *,
        bodies,
        planner=servo_plan,
        precision=False,
    ):
        reference = _reference(names, bodies, player)
        _, root, foot_pos, angles, self.deep = reference
        self.arms = None
        self.active = self.deep or (precision and planted_gesture(root, foot_pos))
        if not self.active:
            if precision:
                self.arms = MovingArms(names, angles, foot_pos, control_dt, delay_s)
            return
        poses, feet = _fit(model, names, bodies, control_dt, reference)
        if not self.deep:
            # Neck PWM is limited. Respect the available speed instead of
            # requesting an unreachable instantaneous head turn.
            j = model.joint("neck_yaw").qposadr[0]
            motor = joint_servos()["neck_yaw"][1]
            step = 0.88 * motor.max_pwm * voltage / motor.kt * control_dt
            poses[:, j] = rate_envelope(poses[:, j], step)
            planner = servo_plan
        self.ankles = [names.index(f"{side}_ankle_pitch") for side in _SIDES]
        self.lo, self.hi = np.array([model.joint(n).range for n in names]).T
        self.rotation = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
        self.goals, self.omega = planner(model, poses, feet, control_dt, voltage, delay_s, names)

    def command(self, k, target, root_wxyz, ang, *, path_error_m=0.0):
        if not self.active:
            return self.arms.command(k, target, path_error_m) if self.arms else target
        measured = Rotation.from_quat(root_wxyz[[1, 2, 3, 0]])
        tilt = (measured.inv() * self.rotation[k]).as_rotvec()
        goal = self.goals[k].copy()
        correction = 0.8 * tilt[1] + 0.06 * (self.omega[k, 1] - ang[1])
        goal[self.ankles] += np.clip(correction, -0.24, 0.24)
        return np.clip(goal, self.lo, self.hi)
