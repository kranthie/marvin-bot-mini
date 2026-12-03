# Portions adapted from Isaac Lab (https://github.com/isaac-sim/IsaacLab), Copyright (c) 2022-2026,
# The Isaac Lab Project Developers, BSD-3-Clause (LICENSES/BSD-3-Clause-IsaacLab.txt). Modified for
# Marvin Bot Mini; the rest Apache-2.0.
# SPDX-License-Identifier: Apache-2.0 AND BSD-3-Clause
"""Reward terms for Marvin Bot Mini's tasks, from Marvin Bot's."""

import torch
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import quat_apply_inverse

from ..robot_cfg import SOLE_BELOW_FOOT_FRAME  # m, the foot link (ankle roll axis) to the sole


def foot_clearance(
    env,
    asset_cfg: SceneEntityCfg,
    command_name: str,
    target_height: float,
    std: float,
    tanh_mult: float = 2.0,
    reach: float = 0.07,
) -> torch.Tensor:
    """Reward moving feet for lifting their soles ``target_height`` above the ground around them.

    After the foot-clearance term in Isaac Lab's quadruped velocity task. On rough ground the
    ground is the highest of the pelvis height scanner's hits within ``reach`` of each foot, so a
    swinging foot is pushed over the step
    edge its toe (6 cm ahead of the ankle) is about to meet. Earlier, measured from the
    ground under the ankle, the policies lifted their feet 3.5 cm, caught 3 cm steps with their
    toes, and learned to stop at stairs instead. On flat ground z = 0. Zero for near-zero commands.

    Only swinging feet earn it: each foot's term is weighted by tanh of its speed, so a planted
    foot earns nothing. (Weighting the height error by speed instead, as Isaac Lab's quadruped
    term does, gave a planted foot the full reward; Marvin Bot's first flat policy learned to
    stand and shuffle.)
    """
    asset = env.scene[asset_cfg.name]
    feet = asset.data.body_pos_w.torch[:, asset_cfg.body_ids]  # (N, F, 3)
    ground = torch.zeros_like(feet[..., 2])
    if "height_scanner" in env.scene.sensors:
        hits = env.scene.sensors["height_scanner"].data.ray_hits_w.torch  # (N, R, 3)
        z = torch.nan_to_num(hits[..., 2], nan=-1e3, posinf=-1e3, neginf=-1e3)  # (N, R)
        d = torch.cdist(feet[..., :2], hits[..., :2])  # (N, F, R)
        near = torch.where(d < reach, z[:, None, :], torch.full_like(d, -1e3)).amax(dim=2)
        nearest = torch.gather(z, 1, d.argmin(dim=2))  # if no ray is within reach
        ground = torch.where(near > -1e2, near, nearest).clamp(min=-1e2)
    clearance = feet[..., 2] - SOLE_BELOW_FOOT_FRAME - ground
    speed = torch.linalg.norm(asset.data.body_lin_vel_w.torch[:, asset_cfg.body_ids, :2], dim=2)
    swinging = torch.tanh(tanh_mult * speed)
    reward = torch.mean(swinging * torch.exp(-torch.square(clearance - target_height) / std), dim=1)
    return reward * (torch.linalg.norm(env.command_manager.get_command(command_name), dim=1) > 0.1)


def feet_flat(env, sensor_cfg: SceneEntityCfg, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalize tilted feet in stance: the squared sine of each touching sole's tilt, summed.

    Without it the symmetric gait stood on the edges of its feet (about 11 degrees of tilt in
    stance in the MuJoCo check), which made pivoting on the spot fragile.
    """
    contact = env.scene.sensors[sensor_cfg.name].data.current_contact_time.torch[
        :, sensor_cfg.body_ids
    ]
    quat = env.scene[asset_cfg.name].data.body_quat_w.torch[:, asset_cfg.body_ids]  # (N, F, 4)
    down = torch.tensor([0.0, 0.0, -1.0], device=quat.device).expand(quat.shape[:-1] + (3,))
    g = quat_apply_inverse(quat.reshape(-1, 4), down.reshape(-1, 3)).reshape(down.shape)
    tilt = torch.sum(torch.square(g[..., :2]), dim=-1)
    return torch.sum(tilt * (contact > 0.0), dim=1)


def swing_feet_level(env, sensor_cfg: SceneEntityCfg, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalize tilted feet in swing: the squared sine of each airborne sole's tilt, summed.

    ``feet_flat``'s counterpart for the swing. With only the stance term, the policies swung
    their feet toe down by up to 30 degrees (heel high), which reads as a tilted heel and puts
    the toe first at a stair edge.
    """
    air = env.scene[sensor_cfg.name].data.current_air_time.torch[:, sensor_cfg.body_ids]
    quat = env.scene[asset_cfg.name].data.body_quat_w.torch[:, asset_cfg.body_ids]
    down = torch.tensor([0.0, 0.0, -1.0], device=quat.device).expand(quat.shape[:-1] + (3,))
    g = quat_apply_inverse(quat.reshape(-1, 4), down.reshape(-1, 3)).reshape(down.shape)
    tilt = torch.sum(torch.square(g[..., :2]), dim=-1)
    return torch.sum(tilt * (air > 0.0), dim=1)


_heat: dict[int, torch.Tensor] = {}
_rated: dict[int, torch.Tensor] = {}


def sustained_torque(
    env, asset_cfg: SceneEntityCfg, time_constant: float = 1.0, threshold: float = 0.8
) -> torch.Tensor:
    """Penalize joints that hold torque above their continuous rating.

    Each joint keeps a running average (``time_constant`` seconds) of (torque / rated torque)²,
    a stand-in for its winding heat; the penalty is the sum of how far those averages exceed
    ``threshold``. Short peaks cost nothing, holding a bent knee on a stair does. The real
    thermal time constant (minutes) is fitted on the bench; a short one keeps the signal inside
    a training episode.
    """
    from ..robot_cfg import joint_rated

    asset = env.scene[asset_cfg.name]
    ids = asset_cfg.joint_ids
    torque = asset.data.applied_torque.torch[:, ids]
    key = (id(env), str(ids))
    if key not in _rated:
        names = [
            asset.joint_names[i]
            for i in (ids if not isinstance(ids, slice) else range(len(asset.joint_names)))
        ]
        rated = joint_rated()
        _rated[key] = torch.tensor([rated[n] for n in names], device=torque.device)
    if key not in _heat or _heat[key].shape != torque.shape:
        _heat[key] = torch.zeros_like(torque)
    h = _heat[key]
    # episodes that just started: Isaac Lab counts the step before it computes the rewards and
    # zeroes the counter after, so a new episode's first reward sees 1, never 0
    h[env.episode_length_buf <= 1] = 0.0
    alpha = env.step_dt / time_constant
    h += alpha * (torch.square(torque / _rated[key]) - h)
    return torch.sum(torch.clamp(h - threshold, min=0.0), dim=1)


def forward_progress(env, command_name: str, asset_name: str = "robot") -> torch.Tensor:
    """Reward ground covered along the commanded direction, linearly, up to the command speed.

    The exponential tracking reward with a sharp width pays almost nothing for a slow climb, so
    at a stair the best-paying choice was to stand still at the bottom (rough v3 stopped in front
    of 10 cm stairs). This term pays a robot climbing at half the commanded speed half the reward.
    Zero for near-zero commands.
    """
    cmd = env.command_manager.get_command(command_name)[:, :2]
    speed = torch.linalg.norm(cmd, dim=1)
    direction = cmd / speed.clamp(min=1e-6)[:, None]
    vel = env.scene[asset_name].data.root_lin_vel_b.torch[:, :2]
    along = torch.sum(vel * direction, dim=1)
    # capped at the commanded speed: uncapped, v4 learned to lunge forward and fall
    progress = torch.clamp(along / speed.clamp(min=1e-6), min=0.0, max=1.0)
    return progress * (speed > 0.1)


def pelvis_height(
    env, asset_cfg: SceneEntityCfg, target: float, tolerance: float, asset_name: str = "robot"
) -> torch.Tensor:
    """Penalize a pelvis carried low: how far it sits below ``target - tolerance`` above the
    lower foot, in metres.

    Measured from the lower foot so it holds on stairs (the trailing foot going up, the leading
    one going down). Nothing else rewarded height, and on Marvin Bot (this term is its) rough v6
    stood with its knees at 95 degrees and its pelvis 19 cm below the stance height, and climbed
    8 cm low; its flat v4 walked 2-3 cm low.
    ``target`` is the stance height of the pelvis above the foot frames; the tolerance leaves the
    knee room to flex in stance and on a step.
    """
    asset = env.scene[asset_name]
    feet = asset.data.body_pos_w.torch[:, asset_cfg.body_ids, 2]
    height = asset.data.root_pos_w.torch[:, 2] - feet.min(dim=1).values
    return torch.clamp(target - tolerance - height, min=0.0)


def stand_pose(env, asset_cfg: SceneEntityCfg, command_name: str) -> torch.Tensor:
    """Penalize leg joints away from the default stance while commanded to stand still (L1, rad)."""
    asset = env.scene[asset_cfg.name]
    q = asset.data.joint_pos.torch[:, asset_cfg.joint_ids]
    q0 = asset.data.default_joint_pos.torch[:, asset_cfg.joint_ids]
    still = torch.linalg.norm(env.command_manager.get_command(command_name), dim=1) < 0.1
    return torch.sum(torch.abs(q - q0), dim=1) * still


_rule: dict = {}


def torque_over_rule(env, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalize joint torque above the torque rule's peak (robot.yaml: 60% of stall at the empty
    pack): the squared excess over the limit, as a fraction of it, summed over the joints. A
    position servo saturates at stall whenever its target jumps, and the margin the rule keeps
    is for the fitted model's errors, a sagging pack and wear."""
    from ..robot_cfg import joint_rule_peak

    asset = env.scene[asset_cfg.name]
    ids = asset_cfg.joint_ids
    torque = asset.data.applied_torque.torch[:, ids]
    key = (id(env), str(ids))  # per joint set: two terms may watch different joints
    if key not in _rule:
        idx = ids if not isinstance(ids, slice) else range(len(asset.joint_names))
        peak = joint_rule_peak()
        _rule[key] = torch.tensor([peak[asset.joint_names[i]] for i in idx], device=torque.device)
    excess = torch.clamp(torque.abs() / _rule[key] - 1.0, min=0.0)
    return torch.sum(torch.square(excess), dim=1)


_burst: dict[tuple, torch.Tensor] = {}


def torque_burst(
    env, asset_cfg: SceneEntityCfg, allowed_s: float = 0.02, margin: float = 0.95
) -> torch.Tensor:
    """Penalize a joint held above the torque rule's peak for longer than ``allowed_s``.

    The rule (robot.yaml, ``moving``) lets a joint saturate for 50 ms at a stretch; the MuJoCo
    check fails a policy on the longest such burst. ``torque_over_rule`` pays for how far over the
    limit a joint goes, not for how long: rough v1 held a knee above it for 58-164 ms, and at four
    times that term's weight it no longer climbed 4 cm stairs. This term counts each joint's
    unbroken time above ``margin`` of the limit and costs, per step, the control steps by which
    it outlasts ``allowed_s``, so a short spike is free and a long one costs more each step. The
    torque is sampled once per control step (20 ms), hence the shorter allowance and the margin.
    """
    from ..robot_cfg import joint_rule_peak

    asset = env.scene[asset_cfg.name]
    ids = asset_cfg.joint_ids
    torque = asset.data.applied_torque.torch[:, ids]
    key = (id(env), str(ids))  # per joint set: two terms may watch different joints
    if key not in _rule:
        idx = ids if not isinstance(ids, slice) else range(len(asset.joint_names))
        peak = joint_rule_peak()
        _rule[key] = torch.tensor([peak[asset.joint_names[i]] for i in idx], device=torque.device)
    if key not in _burst or _burst[key].shape != torque.shape:
        _burst[key] = torch.zeros_like(torque)
    t = _burst[key]
    t[env.episode_length_buf <= 1] = 0.0  # a new episode (see sustained_torque)
    over = torque.abs() > margin * _rule[key]
    t.copy_((t + env.step_dt) * over)
    return torch.sum(torch.clamp(t - allowed_s, min=0.0), dim=1) / env.step_dt


def pelvis_roll(env, asset_name: str = "robot") -> torch.Tensor:
    """Penalize the pelvis rolling sideways: the squared sine of its roll (gravity's sideways
    component in the pelvis frame).

    The waist only turns, so the torso rolls with the pelvis. Under the general flat-orientation
    term, which costs 0.02 at 8 degrees, Marvin Bot's flat v6 and rough v8 leaned 7-8 degrees
    over each stance foot, a waddle of 20 degrees peak to peak (sim/mujoco/check_policy.py's sway
    readout).
    """
    return torch.square(env.scene[asset_name].data.projected_gravity_b.torch[:, 1])


def feet_width(
    env, asset_cfg: SceneEntityCfg, command_name: str, target: float, tolerance: float
) -> torch.Tensor:
    """Penalize a step width (feet apart across the pelvis heading) more than ``tolerance`` from
    ``target``, in metres, while walking.

    From Marvin Bot, whose hips are 20 cm apart: its waddling policies put their feet 18-22 cm
    apart walking and 28-31 cm at 1 m/s, so the pelvis had to travel 8-10 cm side to side to stay
    over each foot. The mini's hips are 9 cm apart (the target in velocity_env_cfg.py).
    """
    asset = env.scene[asset_cfg.name]
    feet = asset.data.body_pos_w.torch[:, asset_cfg.body_ids, :2]  # (N, 2, 2)
    heading = asset.data.heading_w.torch
    side = torch.stack([-torch.sin(heading), torch.cos(heading)], dim=1)
    width = torch.abs(torch.sum((feet[:, 0] - feet[:, 1]) * side, dim=1))
    moving = torch.linalg.norm(env.command_manager.get_command(command_name), dim=1) > 0.1
    return torch.clamp(torch.abs(width - target) - tolerance, min=0.0) * moving


def upright(env, asset_name: str = "robot") -> torch.Tensor:
    """The pelvis's uprightness, 0 lying or upside down to 1 upright: minus gravity's z in the
    pelvis frame, clamped at 0 (get-up task)."""
    g = env.scene[asset_name].data.projected_gravity_b.torch
    return torch.clamp(-g[:, 2], min=0.0)


def pelvis_up(env, target: float, asset_name: str = "robot") -> torch.Tensor:
    """The pelvis's height above the floor as a fraction of ``target``, 0 to 1, times its
    uprightness (get-up task). Paid for height alone, a first policy propped its pelvis up at
    standing height head down on its arms."""
    asset = env.scene[asset_name]
    z = asset.data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]
    up = torch.clamp(-asset.data.projected_gravity_b.torch[:, 2], min=0.0)
    return torch.clamp(z / target, 0.0, 1.0) * up


def _stood(env, target: float, asset_name: str) -> torch.Tensor:
    asset = env.scene[asset_name]
    z = asset.data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]
    return (z > 0.9 * target) & (-asset.data.projected_gravity_b.torch[:, 2] > 0.95)


def stood_pose(env, asset_cfg: SceneEntityCfg, target: float, std: float = 0.5) -> torch.Tensor:
    """Once up (pelvis above 90% of ``target``, within 18 degrees of upright), how close the
    joints are to the default stance: exp(-sum of squared errors / std^2), else 0 (get-up)."""
    asset = env.scene[asset_cfg.name]
    q = asset.data.joint_pos.torch[:, asset_cfg.joint_ids]
    q0 = asset.data.default_joint_pos.torch[:, asset_cfg.joint_ids]
    near = torch.exp(-torch.sum(torch.square(q - q0), dim=1) / std**2)
    return near * _stood(env, target, asset_cfg.name)


def stood_still(env, target: float, asset_name: str = "robot") -> torch.Tensor:
    """Once up, the pelvis's squared speed and angular speed: stand still (get-up task)."""
    asset = env.scene[asset_name]
    v = torch.sum(torch.square(asset.data.root_lin_vel_b.torch), dim=1)
    w = torch.sum(torch.square(asset.data.root_ang_vel_b.torch), dim=1)
    return (v + 0.1 * w) * _stood(env, target, asset_name)
