"""Event terms for Marvin Bot Mini's tasks."""

import torch
from isaaclab.managers import SceneEntityCfg

from ..robot_cfg import COUPLED_LIMITS, PACK


def randomize_pack_voltage(env, env_ids: torch.Tensor, asset_cfg: SceneEntityCfg) -> None:
    """One pack voltage per robot, for all its servos.

    Each servo model is its own actuator group and draws its own voltage at reset
    (robot_cfg.ServoActuator), which would leave a robot's leg servos on an empty pack and its
    arm servos on a full one. This runs after that reset and gives every group the same draw.
    """
    asset = env.scene[asset_cfg.name]
    n = len(env_ids) if not isinstance(env_ids, slice) else env.scene.num_envs
    v = PACK["v_empty"] + (PACK["v_full"] - PACK["v_empty"]) * torch.rand(
        (n, 1), device=asset.device
    )
    for actuator in asset.actuators.values():
        if hasattr(actuator, "_v"):
            actuator._v[env_ids] = v


def _coupled_floor(names: list[str], target: torch.Tensor) -> torch.Tensor:
    """``target`` (rad, joints ``names``) with robot.yaml's coupled limits kept: a joint's lowest
    angle, set by another joint's (the shoulder roll by the shoulder pitch)."""
    for c in COUPLED_LIMITS:
        for side in ("left", "right"):
            joint, by = (c[k].replace("{side}", side) for k in ("joint", "by"))
            if joint not in names or by not in names:
                continue
            pts = torch.tensor(c["min"], device=target.device).deg2rad()  # (by, lowest) pairs
            x = target[:, names.index(by)].clamp(pts[0, 0], pts[-1, 0])
            k = torch.bucketize(x, pts[1:-1, 0].contiguous())
            u = (x - pts[k, 0]) / (pts[k + 1, 0] - pts[k, 0])
            low = pts[k, 1] + u * (pts[k + 1, 1] - pts[k, 1])
            i = names.index(joint)
            target[:, i] = torch.maximum(target[:, i], low)
    return target


def randomize_joint_targets(
    env, env_ids: torch.Tensor, asset_cfg: SceneEntityCfg, fraction: float = 0.5
) -> None:
    """Send the joints in ``asset_cfg`` to random position targets.

    Targets are drawn uniformly from the soft joint limits and pulled ``fraction`` of the way from
    the default pose, so the servos move the joints there at their own speed and torque limits.
    """
    asset = env.scene[asset_cfg.name]
    ids = asset_cfg.joint_ids
    limits = asset.data.soft_joint_pos_limits.torch[env_ids][:, ids]
    default = asset.data.default_joint_pos.torch[env_ids][:, ids]
    sample = limits[..., 0] + torch.rand_like(default) * (limits[..., 1] - limits[..., 0])
    target = default + fraction * (sample - default)
    names = asset.joint_names if isinstance(ids, slice) else [asset.joint_names[i] for i in ids]
    target = _coupled_floor(names, target)
    asset.actuators.target_command.set_position_index(value=target, joint_ids=ids, env_ids=env_ids)


def reset_lying(
    env,
    env_ids: torch.Tensor,
    asset_cfg: SceneEntityCfg,
    standing_share: float = 0.1,
    height: float = 0.15,
    tilt: float = 0.3,
    joint_fraction: float = 0.3,
    crouch_share: float = 0.0,
) -> None:
    """Start an episode lying down for the get-up task: face down or face up, at random.

    The pelvis starts ``height`` above the floor, pitched 90 degrees forward (face down) or back
    (face up) and tilted up to ``tilt`` rad about each axis, at any heading, and drops; the joints
    start ``joint_fraction`` of the way from the default pose to a random pose within their limits.
    ``standing_share`` of the episodes start standing in the default pose instead, so the policy
    also learns to stay up, and ``crouch_share`` in a crouch, feet flat (knee 90 degrees, hip 56,
    ankle 42, the pelvis pitched 8 degrees forward and 0.22 m up: sim/mujoco/check_torques.py's
    balanced squat), the step from kneeling to standing that a policy trained only from the floor
    did not find. Every joint's servo target is set to the default pose; the policy's actions then
    override the joints it drives.
    """
    from isaaclab.utils import math as math_utils

    asset = env.scene[asset_cfg.name]
    dev = asset.device
    if isinstance(env_ids, slice):
        env_ids = torch.arange(env.scene.num_envs, device=dev)[env_ids]
    n = len(env_ids)
    root = asset.data.default_root_pose.torch[env_ids].clone()
    root[:, :3] += env.scene.env_origins[env_ids]
    u = torch.rand(n, device=dev)
    lying = u >= standing_share + crouch_share
    crouch = (u >= standing_share) & ~lying
    side = torch.where(torch.rand(n, device=dev) < 0.5, 1.0, -1.0)  # +1 face down, -1 face up
    rand = lambda lo, hi: lo + (hi - lo) * torch.rand(n, device=dev)  # noqa: E731
    roll = rand(-tilt, tilt)
    pitch = side * torch.pi / 2 + rand(-tilt, tilt)
    yaw = rand(-torch.pi, torch.pi)
    down = math_utils.quat_from_euler_xyz(roll, pitch, yaw)
    zero = torch.zeros_like(yaw)
    up = math_utils.quat_from_euler_xyz(zero, torch.where(crouch, zero + 0.1396, zero), yaw)
    root[:, 3:7] = math_utils.quat_mul(root[:, 3:7], torch.where(lying[:, None], down, up))
    root[:, 2] = torch.where(lying, env.scene.env_origins[env_ids, 2] + height, root[:, 2])
    root[:, 2] = torch.where(crouch, env.scene.env_origins[env_ids, 2] + 0.225, root[:, 2])
    asset.write_root_pose_to_sim_index(root_pose=root, env_ids=env_ids)
    asset.write_root_velocity_to_sim_index(
        root_velocity=torch.zeros(n, 6, device=dev), env_ids=env_ids
    )
    default = asset.data.default_joint_pos.torch[env_ids].clone()
    limits = asset.data.soft_joint_pos_limits.torch[env_ids]
    sample = limits[..., 0] + torch.rand_like(default) * (limits[..., 1] - limits[..., 0])
    q = torch.where(lying[:, None], default + joint_fraction * (sample - default), default)
    for names, deg in ((".*_hip_pitch", 56.0), (".*_knee", 90.0), (".*_ankle_pitch", 42.0)):
        ids, _ = asset.find_joints(names)
        q[:, ids] = torch.where(
            crouch[:, None], torch.full_like(q[:, ids], deg * torch.pi / 180), q[:, ids]
        )
    asset.write_joint_position_to_sim_index(position=q, env_ids=env_ids)
    asset.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q), env_ids=env_ids)
    asset.actuators.target_command.set_position_index(value=default, env_ids=env_ids)
