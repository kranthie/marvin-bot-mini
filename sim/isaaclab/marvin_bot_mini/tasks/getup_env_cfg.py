# SPDX-License-Identifier: Apache-2.0
"""Getting up from the floor, face down or face up, for Marvin Bot Mini (requirement R13).

MarvinBotMini-GetUp-Flat starts most episodes with the robot dropped on its front or back
(events.reset_lying) and pays it for getting the pelvis up and upright, then for standing still in
the default stance; a tenth start standing, so it also learns to stay up. Unlike walking, the
policy drives the arms and the waist as well as the legs: the arms push off the floor. The servo
torque rule is penalised on every joint it drives, as on the legs when walking, since a get-up
leans on the shoulders and knees near stall (sim/mujoco/check_torques.py's push-up, sit-up and
crouch-rise poses pass the rule held still).

The scene, servo model, sensors, their noise and lag, and the payload and friction randomisation
are the flat walking task's (velocity_env_cfg.py). The actor sees the IMU gyro and gravity, the
joints and its last action; the critic also the pelvis's velocity and height. No episode ends
early: a robot that falls again gets up again.
"""

from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import UniformNoiseCfg as Unoise
from isaaclab_tasks.core.velocity import mdp

from ..robot_cfg import LEG_JOINTS, STANCE_PELVIS_Z
from .events import reset_lying
from .rewards import (
    pelvis_up,
    stood_pose,
    stood_still,
    sustained_torque,
    torque_burst,
    torque_over_rule,
    upright,
)
from .velocity_env_cfg import OBS_LAG, MiniFlatEnvCfg

# the joints the policy drives; the neck, wrists and pincers are held at the default pose
GETUP_JOINTS = [
    *LEG_JOINTS,
    "waist_yaw",
    ".*_shoulder_pitch",
    ".*_shoulder_roll",
    ".*_shoulder_yaw",
    ".*_elbow",
]
DRIVEN = SceneEntityCfg("robot", joint_names=GETUP_JOINTS)


@configclass
class GetUpObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        base_ang_vel = ObsTerm(
            func=mdp.imu_ang_vel,
            params={"asset_cfg": SceneEntityCfg("imu")},
            noise=Unoise(n_min=-0.2, n_max=0.2),
            **OBS_LAG,
        )
        projected_gravity = ObsTerm(
            func=mdp.projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05), **OBS_LAG
        )
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel, noise=Unoise(n_min=-0.01, n_max=0.01), **OBS_LAG
        )
        joint_vel = ObsTerm(func=mdp.joint_vel_rel, noise=Unoise(n_min=-0.5, n_max=0.5), **OBS_LAG)
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    @configclass
    class CriticCfg(PolicyCfg):
        base_lin_vel = ObsTerm(func=mdp.base_lin_vel)
        base_height = ObsTerm(func=mdp.base_pos_z)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class GetUpRewards:
    # get up: the pelvis upright and at its standing height, both paid all the way, so lying
    # still earns nothing and a half-raised robot earns half
    upright = RewTerm(func=upright, weight=1.0)
    pelvis_up = RewTerm(func=pelvis_up, weight=2.0, params={"target": STANCE_PELVIS_Z})
    # then stand: the default stance, still. Broad (std 1.5 rad over the 21 joints): at 0.5 it
    # paid almost nothing short of the stance itself, and a first policy stayed kneeling upright
    stood_pose = RewTerm(
        func=stood_pose,
        weight=4.0,
        params={"asset_cfg": DRIVEN, "target": STANCE_PELVIS_Z, "std": 1.5},
    )
    stood_still = RewTerm(func=stood_still, weight=-1.0, params={"target": STANCE_PELVIS_Z})
    # the servos: the torque rule's peak and its 50 ms limit, heat, and smooth commands
    torque_over_rule = RewTerm(func=torque_over_rule, weight=-1.0, params={"asset_cfg": DRIVEN})
    torque_burst = RewTerm(func=torque_burst, weight=-1.0, params={"asset_cfg": DRIVEN})
    sustained_torque = RewTerm(func=sustained_torque, weight=-0.1, params={"asset_cfg": DRIVEN})
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.01)
    joint_vel = RewTerm(func=mdp.joint_vel_l2, weight=-1.0e-3, params={"asset_cfg": DRIVEN})
    dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-1.0e-7, params={"asset_cfg": DRIVEN})
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-1.0, params={"asset_cfg": DRIVEN})


@configclass
class MiniGetUpEnvCfg(MiniFlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.episode_length_s = 10.0
        # lying down, every box can touch the floor
        newton_mjwarp = self.sim.physics.newton_mjwarp
        newton_mjwarp.solver_cfg.njmax = 800
        newton_mjwarp.solver_cfg.nconmax = 160
        self.observations = GetUpObservationsCfg()
        self.rewards = GetUpRewards()
        self.actions.joint_pos.joint_names = GETUP_JOINTS
        self.actions.joint_pos.scale = 0.5
        # no command: the velocity command is left standing still and not observed
        cmd = self.commands.base_velocity
        cmd.rel_standing_envs = 1.0
        cmd.ranges.lin_vel_x = cmd.ranges.lin_vel_y = cmd.ranges.ang_vel_z = (0.0, 0.0)
        self.curriculum.forward_speed = None
        # only the time limit ends an episode
        self.terminations.bad_orientation = None
        self.terminations.base_height = None
        # events: start lying down; no pushes, and the upper body is the policy's
        self.events.reset_base = EventTerm(
            func=reset_lying, mode="reset", params={"asset_cfg": SceneEntityCfg("robot")}
        )
        self.events.reset_robot_joints = None
        self.events.push_robot = None
        self.events.upper_body_motion = None
