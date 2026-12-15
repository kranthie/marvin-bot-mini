"""Add Marvin Bot Mini to a ProtoMotions checkout: its MJCF, a retargeting URDF and a robot config.

ProtoMotions (github.com/NVlabs/ProtoMotions) trains motion-tracking policies from human motion
retargeted to a robot. Everything written here is generated from the description, so rerun this
after any change to it (as tools/build_urdf.py is rerun). Adapted from Marvin Bot's.

  protomotions/data/assets/mjcf/marvin_bot_mini.xml      the robot for simulation: the URDF's
      links, inertias and collision boxes, a free base, the servos' armature and stall torque,
      and a 1 g hand body at each wrist, on the palm, which the tracker scores; the arms collide
      with the body and each other
  protomotions/data/assets/urdf/for_retargeting/marvin_bot_mini.urdf
      the URDF without visuals, plus the frames the retargeter matches human keypoints to: a toe
      6 cm ahead of each ankle, a hand frame at each wrist pointing down the forearm, and a torso
      frame (see TORSO_FRAME)
  protomotions/robot_configs/marvin_bot_mini.py     joint gains, effort and speed limits, stance,
      the bodies tracked, and registration in robot_configs/factory.py
  examples/experiments/mimic/mlp_bm_marvin_bot_mini.py   the tracker: upstream's mlp_bm_l2c2.py
      (BeyondMimic) with the changes in EXPERIMENT_EDITS
  protomotions/envs/rewards/marvin_bot_mini.py       the tracker's extra reward terms
  protomotions/simulator/newton/marvin_bot_mini.py   Newton with the servos' spread: each robot
      in training draws its pack voltage and its servos' kt, R and firmware gain as the walking
      policies do (sim/isaaclab/README.md), which scale its joints' PD gains

The servos are ProtoMotions' built-in PD standing in for the servo model (sim/servo_model.py):
at small errors the servo is a PD with stiffness kt * firmware_kp * error_gain * v / R and
damping kt² / R, its torque capped at stall, at the pack's nominal voltage (joint_specs()).
sim/motion/replay_mujoco.py checks the tracker on the full servo model.

Usage (in the ProtoMotions environment, which has mujoco and pyyaml):
  python sim/motion/setup_protomotions.py /path/to/ProtoMotions [--covers]

--covers builds the MJCF from the URDF with the shells (the same joints and collision boxes, the
shells' mass added); the retargeting URDF is the same either way.
"""

import argparse
import math
import re
import sys
from pathlib import Path

import mujoco
import yaml

ROOT = Path(__file__).resolve().parents[2]
DESC = ROOT / "description"
URDF = DESC / "urdf" / "marvin_bot_mini.urdf"
NAME = "marvin_bot_mini"
SIDES = ("left", "right")
ARMS = tuple(
    f"{s}_{part}"
    for s in SIDES
    for part in ("shoulder", "upper_arm", "forearm", "palm", "jaw", "hand")
)
_robot = yaml.safe_load((DESC / "robot.yaml").read_text())
_acts = yaml.safe_load((DESC / "actuators.yaml").read_text())
TOE = 0.06  # m ahead of the ankle axis, at its height (G1's 15 cm toe frame, scaled)
FOREARM = _robot["dimensions"]["forearm"]  # elbow axis to the wrist, where the hand frame is
HAND = math.pi  # the forearm frame's z points up the forearm; the hand frame's points down it
# The retargeter puts a torso keypoint 0.18 m ahead of and 0.03 m above a frame called
# torso_link (G1's, at its waist). As on Marvin Bot, the retargeting URDF calls the real torso
# torso_body and adds this frame below it, so the keypoint lands where retarget_mini.py puts the
# source's torso point: 3.7 cm ahead of and 2.2 cm above the hips (Marvin Bot's 9 and 5.5 cm,
# scaled by the shoulders' height above the hips). The simulated pivot follows the CAD.
_waist = yaml.safe_load((DESC / "skeleton.yaml").read_text())["joints"]["waist_yaw"]["xyz"]
TORSO_FRAME = (0.037 - 0.18 - _waist[0], -_waist[1], 0.022 - 0.03 - _waist[2])
MOTION_POSE: dict = {}  # robot.yaml's stance as it is (wrists and pincers at 0)
V_NOMINAL = _robot["power"]["pack"]["v_nominal"]


def joint_specs() -> dict[str, dict]:
    """Per joint: the servo as an equivalent PD at the nominal pack voltage (stiffness, damping),
    its stall torque (effort), no-load speed and rated torque at that voltage, and armature."""
    out = {}
    for m in _robot["motors"]:
        a = _acts[m["model"]]
        sm = a["model"]
        # a servo set to a torque limit has that share of its stall torque and its speed
        v = V_NOMINAL / a["v_rated"] * m.get("torque_limit", 1.0)
        for side in SIDES if "{side}" in m["name"] else (None,):
            (j,) = (d.replace("{side}", side) if side else d for d in m["drives"])
            out[j] = dict(
                kp=round(sm["kt"] * sm["firmware_kp"] * sm["error_gain"] * V_NOMINAL / sm["R"], 3),
                # the back-EMF, plus the model's viscous friction once the bench fit gives one
                kd=round(sm["kt"] ** 2 / sm["R"] + sm.get("friction_viscous", 0.0), 4),
                effort=a["stall_torque"] * v,
                speed=a["no_load_speed_rpm"] * 2 * math.pi / 60 * v,
                rated=a["rated_torque"],
                armature=sm["armature"],
                friction=sm.get("friction_coulomb", 0.0),
            )
    return out


CONFIG = """# Generated by sim/motion/setup_protomotions.py (marvin-bot-mini). Do not edit.
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

from protomotions.components.pose_lib import ControlInfo
from protomotions.robot_configs.base import (
    ControlConfig,
    ControlType,
    RobotAssetConfig,
    RobotConfig,
    SimulatorParams,
)
from protomotions.simulator.isaaclab.config import IsaacLabPhysXParams, IsaacLabSimParams
from protomotions.simulator.newton.config import NewtonSimParams

CONTROL = {control}
DEFAULT_JOINT_POS = {stance}


@dataclass
class MarvinBotMiniRobotConfig(RobotConfig):
    semantic_forward_axis_xy: Tuple[float, float] = (1.0, 0.0)
    common_naming_to_robot_body_names: Dict[str, List[str]] = field(
        default_factory=lambda: {{
            "all_left_foot_bodies": ["left_foot_link"],
            "all_right_foot_bodies": ["right_foot_link"],
            "all_left_hand_bodies": ["left_hand_link"],
            "all_right_hand_bodies": ["right_hand_link"],
            "head_body_name": ["head_link"],
            "torso_body_name": ["torso_link"],
        }}
    )
    trackable_bodies_subset: List[str] = field(
        default_factory=lambda: [
            "torso_link",
            "head_link",
            "left_foot_link",
            "right_foot_link",
            "left_hand_link",
            "right_hand_link",
        ]
    )
    default_root_height: float = {root_height}
    default_dof_pos: Dict[str, float] = field(default_factory=lambda: DEFAULT_JOINT_POS)
    anchor_body_name: str = "torso_link"
    asset: RobotAssetConfig = field(
        default_factory=lambda: RobotAssetConfig(asset_file_name="mjcf/marvin_bot_mini.xml")
    )
    control: ControlConfig = field(
        default_factory=lambda: ControlConfig(
            control_type=ControlType.BUILT_IN_PD,
            override_control_info={{
                name: ControlInfo(
                    stiffness=c[0],
                    damping=c[1],
                    effort_limit=c[2],
                    velocity_limit=c[3],
                    armature=c[4],
                )
                for name, c in CONTROL.items()
            }},
        )
    )
    simulation_params: SimulatorParams = field(
        default_factory=lambda: SimulatorParams(
            isaaclab=IsaacLabSimParams(
                fps=200,
                decimation=4,
                physx=IsaacLabPhysXParams(num_position_iterations=8, num_velocity_iterations=4),
            ),
            newton=NewtonSimParams(fps=200, decimation=4),
        )
    )
"""

REWARDS = '''"""Extra reward terms for Marvin Bot Mini's tracker.

Generated by sim/motion/setup_protomotions.py (marvin-bot-mini).
"""

import torch
from torch import Tensor


def compute_joint_pos_rew(
    current_dof_pos: Tensor, ref_dof_pos: Tensor, sigma: float, joints: list[int]
) -> Tensor:
    """exp(-mean squared joint-angle error / sigma^2), over the given joints."""
    err = current_dof_pos[..., joints] - ref_dof_pos[..., joints]
    return torch.exp(-(err**2).mean(-1) / sigma**2)


def compute_servo_load_rew(
    dof_pos: Tensor,
    dof_vel: Tensor,
    pd_target: Tensor | None,
    kp: list[float],
    kd: list[float],
    effort: list[float],
    rated: list[float],
    free: float,
) -> Tensor:
    """Sum over joints of (|torque| / rated - free)^2 where positive: the servos' load.

    The torque is the joint PD's (kp (target - q) - kd q', capped at effort), worked out here
    because the simulator's built-in PD does not report it."""
    if pd_target is None:
        return torch.zeros(dof_pos.shape[0], device=dof_pos.device)
    t = lambda x: torch.tensor(x, device=dof_pos.device, dtype=dof_pos.dtype)  # noqa: E731
    tau = (t(kp) * (pd_target - dof_pos) - t(kd) * dof_vel).clamp(-t(effort), t(effort))
    return ((tau.abs() / t(rated) - free).clamp(min=0) ** 2).sum(-1)
'''

_pack = _robot["power"]["pack"]
SIMULATOR = f'''"""Newton with Marvin Bot Mini's servo spread, for training its tracker.

Generated by sim/motion/setup_protomotions.py (marvin-bot-mini). The built-in PD stands in for
each servo with stiffness kt * firmware_kp * v / R and damping kt^2 / R at the nominal pack
voltage. Here each robot draws its pack voltage ({_pack["v_empty"]}-{_pack["v_full"]} V)
and each of its servos its kt, R and firmware gain within +-10%, as the walking policies train
with, and its joints' gains are scaled to match. The stall torque cap is left as it is.
"""

import torch
import warp as wp
from newton.solvers import SolverNotifyFlags

from protomotions.simulator.newton.simulator import NewtonSimulator

V_RANGE = ({_pack["v_empty"]}, {_pack["v_full"]})
V_NOMINAL = {V_NOMINAL}
SPREAD = 0.1


class MarvinBotMiniNewtonSimulator(NewtonSimulator):
    def _apply_domain_randomization_if_needed(self) -> None:
        super()._apply_domain_randomization_if_needed()
        if self._domain_randomization is None:
            return
        ke_wp = self.robot_view.get_attribute("joint_target_ke", self.model)
        kd_wp = self.robot_view.get_attribute("joint_target_kd", self.model)
        ke, kd = wp.to_torch(ke_wp), wp.to_torch(kd_wp)

        def spread():
            return 1 + SPREAD * (2 * torch.rand(ke.shape, device=ke.device) - 1)

        kt, r, gain = spread(), spread(), spread()
        base = ke.clone()
        v = V_RANGE[0] + (V_RANGE[1] - V_RANGE[0]) * torch.rand(ke.shape[0], device=ke.device)
        v = v.view(-1, *[1] * (ke.dim() - 1))
        ke *= v / V_NOMINAL * kt * gain / r
        kd *= kt**2 / r
        self.robot_view.set_attribute("joint_target_ke", self.model, ke_wp)
        self.robot_view.set_attribute("joint_target_kd", self.model, kd_wp)
        self.solver.notify_model_changed(SolverNotifyFlags.JOINT_DOF_PROPERTIES)
        s = ke / base
        print(f"[INFO] Servo spread: joint stiffness x{{s.min():.2f}}-{{s.max():.2f}}")
'''

FACTORY_BRANCH = """    elif robot_name == "marvin_bot_mini":
        from protomotions.robot_configs.marvin_bot_mini import MarvinBotMiniRobotConfig

        config = MarvinBotMiniRobotConfig()
"""


# The bodies the tracker's body rewards score: BeyondMimic's 14 (its G1 pelvis, hip roll, knee,
# ankle roll, torso, shoulder roll, elbow and wrist links) on the mini (the hand bodies at the
# wrists), plus the head, as on Marvin Bot. Without
# the head nothing scored the neck, and the trained tracker shook it: the head turned at 46-60°/s
# RMS standing still against 1-3°/s in the reference (upstream scores every body)
TRACKED_BODIES = [
    "pelvis",
    "head_link",
    *(f"{s}_{b}" for s in SIDES for b in ("hip_roll_link", "shin_link", "foot_link")),
    "torso_link",
    *(f"{s}_{b}" for s in SIDES for b in ("shoulder_roll_link", "forearm_link", "hand_link")),
]
# The tracker experiment: upstream's BeyondMimic config, edited. Each (old, new) must match once.
EXPERIMENT_UPSTREAM = "examples/experiments/mimic/mlp_bm_l2c2.py"
EXPERIMENT_EDITS = [
    # BeyondMimic's global anchor position reward and a fell-behind termination, left out
    # upstream: without them nothing rewards keeping up with the reference, and the trackers
    # stood still
    (
        "        global_anchor_ori_rew_factory,\n",
        "        global_anchor_ori_rew_factory,\n"
        "        global_anchor_pos_rew_factory,\n"
        "        anchor_pos_error_term_factory,\n",
    ),
    (
        '        "fall": anchor_height_error_term_factory(threshold=0.25),\n',
        '        "fall": anchor_height_error_term_factory(threshold=0.25),\n'
        '        "behind": anchor_pos_error_term_factory(threshold=0.5),\n',
    ),
    (
        '        "global_anchor_ori": global_anchor_ori_rew_factory(weight=0.5, sigma=0.4),\n',
        '        "global_anchor_ori": global_anchor_ori_rew_factory(weight=0.5, sigma=0.4),\n'
        '        "global_anchor_pos": global_anchor_pos_rew_factory(weight=0.5, sigma=0.3),\n',
    ),
    # a penalty for each foot whose ground contact differs from the reference's (upstream's
    # other mimic experiments have it at -0.1): with body positions alone the trackers walked by
    # hopping, both feet down 70% of the time and both up 20%, where the reference steps; at
    # -0.5 they still hopped (both up 11%), at -2.0 they step (both up 1-2%)
    (
        '        "action_rate": action_rate_l2_factory(weight=-0.1),\n',
        '        "action_rate": action_rate_l2_factory(weight=-0.1),\n'
        '        "contact_match": contact_match_rew_factory(weight=-2.0),\n',
    ),
    # the observations normalised and clipped at 20 standard deviations, not 5: most clips stand
    # with the arms down, so at 5 the policy could not see a knee past 84 deg, a hip past 55 deg
    # (in the targets), a shoulder past 111 deg or the neck past 31 deg, and the squat, the
    # pick-up, the raised arms, the two-hand wave and the look-around each stopped there
    ("            norm_clamp_value=5,\n", "            norm_clamp_value=20,\n"),
    ("        norm_clamp_value=5.0,\n", "        norm_clamp_value=20.0,\n"),
    (
        "        anchor_pos_error_term_factory,\n",
        "        anchor_pos_error_term_factory,\n        contact_match_rew_factory,\n"
        "        relative_body_pos_error_term_factory,\n",
    ),
    # end the episode when any body is over 25 cm from the reference's, relative to the torso,
    # as ProtoMotions' deployed G1 tracker does (g1-bones-deploy): without it an arm left at the
    # side cost little, and the trackers' hands were 40-75 cm off in the arm skills
    (
        '        "behind": anchor_pos_error_term_factory(threshold=0.5),\n',
        '        "behind": anchor_pos_error_term_factory(threshold=0.5),\n'
        '        "bad_motion_body_pos": relative_body_pos_error_term_factory(threshold=0.25),\n',
    ),
    # BeyondMimic scores 14 key bodies (pelvis, hips, knees, ankles, torso, shoulders, elbows,
    # wrists); upstream scores all of them, which averages a raised arm's error over Marvin Bot's
    # 28 bodies (motor links among them), and the trackers left the arms at the sides: reaching
    # forward, the reference's shoulder went to 139 deg and the robot's to 12
    (
        "    return EnvConfig(\n        ref_contact_smooth_window=7,",
        "    import torch\n\n"
        f"    key_bodies = {TRACKED_BODIES!r}\n"
        "    key_bodies = torch.tensor(\n"
        "        [robot_cfg.kinematic_info.body_names.index(b) for b in key_bodies]\n"
        "    )\n"
        "    for key in (\n"
        '        "relative_body_pos", "relative_body_ori", "body_lin_vel", "body_ang_vel"\n'
        "    ):\n"
        '        reward_components[key].static_params["body_indices"] = key_bodies\n\n'
        "    return EnvConfig(\n        ref_contact_smooth_window=7,",
    ),
    # a looser body velocity term and more exploration
    (
        '        "body_lin_vel": global_body_lin_vel_rew_factory(\n            weight=1.0,\n'
        "            sigma=1.0,",
        '        "body_lin_vel": global_body_lin_vel_rew_factory(\n            weight=1.0,\n'
        "            sigma=0.5,",
    ),
    ("actor_logstd=-2.9,", "actor_logstd=-2.3,"),
    # BeyondMimic's action scale is 0.25 x effort / stiffness: 0.046 rad for the servos, whose
    # stiffness is their firmware's and stays as it is. Marvin Bot softened its gains to reach
    # 0.4 rad; here the scale is raised to 0.4 rad instead (the actions are not clipped)
    (
        "        action_config=make_bm_pd_action_config(robot_cfg),\n",
        "        action_config=servo_action_config(robot_cfg),\n",
    ),
    (
        "    from protomotions.envs.action import make_bm_pd_action_config\n",
        "    from protomotions.envs.action import make_bm_pd_action_config\n\n"
        "    def servo_action_config(robot_cfg):\n"
        "        cfg = make_bm_pd_action_config(robot_cfg)\n"
        '        cfg["action_scale"] = cfg["action_scale"].clamp(min=0.4)\n'
        "        return cfg\n",
    ),
    # a joint-angle term (BeyondMimic scores body poses only). Its 0.3 m position kernel pays 99%
    # for a body 3 cm off, so the tracker stood and walked 5-8° deeper in the hip, knee and ankle
    # than the reference, and with an arm overhead (shoulder pitch and yaw axes nearly aligned) it
    # chose a different arm posture for the same hand. Only the legs, waist and neck are scored: the
    # retargeted arm angles are ill-defined (with the elbow nearly straight nothing fixes shoulder
    # yaw, and with the arm out sideways shoulder pitch and yaw turn the same way), so arms_raise's
    # reference twists the shoulder yaw by 175° for no change in the hand, and scoring the arms
    # made the tracker copy that and miss the hands by 3 cm more. Arms are scored by their bodies
    (
        '        "limits_dof_pos": MdpComponent(\n',
        '        "joint_pos": MdpComponent(\n'
        "            compute_func=compute_joint_pos_rew,\n"
        "            dynamic_vars={\n"
        '                "current_dof_pos": EnvContext.current.dof_pos,\n'
        '                "ref_dof_pos": EnvContext.mimic.ref_state.dof_pos,\n'
        "            },\n"
        '            static_params={"weight": 0.5, "sigma": 0.3, "joints": SCORED_JOINTS},\n'
        "        ),\n"
        '        "limits_dof_pos": MdpComponent(\n',
    ),
    (
        "    from protomotions.envs.context_views import EnvContext\n",
        "    from protomotions.envs.context_views import EnvContext\n"
        "    from protomotions.envs.rewards.marvin_bot_mini import compute_joint_pos_rew\n",
    ),
    # a penalty on the servos' load. Without it the tracker held both hip rolls 10° past where
    # they stood, pressing the legs together: 4.4 N·m each standing still in the MuJoCo check,
    # near stall and 2.8 times rated, which would overheat them. Torque within half of rated
    # is free; above that the penalty grows with the square of the excess. At a weight of 0.1 the
    # tracker still held the hip rolls 3.4° past their targets, at 92% of rated standing
    (
        '        "limits_dof_pos": MdpComponent(\n',
        '        "servo_load": MdpComponent(\n'
        "            compute_func=compute_servo_load_rew,\n"
        "            dynamic_vars={\n"
        '                "dof_pos": EnvContext.current.dof_pos,\n'
        '                "dof_vel": EnvContext.current.dof_vel,\n'
        '                "pd_target": EnvContext.current_processed_action,\n'
        "            },\n"
        "            static_params={\n"
        '                "weight": -0.5,\n'
        '                "free": 0.5,\n'
        "                SERVO_PARAMS\n"
        "            },\n"
        "        ),\n"
        '        "limits_dof_pos": MdpComponent(\n',
    ),
    (
        "    from protomotions.envs.rewards.marvin_bot_mini import compute_joint_pos_rew\n",
        "    from protomotions.envs.rewards.marvin_bot_mini import (\n"
        "        compute_joint_pos_rew,\n"
        "        compute_servo_load_rew,\n"
        "    )\n",
    ),
    # distances scaled to the robot: upstream's are for a 1.3 m robot, and the mini is 0.6 m.
    # At a 0.3 m kernel and a 0.25 m fall limit a pelvis 12 cm above the reference cost little and
    # never ended the episode, and the trackers stopped the squat and pick-up 12 cm high
    (
        '"fall": anchor_height_error_term_factory(threshold=0.25)',
        '"fall": anchor_height_error_term_factory(threshold=0.12)',
    ),
    (
        "anchor_pos_error_term_factory(threshold=0.5)",
        "anchor_pos_error_term_factory(threshold=0.25)",
    ),
    (
        "relative_body_pos_error_term_factory(threshold=0.25)",
        "relative_body_pos_error_term_factory(threshold=0.15)",
    ),
    (
        "global_anchor_pos_rew_factory(weight=0.5, sigma=0.3)",
        "global_anchor_pos_rew_factory(weight=0.5, sigma=0.15)",
    ),
    (
        '        "relative_body_pos": relative_body_pos_rew_factory(\n            weight=1.0,\n'
        "            sigma=0.3,",
        '        "relative_body_pos": relative_body_pos_rew_factory(\n            weight=1.0,\n'
        "            sigma=0.15,",
    ),
    (
        "anchor_height_error_metric_factory(\n                    threshold=0.25",
        "anchor_height_error_metric_factory(\n                    threshold=0.12",
    ),
    # a clip fails its evaluation, and is sampled more, when any body is over 20 cm from the
    # reference too (upstream's deployed G1 tracker fails at 50 cm; scaled): by the pelvis alone
    # the two-hand wave passed with its arms 22 cm low, never raised, and was sampled less
    (
        '"relative_body_pos": relative_body_pos_metric_factory(),',
        '"relative_body_pos": relative_body_pos_metric_factory(threshold=0.2),',
    ),
    # the servos take their commands 0-20 ms late, as the walking policies train with (the bus
    # round trip and the firmware loop); the MuJoCo replay runs with a delay
    (
        "    ActionNoiseDomainRandomizationConfig,\n",
        "    ActionNoiseDomainRandomizationConfig,\n    LatencyDomainRandomizationConfig,\n",
    ),
    (
        "        friction=FrictionDomainRandomizationConfig(\n",
        "        latency=LatencyDomainRandomizationConfig(max_latency_ms=20.0),\n"
        "        friction=FrictionDomainRandomizationConfig(\n",
    ),
    # and their gains spread from robot to robot (SIMULATOR), on Newton
    (
        "    simulator_cfg.domain_randomization = DomainRandomizationConfig(\n",
        '    if simulator_cfg._target_.endswith(".NewtonSimulator"):\n'
        "        simulator_cfg._target_ = (\n"
        '            "protomotions.simulator.newton.marvin_bot_mini.MarvinBotMiniNewtonSimulator"\n'
        "        )\n"
        "    simulator_cfg.domain_randomization = DomainRandomizationConfig(\n",
    ),
]
# joints left out of the joint-angle term (prefixes after the side)
ARM_JOINTS = tuple(f"{s}_{j}" for s in ("left", "right") for j in ("shoulder", "elbow"))
# the policy also sees how far away the reference torso is (every target-pose observation)
EXPERIMENT_ALL = [("include_xy_offset=False,", "include_xy_offset=True,")]


def experiment(upstream: str, order: list[str]) -> str:
    """The tracker experiment from upstream's text; stops if upstream has changed."""
    text = upstream
    for old, new in EXPERIMENT_EDITS:
        if text.count(old) != 1:
            sys.exit(f"{EXPERIMENT_UPSTREAM} has changed upstream; update EXPERIMENT_EDITS:\n{old}")
        text = text.replace(old, new)
    for old, new in EXPERIMENT_ALL:
        if old not in text:
            sys.exit(f"{EXPERIMENT_UPSTREAM} has changed upstream; update EXPERIMENT_ALL:\n{old}")
        text = text.replace(old, new)
    scored = [i for i, n in enumerate(order) if not n.startswith(ARM_JOINTS)]
    text = text.replace("SCORED_JOINTS", repr(scored))
    specs = joint_specs()
    params = ", ".join(
        f'"{k}": {[round(specs[n][k], 4) for n in order]!r}'
        for k in ("kp", "kd", "effort", "rated")
    )
    text = text.replace("SERVO_PARAMS", params + ",")
    head = "# Generated by sim/motion/setup_protomotions.py (marvin-bot-mini) from mlp_bm_l2c2\n"
    return head + text


def mjcf(specs: dict, urdf: Path = URDF) -> tuple[str, list[str]]:
    """The URDF as MJCF (collision boxes only, a free base, a motor per joint), and its joint
    order: MuJoCo's depth-first walk of the tree, which is the order of a motion's joint vector."""
    spec = mujoco.MjSpec.from_string(urdf.read_text())  # visuals are dropped by default
    spec.modelname = NAME
    spec.body("pelvis").add_freejoint(name="root")
    # a 1 g hand body at each wrist, on the palm so it turns with the wrist: the tracker scores
    # its position and orientation, and the checks measure the hands there (MuJoCo keeps a body
    # without joints, welded to its parent)
    for side in SIDES:
        hand = spec.body(f"{side}_palm_link").add_body(
            name=f"{side}_hand_link", pos=[0, 0, 0], mass=0.001, inertia=[1e-7] * 3
        )
        del hand
    order = [j.name for j in spec.joints if j.name in specs]
    for j in spec.joints:
        if j.name in specs:
            j.armature = specs[j.name]["armature"]
            j.frictionloss = specs[j.name]["friction"]
    # The arms collide with the body, the legs and each other, but not within one arm or at the
    # shoulders against the torso (overlapping boxes at a joint). The retargeter keeps the
    # references' arms out of the body (retarget_mini.py); the standing pose has no contacts
    arms = [b.name for b in spec.bodies if b.name.startswith(ARMS)]
    for i, a in enumerate(arms):
        for b in arms[i + 1 :]:
            if a.split("_")[0] == b.split("_")[0]:
                spec.add_exclude(bodyname1=a, bodyname2=b)
        if "shoulder" in a:
            spec.add_exclude(bodyname1=a, bodyname2="torso_link")
    for name in order:
        effort = specs[name]["effort"]
        spec.add_actuator(
            name=name,
            target=name,
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
            ctrlrange=[-effort, effort],
            ctrllimited=mujoco.mjtLimited.mjLIMITED_TRUE,
        )
    model = spec.compile()
    assert [model.joint(i).name for i in range(1, model.njnt)] == order
    return spec.to_xml(), order


def retargeting_urdf(order: list[str]) -> str:
    """The URDF without visuals, its joints in the MJCF's order (the retargeter's joint vector
    follows the URDF's joint order; retarget_mini.py checks), plus the keypoint frames."""
    text = re.sub(r"\s*<visual>.*?</visual>", "", URDF.read_text(), flags=re.S)
    text = re.sub(r'(link|parent link|child link)="torso_link"', r'\1="torso_body"', text)
    text = text.replace('<link name="torso_link">', '<link name="torso_body">')
    extra = []

    def fixed(name, parent, xyz, rpy=(0.0, 0.0, 0.0)):
        extra.append(
            f'  <link name="{name}"/>\n'
            f'  <joint name="{name}_joint" type="fixed"><parent link="{parent}"/>'
            f'<child link="{name}"/><origin xyz="{" ".join(map(str, xyz))}" '
            f'rpy="{" ".join(map(str, rpy))}"/></joint>\n'
        )

    for side in SIDES:
        fixed(f"{side}_toe_link", f"{side}_foot_link", (TOE, 0.0, 0.0))
        fixed(f"{side}_hand_link", f"{side}_forearm_link", (0.0, 0.0, -FOREARM), (HAND, 0.0, 0.0))
    fixed("torso_link", "torso_body", TORSO_FRAME)
    joints = {
        m.group(1): m.group(0)
        for m in re.finditer(r'\s*<joint name="([^"]+)".*?</joint>', text, flags=re.S)
    }
    for block in joints.values():
        text = text.replace(block, "")
    ordered = "".join(joints[n] for n in order) + "\n"
    return text.replace("</robot>", ordered + "".join(extra) + "</robot>")


def config(specs: dict) -> str:
    robot = _robot
    control = {
        name: (s["kp"], s["kd"], round(s["effort"], 3), round(s["speed"], 3), s["armature"])
        for name, s in specs.items()
    }
    pose = {**robot["stance"], **MOTION_POSE}
    stance = {}
    for name in specs:
        key = name.split("_", 1)[1] if name.startswith(SIDES) else name
        if key in pose:
            stance[name] = round(math.radians(pose[key]), 4)
    return CONFIG.format(
        control=repr(control),
        stance=repr(stance),
        root_height=round(robot["stance_pelvis_height"] + 0.01, 3),
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("protomotions", type=Path, help="ProtoMotions checkout")
    ap.add_argument(
        "--covers", action="store_true", help="simulate the robot with its shells (their mass)"
    )
    args = ap.parse_args()
    root = args.protomotions
    pm = root / "protomotions"
    specs = joint_specs()
    model, order = mjcf(specs, URDF.with_name(f"{NAME}_covers.urdf") if args.covers else URDF)
    out = {
        pm / f"data/assets/mjcf/{NAME}.xml": model,
        pm / f"data/assets/urdf/for_retargeting/{NAME}.urdf": retargeting_urdf(order),
        pm / f"robot_configs/{NAME}.py": config(specs),
        pm / f"envs/rewards/{NAME}.py": REWARDS,
        pm / f"simulator/newton/{NAME}.py": SIMULATOR,
        root / f"examples/experiments/mimic/mlp_bm_{NAME}.py": experiment(
            (root / EXPERIMENT_UPSTREAM).read_text(), order
        ),
    }
    for path, text in out.items():
        path.write_text(text)
        print(f"wrote {path}")
    factory = pm / "robot_configs/factory.py"
    text = factory.read_text()
    if f'"{NAME}"' not in text:
        anchor = "    else:\n        raise ValueError"
        factory.write_text(text.replace(anchor, FACTORY_BRANCH + anchor, 1))
        print(f"registered {NAME} in {factory}")


if __name__ == "__main__":
    main()
