"""Deep stance selection and servo tracking without a policy or a motion library."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("scipy")
from scipy.interpolate import PchipInterpolator  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

from sim.motion.deep_tracking import (  # noqa: E402
    DeepTracking,
    _fit_stance,
    deep_stance,
    servo_plan,
)
from sim.mujoco.check_torques import Robot, balanced_squat, foot_flat_quat  # noqa: E402


@pytest.mark.parametrize(
    "case", ["travel", "step", "lift", "hover", "low_start", "low_end", "shallow", "one_knee"]
)
def test_only_stationary_deep_bends_are_eligible(case):
    z = np.array([0.29, 0.16, 0.29])
    feet = np.zeros((3, 2, 3))
    feet[:, :, 1] = [0.045, -0.045]
    feet[:, :, 2] = 0.032
    knees = np.deg2rad([[20, 20], [125, 125], [20, 20]])
    assert deep_stance(z, feet, knees)
    if case == "travel":
        feet[2, :, 0] = 0.1
    if case == "step":
        feet[1, 0, 0] += 0.06
    if case == "lift":
        feet[1, 1, 2] += 0.006
    if case == "hover":
        feet[:, :, 2] += 0.05
    if case == "low_start":
        z[0] = 0.23
    if case == "low_end":
        z[-1] = 0.23
    if case == "shallow":
        z[1] = 0.21
    if case == "one_knee":
        knees[1, 1] = np.deg2rad(65)
    assert not deep_stance(z, feet, knees)


def _squat(robot):
    # Only supply the three needed bodies, deliberately out of model order.
    bodies = ["right_foot_link", "pelvis", "left_foot_link"]
    indices = [robot.model.body(b).id for b in bodies]
    samples = np.linspace(20, 130, 12)
    goals = [robot.pose_vector(balanced_squat(robot, a)) for a in samples]
    angles = PchipInterpolator(samples, goals)
    phase = np.clip((np.arange(251) - 10) / 105, 0, 2)
    frames = []
    for joints in angles(20 + 55 * (1 - np.cos(np.pi * phase))):
        robot.set_pose({})
        robot.data.qpos[robot.qadr] = joints
        robot.data.qpos[3:7] = foot_flat_quat(robot)
        mujoco.mj_forward(robot.model, robot.data)
        robot.place_on_floor()
        frames.append(
            {
                "body_pos": robot.data.xpos[indices].copy(),
                "body_rot": robot.data.xquat[indices][:, [1, 2, 3, 0]],
                "dof_pos": joints,
            }
        )
    return bodies, frames


def _controller(robot, bodies, frames):
    player = SimpleNamespace(total_frames=len(frames), get_state_at_frame=frames.__getitem__)
    return DeepTracking(robot.model, robot.names, player, 0.02, robot.v_supply, 0.02, bodies=bodies)


def test_delayed_servos_follow_a_new_squat_and_return_to_standing():
    r = Robot(covers=True, timestep=0.002, v_supply=10.5)
    bodies, frames = _squat(r)
    initial = r.data.qpos.copy()
    ctrl = _controller(r, bodies, frames)
    assert ctrl.active
    np.testing.assert_array_equal(r.data.qpos, initial)
    pending = [frames[0]["dof_pos"]] * 10
    heights = []
    for k in range(len(frames)):
        heights.append(r.data.qpos[2])
        command = ctrl.command(k, None, r.data.qpos[3:7], r.data.qvel[3:6])
        assert np.all((command >= r.lo) & (command <= r.hi))
        for _ in range(10):
            pending.append(command)
            r.step(pending.pop(0))
    target = np.array([f["body_pos"][1, 2] for f in frames])
    assert np.max(np.abs(heights - target)) < 0.01
    assert min(heights) < 0.15
    assert heights[-1] > 0.28


def test_global_heading_and_offset_are_irrelevant_and_a_lift_keeps_the_policy():
    r = Robot(covers=True)
    bodies, frames = _squat(r)
    ctrl = _controller(r, bodies, frames)
    yaw = Rotation.from_euler("z", 1.3)
    for frame in frames:
        frame["body_pos"] = yaw.apply(frame["body_pos"]) + [0.25, -0.12, 0]
        frame["body_rot"] = (yaw * Rotation.from_quat(frame["body_rot"])).as_quat()
    turned = _controller(r, bodies, frames)
    np.testing.assert_allclose(turned.goals, ctrl.goals, atol=1e-8)
    frames[100]["body_pos"][0, 2] += 0.03
    inactive = _controller(r, bodies, frames)
    assert not inactive.active
    policy = np.ones(len(r.names))
    assert inactive.command(0, policy, None, None) is policy


def test_deep_foot_turn_relaxes_heading_without_unwinding_the_hip():
    r = Robot(covers=True)
    m, d = r.model, r.data
    feet = [m.body(side + "_foot_link").id for side in ("left", "right")]
    r.set_pose(balanced_squat(r, 130))
    d.qpos[3:7] = foot_flat_quat(r)
    mujoco.mj_forward(m, d)
    r.place_on_floor()
    reference = d.qpos[None].copy()
    positions = d.xpos[feet][None].copy()

    # At full flexion a twist of the left sole couples hip roll and yaw.
    # Keep the right solution exactly as if both headings had stayed put.
    straight, turned = reference.copy(), reference.copy()
    _fit_stance(m, straight, feet, positions, Rotation.identity(2).as_quat())
    heading = Rotation.from_euler("z", [[18.0], [0.0]], degrees=True)
    _fit_stance(m, turned, feet, positions, heading.as_quat())
    right = [m.joint(n).qposadr[0] for n in r.names if n.startswith("right_")]
    np.testing.assert_array_equal(turned[:, right], straight[:, right])
    assert np.max(np.abs(np.rad2deg(turned - reference))) <= 22.0 + 1e-8
    d.qpos[:] = turned[0]
    mujoco.mj_kinematics(m, d)
    angles = Rotation.from_quat(d.xquat[feet[0]][[1, 2, 3, 0]]).as_euler("xyz", degrees=True)
    assert np.max(np.abs(angles[:2])) < 1
    assert 0 < angles[2] < 18
    assert np.linalg.norm(d.xpos[feet[0]] - positions[0, 0]) < 0.002


def test_servo_plan_returns_commands_in_requested_order_and_body_rates():
    r = Robot(covers=True)
    feet = [r.model.body(side + "_foot_link").id for side in ("left", "right")]
    r.set_pose(balanced_squat(r, 70))
    poses = np.tile(r.data.qpos, (5, 1))
    poses[:, 3:7] = Rotation.from_euler("z", np.arange(5)[:, None] * 0.02).as_quat()[
        :, [3, 0, 1, 2]
    ]
    initial = poses.copy()
    goals, rates = servo_plan(r.model, poses, feet, 0.02, 11.1, 0.01, r.names)
    reverse, _ = servo_plan(r.model, poses, feet, 0.02, 11.1, 0.01, r.names[::-1])
    np.testing.assert_array_equal(poses, initial)
    np.testing.assert_allclose(reverse, goals[:, ::-1])
    np.testing.assert_allclose(rates, np.tile([0.0, 0.0, 1.0], (5, 1)), atol=1e-9)
