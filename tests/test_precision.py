"""Precision replay branches without a trained policy or external motion library."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("scipy")

from sim.motion import deep_tracking as tracking  # noqa: E402
from sim.motion.foot_odometry import FootOdometry  # noqa: E402
from sim.mujoco.check_torques import Robot  # noqa: E402
from sim.mujoco.scene import Recorder  # noqa: E402


def test_planted_gesture_rejects_travel_lift_and_unsupported_feet():
    root = np.zeros((3, 3))
    feet = np.zeros((3, 2, 3))
    # Different constant heights are fine. The variation is per foot.
    feet[:, :, 2] = [0.025, 0.039]
    feet[-1, :, 0] = 0.04
    assert tracking.planted_gesture(root, feet)
    assert not tracking.planted_gesture(root[:2], feet[:2])
    for z in (0.02, 0.044):
        shifted = feet.copy()
        shifted[:, 0, 2] = z
        assert not tracking.planted_gesture(root, shifted)
    feet[1, 0, 2] += 0.008
    assert not tracking.planted_gesture(root, feet)
    feet[1, 0, 2] = 0.025
    feet[-1, 0, 0] = 0.05
    assert not tracking.planted_gesture(root, feet)
    feet[-1, 0, 0] = 0.049
    feet[-1, 1, 0] = -0.049
    assert not tracking.planted_gesture(root, feet)
    feet[-1, 1, 0] = 0.04
    root[1, 1] = 0.09
    assert not tracking.planted_gesture(root, feet)


def test_arm_correction_fades_when_path_error_grows():
    joints = ["left_shoulder_pitch", "right_shoulder_pitch", "left_hip_pitch"]
    feet = np.zeros((16, 2, 3))
    feet[8, 1, 2] = 0.02
    assist = tracking.MovingArms(joints, np.full((16, 3), 0.3), feet, 0.02, 0.010)
    goal = np.zeros(3)
    normal = assist.command(0, goal)
    limited = [assist.command(i, goal, 0.08) for i in range(1, 12)]
    assert 0 < limited[-1][0] < limited[0][0] < normal[0]
    assert limited[-1][2] == goal[2]
    assert assist.command(12, goal)[0] > limited[-1][0]


def test_rate_envelope_preserves_feasible_motion_and_anticipates_reversals():
    feasible = np.array([0, 1, 2, 1, 1])
    np.testing.assert_array_equal(tracking.rate_envelope(feasible, 1), feasible)
    angles = np.array([0, 0, 1, -1, -1, 0.5, 0.5])
    before = angles.copy()
    result = tracking.rate_envelope(angles, 0.1)
    # Independent direct definition for every frame, including both ends.
    t = np.arange(len(angles))
    distance = 0.1 * abs(t[:, None] - t)
    expected = ((angles + distance).min(axis=1) + (angles - distance).max(axis=1)) / 2
    np.testing.assert_allclose(result, expected, atol=1e-14)
    assert np.max(abs(np.diff(result))) <= 0.1 + 1e-14
    np.testing.assert_array_equal(angles, before)


@pytest.mark.parametrize("value", [0, -1, np.nan, np.inf])
def test_invalid_rate_or_blending_height(value):
    with pytest.raises(ValueError, match="step"):
        tracking.rate_envelope([0, 1], value)
    with pytest.raises(ValueError, match="blending"):
        FootOdometry(None, None, None, blend_m=value)


@pytest.fixture
def standing():
    robot = Robot(covers=True)
    robot.set_pose({})
    robot.place_on_floor()
    bodies = ["right_foot_link", "pelvis", "left_foot_link"]
    ids = [robot.model.body(b).id for b in bodies]
    frames = [
        dict(
            body_pos=robot.data.xpos[ids].copy(),
            body_rot=robot.data.xquat[ids][:, [1, 2, 3, 0]],
            dof_pos=robot.data.qpos[robot.qadr].copy(),
        )
        for _ in range(21)
    ]
    player = SimpleNamespace(total_frames=len(frames), get_state_at_frame=frames.__getitem__)
    return robot, bodies, player


def test_planted_precision_limits_neck_but_keeps_gestures_out_of_training(standing, monkeypatch):
    r, bodies, player = standing
    for k in range(player.total_frames):
        player.get_state_at_frame(k)["dof_pos"][r.names.index("neck_yaw")] = -1 if k < 10 else 1
    args = r.model, r.names, player, 0.02, r.v_supply, 0.01
    standard = tracking.DeepTracking(*args, bodies=bodies)
    policy = np.full(len(r.names), 0.25)
    assert not standard.active and standard.arms is None
    assert standard.command(3, policy, None, None) is policy
    assert tracking.stance_trajectory(r.model, r.names, bodies, player, 0.02) is None

    original = tracking.servo_plan

    def capture(model, poses, *args):
        yaw = poses[:, model.joint("neck_yaw").qposadr[0]]
        motor = tracking.joint_servos()["neck_yaw"][1]
        limit = 0.88 * motor.max_pwm * r.v_supply / motor.kt * 0.02
        assert np.max(abs(np.diff(yaw))) == pytest.approx(limit)
        return original(model, poses, *args)

    monkeypatch.setattr(tracking, "servo_plan", capture)
    # A learned deep-bend planner must never run for an ordinary gesture.
    ctrl = tracking.DeepTracking(*args, bodies=bodies, precision=True, planner=pytest.fail)
    assert ctrl.active and not ctrl.deep and ctrl.arms is None
    command = ctrl.command(7, policy, r.data.qpos[3:7], np.zeros(3))
    assert np.all((r.lo <= command) & (command <= r.hi))
    assert not np.array_equal(command, policy)


def test_deep_stance_keeps_its_planner_in_precision_mode(standing):
    r, bodies, player = standing
    frame = player.get_state_at_frame(10)
    frame["body_pos"][1, 2] -= 0.12
    for side in ("left", "right"):
        frame["dof_pos"][r.names.index(side + "_knee")] = np.deg2rad(125)
    expected, feet = tracking.stance_trajectory(r.model, r.names, bodies, player, 0.02)

    def planner(model, poses, ids, dt, voltage, delay, names):
        np.testing.assert_array_equal(poses, expected)
        assert ids == feet
        return np.zeros((len(poses), len(names))), np.zeros((len(poses), 3))

    ctrl = tracking.DeepTracking(
        r.model,
        r.names,
        player,
        0.02,
        r.v_supply,
        0.01,
        bodies=bodies,
        planner=planner,
        precision=True,
    )
    assert ctrl.deep and ctrl.active and ctrl.arms is None
    np.testing.assert_array_equal(ctrl.goals, 0)


def test_moving_arm_preview_respects_leg_commands_and_clip_end(standing):
    r, bodies, player = standing
    wrist = r.names.index("left_wrist_yaw")
    player.get_state_at_frame(10)["body_pos"][0, 2] += 0.01
    for k in range(player.total_frames):
        player.get_state_at_frame(k)["dof_pos"][wrist] = k / 20
    args = r.model, r.names, player, 0.02, r.v_supply, 0.02
    before = np.linspace(0.1, 0.2, len(r.names))
    policy = before.copy()
    assert tracking.DeepTracking(*args, bodies=bodies).command(0, policy, None, None) is policy
    ctrl = tracking.DeepTracking(*args, bodies=bodies, precision=True)
    assert not ctrl.active and ctrl.arms.active
    legs = [i for i, n in enumerate(r.names) if n.endswith(("knee", "hip_roll", "ankle_pitch"))]
    for k, preview in [(7, 9), (20, 20)]:
        target = ctrl.command(k, policy, None, None)
        np.testing.assert_array_equal(target[legs], before[legs])
        assert target[wrist] == pytest.approx(
            0.3 * policy[wrist] + 0.7 * ctrl.arms.arm[preview, wrist]
        )
    np.testing.assert_array_equal(policy, before)


def test_moving_arms_skip_level_turns_and_two_arm_carries():
    names = ["right_shoulder_pitch", "left_knee", "left_shoulder_pitch"]
    feet = np.zeros((3, 2, 3))
    angles = np.zeros((3, 3))

    def assist():
        return tracking.MovingArms(names, angles, feet, 0.02, 0.01)

    assert not assist().active
    feet[1, 0, 2] = 0.008
    angles[:, 0] = np.deg2rad(29)
    assert assist().active
    angles[:, 2] = np.deg2rad(29)
    carry = assist()
    assert not carry.active
    policy = np.ones(3)
    assert carry.command(1, policy) is policy


def test_foot_blending_defaults_to_3mm_and_deweights_a_raised_sliding_foot():
    model = mujoco.MjModel.from_xml_string("""
    <mujoco><worldbody><body name="torso"><freejoint/><geom type="sphere" size=".1"/>
      <body name="left_foot_link" pos="0 .1 -.5"><geom type="box" size=".05 .02 .01"/></body>
      <body name="right_foot_link" pos="0 -.1 -.497">
        <joint type="slide" axis="1 0 0"/><geom type="box" size=".05 .02 .01"/>
      </body>
    </body></worldbody></mujoco>""")
    for options, ratio in [({}, 1), ({"blend_m": 0.003}, 1), ({"blend_m": 0.001}, 3)]:
        odom = FootOdometry(model, model.jnt_qposadr[1:], model.body("torso").id, **options)
        quat = np.array([1, 0, 0, 0])
        odom.update(quat, [0])
        pos, _ = odom.update(quat, [0.04])
        assert pos[0] == pytest.approx(-0.04 / (1 + np.exp(ratio)))


@pytest.mark.parametrize("name", ["policy", "planted_gesture", "assisted_arms", None])
def test_precision_controller_scene_label(tmp_path, name):
    model = mujoco.MjModel.from_xml_string("<mujoco/>")
    scene = Recorder(model, fps=50)
    scene.add(mujoco.MjData(model))
    path = tmp_path / "pose.npz"
    scene.save(path, controller=name)
    with np.load(path) as saved:
        if name is None:
            assert "controller" not in saved and "replay_label" not in saved
        else:
            assert str(saved["controller"]) == name
            label = "Policy replay" if name == "policy" else "Assisted replay"
            assert str(saved["replay_label"]) == label
