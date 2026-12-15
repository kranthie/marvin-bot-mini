"""The scaled arm chains must follow the torso offset at any source heading."""

import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
from sim.motion import retarget_mini as mini  # noqa: E402


@pytest.mark.parametrize("body_frame", [False, True])
def test_scaled_arms_follow_the_shoulder_pitch_axes(body_frame, monkeypatch):
    # Upright with a turn from +X to +Y. The source shoulders lie directly above the hips.
    keypoints = np.zeros((2, 18, 3))
    keypoints[:, 1, :2] = [[0, 0.08], [-0.08, 0]]
    keypoints[:, 2] = -keypoints[:, 1]
    keypoints[:, 9:11] = 2 * keypoints[:, 1:3]
    keypoints[:, 9:11, 2] = 0.3
    keypoints[:, 11:17] = np.tile(keypoints[:, 9:11], (1, 3, 1))
    keypoints[:, 11:17, 2] -= np.repeat([0.1, 0.2, 0.25], 2)

    joints = yaml.safe_load((mini.DESC / "skeleton.yaml").read_text())["joints"]
    dimensions = yaml.safe_load((mini.DESC / "robot.yaml").read_text())["dimensions"]
    source_shift = 0.065 * (dimensions["thigh"] + dimensions["shin"]) / 0.64
    shoulder_x = joints["waist_yaw"]["xyz"][0] + joints["left_shoulder_pitch"]["xyz"][0]
    hip_x = joints["left_hip_roll"]["xyz"][0] + joints["left_hip_pitch"]["xyz"][0]
    actual = mini.scale_keypoints(keypoints, body_frame)
    monkeypatch.setattr(mini, "SHOULDER_FORWARD", source_shift)
    centered = mini.scale_keypoints(keypoints, body_frame)
    expected = np.zeros_like(actual)
    expected[0, 9:17, 0] = expected[1, 9:17, 1] = shoulder_x - hip_x
    np.testing.assert_allclose(actual - centered, expected, atol=1e-12)


def test_bow_pitch_offset_is_explicit_and_clip_specific():
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from sim.motion.fit_servos import shoulder_offsets

    names = ["wave", "bow"]
    assert shoulder_offsets([], names) == {}
    adjustment = ["bow", "right", "1.5"]
    assert shoulder_offsets([adjustment], names) == {
        "bow": {"right_shoulder_pitch": pytest.approx(np.radians(1.5))}
    }
    for bad in ([adjustment, adjustment], [["missing", "left", "1"]], [["bow", "left", "nan"]]):
        with pytest.raises(ValueError):
            shoulder_offsets(bad, names)
