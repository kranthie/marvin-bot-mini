"""The reflected kinematics and left/right joint conventions used by the motion tracker."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
np = pytest.importorskip("numpy")

from sim.motion.mirror_skills import JointMirror, SagittalPlane, main, mirror_policy_inputs  # noqa: E402


def rotate(q, v):
    return v + 2 * np.cross(q[..., :3], np.cross(q[..., :3], v) + q[..., 3:] * v)


def test_reflection_of_oriented_frames():
    heading = 1.3
    origin = np.array([3.0, -5.0, 0.4])
    plane = SagittalPlane(origin, [0, 0, np.sin(heading / 2), np.cos(heading / 2)])
    normal = np.array([-np.sin(heading), np.cos(heading), 0])
    np.testing.assert_allclose(plane.position(origin + normal), origin - normal)

    orientations = np.array([[[0.1, 0.2, 0.3, 0.4], [0.5, -0.4, 0.3, 0.2]]], dtype=np.float32)
    orientations /= np.linalg.norm(orientations, axis=-1, keepdims=True)
    local = np.array([0.1, 0.2, 0.6])
    expected = plane.position(origin + rotate(orientations, local)) - origin
    rotated = rotate(plane.orientation(orientations), local * [1, -1, 1])
    np.testing.assert_allclose(rotated, expected, atol=1e-7)

    joints = JointMirror(
        ["left_elbow", "neck_yaw", "right_elbow"], np.array([[0, -1, 0], [0, 0, 1], [0, -1, 0]])
    )
    physical = {
        "obs42": np.array([[[1.0, 2.0, 3.0]]], dtype=np.float32),
        "gyro": np.array([[2.0, 4.0, -6.0]], dtype=np.float32),
    }
    reflected = mirror_policy_inputs(
        physical,
        {"obs42": "historical.processed_actions", "gyro": "current.root_local_ang_vel"},
        joints,
        plane,
    )
    np.testing.assert_array_equal(reflected["obs42"], [[[3, -2, 1]]])
    np.testing.assert_array_equal(reflected["gyro"], [[-2, 4, 6]])
    assert all(v.dtype == np.float32 for v in reflected.values())


def test_generate_mirrored_reference_and_contacts(tmp_path, monkeypatch):
    urdf = ROOT / "description/urdf/marvin_bot_mini.urdf"
    names = [
        j.attrib["name"]
        for j in ET.parse(urdf).getroot().findall("joint")
        if j.get("type") != "fixed"
    ]
    angles = np.zeros((2, len(names)), dtype=np.float32)
    angles[:, names.index("right_wrist_yaw")] = [0.1, 0.8]
    angles[:, names.index("right_gripper")] = [0.7, 0.2]
    angles[:, names.index("waist_yaw")] = [0.1, -0.2]
    source = tmp_path / "source"
    for folder in ["retargeted", "contacts"]:
        (source / folder).mkdir(parents=True)
    np.savez(
        source / "retargeted/soma_demo_keypoints_retargeted.npz",
        fps=30,
        joint_angles=angles,
        base_frame_pos=np.array([[3.0, 2.0, 0.0], [4.0, 3.0, 0.0]]),
        base_frame_wxyz=np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]),
    )
    feet = np.array([[1, 0], [0, 1]])
    np.savez(source / "contacts/soma_demo_keypoints_contacts.npz", fps=30, foot_contacts=feet)
    out = tmp_path / "left"
    monkeypatch.setattr(
        sys, "argv", ["mirror_skills", str(source), str(out), "demo", "--urdf", str(urdf)]
    )
    main()
    with np.load(out / "retargeted/soma_left_demo_keypoints_retargeted.npz") as ref:
        for name in ["wrist_yaw", "gripper"]:
            np.testing.assert_array_equal(
                ref["joint_angles"][:, names.index(f"left_{name}")],
                angles[:, names.index(f"right_{name}")],
            )
        np.testing.assert_array_equal(
            ref["joint_angles"][:, names.index("waist_yaw")], -angles[:, names.index("waist_yaw")]
        )
        np.testing.assert_array_equal(ref["base_frame_pos"], [[3, 2, 0], [4, 1, 0]])
    with np.load(out / "contacts/soma_left_demo_keypoints_contacts.npz") as contacts:
        np.testing.assert_array_equal(contacts["foot_contacts"], feet[:, ::-1])
