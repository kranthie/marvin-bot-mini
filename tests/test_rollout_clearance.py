"""Compare the batched clearance check with independent frame-by-frame mesh queries."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("manifold3d")
pytest.importorskip("trimesh")

from cad import check_rollout_clearance as scan  # noqa: E402
from cad.clip_clearance import ClipClearance  # noqa: E402
from cad.lib import Part, box  # noqa: E402


@pytest.mark.parametrize("offset", [0.0, 2.7, 6.0])
def test_rotating_asymmetric_solid_matches_every_pose(offset):
    # Rotation about a fixed centre can close the gap without any centre motion.
    moving = box([20, 1, 1])
    fixed = box([2, 2, 2], [0, 10, offset])
    angle = np.r_[np.linspace(0, np.pi, 101), np.pi / 2, np.zeros(7), np.pi / 2]
    rotation = np.tile(np.eye(3), (len(angle), 1, 1))
    rotation[:, 0, 0] = rotation[:, 1, 1] = np.cos(angle)
    rotation[:, 0, 1] = -np.sin(angle)
    rotation[:, 1, 0] = np.sin(angle)
    translation = np.zeros((len(angle), 3))
    translation[101, 2] = 0.12
    actual = scan.Clearance(2, 3, np.zeros(len(angle), bool))
    scan._scan(actual, ("moving", "fixed"), moving, fixed, rotation, translation)
    gaps = [
        moving.transform(np.column_stack((r, t))).min_gap(fixed, 3)
        for r, t in zip(rotation, translation, strict=True)
    ]
    np.testing.assert_array_equal(actual.failed, np.array(gaps) < 2)
    assert actual.closest == pytest.approx(min(gaps))
    assert actual.frame == (np.argmin(gaps) if min(gaps) < 3 else None)


@pytest.fixture
def installed(monkeypatch):
    # Small stand-ins on the actual MJCF. Place one pair at a moving wrist
    # and a second obstacle on the torso in the path of the opposite thigh.
    fk = ClipClearance()
    mujoco.mj_kinematics(fk.model, fk.data)

    def offset(a, b):
        return 1000 * (fk.data.body(a).xpos - fk.data.body(b).xpos)

    parts = []
    for i, name in enumerate(sorted({n for pair in scan.PAIRS for n in pair})):
        link, center = "pelvis", [1000 + 100 * i, 0, 0]
        if name == "right_palm":
            link, center = "right_palm_link", [0, 0, 0]
        if name == "right_thigh_cover":
            link = "right_thigh_link"
            center = offset("right_palm_link", link) + [5, 0, 0]
        if name == "left_thigh_cover":
            link, center = "left_thigh_link", [0, 0, -70]
        parts.append(Part(name, link, "petg", box([4, 4, 4], center), "test"))
    parts.append(Part("torso", scan.TORSO, "petg", box([4, 4, 4], [0, 0, 500]), "test"))
    for i, name in enumerate(sorted({n for pair in scan.FOOT_PAIRS for n in pair})):
        link = name.split("_")[0] + "_foot_link"
        center = [1000 + 100 * i, 0, 0]
        if name == "left_heel_cover":
            center = [-30, 0, 0]
        if name == "right_foot_sole":
            center = offset("left_foot_link", link) + [-30, 5.5, 0]
        parts.append(Part(name, link, "petg", box([4, 4, 4], center), "test"))
    monkeypatch.setattr(scan, "all_parts", lambda: parts)

    def install(self, parts):
        center = offset("left_thigh_link", scan.TORSO) + [0, 0, -65.5]
        self.solids[scan.TORSO].append(("screw", box([4, 4, 4], center)))

    monkeypatch.setattr(scan.ThighClearance, "_add_hardware", install)
    return scan.RolloutClearance()


def test_substep_contacts_on_both_sides(installed, tmp_path, capsys):
    path = tmp_path / "sample.npz"
    order = installed.thigh.order
    angles = np.zeros((101, len(order)))
    angles[:, order.index("right_elbow")] = np.pi / 2
    angles[:, order.index("left_hip_pitch")] = np.pi / 2
    angles[7, order.index("right_elbow")] = 0
    angles[19, order.index("left_hip_pitch")] = 0
    np.savez(path, joint_angles=angles, fps=500)
    hands, thighs = installed.scan(path)
    assert np.flatnonzero(hands.failed).tolist() == [7]
    assert np.flatnonzero(thighs.failed).tolist() == [19]
    assert hands.closest == pytest.approx(1)
    assert thighs.closest == pytest.approx(0.5)
    assert hands.pair == ("right_palm", "right_thigh_cover")
    assert thighs.pair == ("left_thigh_cover", "screw")
    assert "first at frame 7" in hands.summary()
    assert "at frame 19" in thighs.summary()
    assert installed.thigh.check(path, 2) == 1
    assert "minimum 0.500 mm at frame 19" in capsys.readouterr().out

    good = angles[[0, 100]]
    np.savez(path, joint_angles=good)
    for result in installed.scan(path):
        assert not result.failed.any()
        assert "at least" in result.summary()


def test_command_fails_on_incomplete_rollout(installed, tmp_path, monkeypatch, capsys):
    path = tmp_path / "bad.npz"
    np.savez(path, joint_angles=np.zeros((0, len(installed.thigh.order))))
    monkeypatch.setattr(scan, "RolloutClearance", lambda: installed)
    monkeypatch.setattr(sys, "argv", ["check_rollout_clearance", str(path)])
    assert scan.main() == 1
    assert "invalid motion NPZ" in capsys.readouterr().err
    with pytest.raises(ValueError, match="positive and finite"):
        installed.scan(path, min_gap_mm=0)


def test_foot_clearance_includes_cross_pairs_and_can_fail_alone(
    installed, tmp_path, monkeypatch, capsys
):
    path = tmp_path / "sidestep.npz"
    order = installed.thigh.order
    angles = np.zeros((23, len(order)))
    angles[:, order.index("right_elbow")] = np.pi / 2
    angles[:, order.index("left_hip_pitch")] = np.pi / 2
    angles[12, order.index("right_hip_pitch")] = np.pi / 2
    np.savez(path, joint_angles=angles, fps=500)
    hands, thighs, feet = installed.scan(path, feet=True)
    assert not hands.failed.any()
    assert not thighs.failed.any()
    assert feet.pair == ("left_heel_cover", "right_foot_sole")
    assert feet.closest == pytest.approx(1.5)
    assert np.flatnonzero(feet.failed).tolist() == [12]

    monkeypatch.setattr(scan, "RolloutClearance", lambda: installed)
    monkeypatch.setattr(sys, "argv", ["check_rollout_clearance", str(path)])
    assert scan.main() == 0
    sys.argv.append("--feet")
    assert scan.main() == 1
    out = capsys.readouterr().out
    assert "printed feet 1/23 below 2 mm" in out
    assert "minimum 1.500 mm at frame 12" in out


def test_earlier_contact_wins_even_when_another_pair_already_has_zero_gap():
    part = box([2, 2, 2])
    rotation = np.tile(np.eye(3), (21, 1, 1))
    translation = np.zeros((21, 3))
    result = scan.Clearance(2, 3, np.zeros(21, bool))
    for pair, onset in [(("a", "b"), 18), (("c", "d"), 9)]:
        translation[:, 0] = 2 + (onset - np.arange(21)) / 10
        scan._scan(result, pair, part, part, rotation, translation)
    assert result.closest == 0
    assert result.frame == 9
    assert result.pair == ("c", "d")
