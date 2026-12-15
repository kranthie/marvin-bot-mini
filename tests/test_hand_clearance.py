"""Known gaps and overlaps on the real MJCF's moving links, without generating meshes."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("manifold3d")
pytest.importorskip("trimesh")

from cad import check_hand_clearance as scan  # noqa: E402
from cad.lib import Part, box  # noqa: E402


def assembly(monkeypatch, side, gap):
    """Two small prints on a moving palm face a thigh block in the neutral pose."""
    model = scan.ClipClearance()
    mujoco.mj_kinematics(model.model, model.data)
    palm = f"{side}_palm_link"
    thigh = f"{side}_thigh_link"
    offset = (model.data.body(palm).xpos - model.data.body(thigh).xpos) * 1000
    parts = []
    names = sorted({n for pair in scan.PAIRS for n in pair})
    for i, name in enumerate(names):
        link, center = "pelvis", [1000 + i * 100, 0, 0]
        if name == f"{side}_palm":
            link, center = palm, [0, 0, 0]
        if name == f"{side}_hand_cover":
            link, center = palm, [0, 0, 1]
        if name == f"{side}_thigh_cover":
            link, center = thigh, offset + [4 + gap, 0, 0]
        parts.append(Part(name, link, "petg", box([4, 4, 4], center), "test"))
    monkeypatch.setattr(scan, "all_parts", lambda: parts)
    return scan.HandClearance()


@pytest.mark.parametrize("side", ["left", "right"])
def test_overlap_counts_frames_once_and_resets(side, monkeypatch, tmp_path, capsys):
    assert len(set(scan.PAIRS)) == 32
    check = assembly(monkeypatch, side, -0.5)
    angles = np.zeros((3, len(check.order)))
    angles[[0, 2], check.order.index(f"{side}_elbow")] = np.pi / 2
    path = tmp_path / "bow.npz"
    np.savez(path, joint_angles=angles)
    assert check.check(path) == 1
    result = capsys.readouterr().out
    assert "1/3 frames failed, 1/3 above" in result
    assert f"8.000000 mm³ at frame 1 ({side}_palm x {side}_thigh_cover)" in result
    assert check.check(path, min_gap_mm=2) == 1
    assert "minimum 0.000 mm at frame 1" in capsys.readouterr().out


@pytest.mark.parametrize("gap", [1.25, 4.25])
def test_clearance_outside_overlapping_boxes(gap, monkeypatch, tmp_path, capsys):
    check = assembly(monkeypatch, "right", gap)
    path = tmp_path / "reach.npz"
    np.savez(path, joint_angles=np.zeros((1, len(check.order))))
    assert check.check(path, min_gap_mm=1) == 0
    text = capsys.readouterr().out
    assert ("minimum at least 3.000 mm" if gap > 3 else "minimum 1.250 mm at frame 0") in text
    monkeypatch.setattr(sys, "argv", ["check_hand_clearance", "--min-gap-mm", "5", str(path)])
    assert scan.main() == 1
    text = capsys.readouterr().out
    assert "1/1 frames failed, 0/1 above" in text
    assert f"minimum {gap:.3f} mm at frame 0" in text


def test_invalid_motion_fails(monkeypatch, tmp_path, capsys):
    check = assembly(monkeypatch, "left", 2)
    path = tmp_path / "invalid.npz"
    n = len(check.order)
    for angles in (np.zeros((0, n)), np.zeros((1, n - 1)), np.full((1, n), np.nan)):
        np.savez(path, joint_angles=angles)
        assert check.check(path, min_gap_mm=1)
        assert "invalid retargeted NPZ" in capsys.readouterr().err
    np.savez(path, joint_angles=np.zeros((1, n)), base_frame_wxyz=np.full((1, 4), np.inf))
    assert check.check(path)
    assert "finite base_frame_wxyz" in capsys.readouterr().err


@pytest.mark.parametrize("value", ["-1", "inf", "nan"])
def test_invalid_gap_rejected(monkeypatch, value):
    monkeypatch.setattr(sys, "argv", ["check_hand_clearance", "--min-gap-mm", value, "bow.npz"])
    with pytest.raises(SystemExit) as exc:
        scan.main()
    assert exc.value.code == 2
