"""Score the poses used in the two robot panels without a renderer or training data."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
pytest.importorskip("mujoco")

from sim.motion import render_tracking  # noqa: E402
from sim.mujoco.model import Robot  # noqa: E402


@pytest.fixture
def poses():
    names = Robot(covers=True).names[::-1]  # exported joint order can differ from the URDF
    poses = {"joints": names}
    for clip in ("same", "reach"):
        for kind in ("ref", "track"):
            track = kind == "track"
            # Nearest 30 Hz reference indices at 50 Hz are 0, 1, 1, 2.
            frames = [0, 1, 1, 2] if track else [0, 1, 2]
            n = len(frames) if clip == "same" else 1
            p = f"{kind}|{clip}|"
            poses[p + "dt"] = 1 / (50 if track else 30)
            poses[p + "pos"] = np.tile([2, 3, 0.24] if track else [0, 0, 0.13], (n, 1))
            poses[p + "quat"] = np.tile([0, 0, 1, 0] if track else [0, 0, 0, 1], (n, 1))
            q = np.zeros((n, len(names)))
            if clip == "same":
                q[:, names.index("left_knee")] = frames
                q[:, names.index("right_gripper")] = np.radians([0, 0, 0, 20] if track else [0] * n)
            elif track:
                q[:, names.index("right_elbow")] = np.pi / 3
            poses[p + "q"] = q
    return poses


def test_score_uses_replay_times_and_pelvis_heading(poses, tmp_path, monkeypatch, capsys):
    path = tmp_path / "poses.npz"
    np.savez(path, **poses)
    monkeypatch.setattr(sys, "argv", ["render_tracking.py", "score", str(path)])
    render_tracking.main()
    lines = [" ".join(row.split()) for row in capsys.readouterr().out.splitlines()]
    # A 60 degree bend moves one wrist by the forearm length (8 cm), the other by zero.
    assert lines[1:] == [
        "reach 4.0 cm 0.0 cm 130 / 240 mm 0.0°",
        "same 0.0 cm 0.0 cm 130 / 240 mm 10.0°",
        "Mean per clip 2.0 cm 0.0 cm",
    ]


def test_score_filters_clips_and_rejects_stale_joints(poses, tmp_path, capsys):
    path = tmp_path / "poses.npz"
    np.savez(path, **poses)
    render_tracking.score(path, ["reach"])
    output = capsys.readouterr().out
    assert "reach" in output and "same" not in output
    poses["joints"][0] = "stale_joint"
    np.savez(path, **poses)
    with pytest.raises(ValueError, match="joints must match"):
        render_tracking.score(path, [])


def test_score_rejects_partial_joint_samples(poses, tmp_path):
    path = tmp_path / "poses.npz"
    poses["ref|same|q"] = poses["ref|same|q"][:, :1]
    np.savez(path, **poses)
    with pytest.raises(ValueError, match="invalid pose data in ref same"):
        render_tracking.score(path, ["same"])


def test_human_keeps_moving_when_webp_combines_robot_frames(tmp_path):
    from PIL import Image

    from sim.motion.render_showcase import scene_times

    # Two identical robot poses were merged, while the human has three distinct samples.
    path = tmp_path / "pair.webp"
    Image.new("RGB", (10, 10), "red").save(
        path, save_all=True, append_images=[Image.new("RGB", (10, 10), "green")], duration=[133, 67]
    )
    with Image.open(path) as pair:
        assert [(pair.tell(), t, d) for t, d in scene_times(pair, 3, 15)] == [
            (0, 0, 67),
            (0, 67, 66),
            (1, 133, 67),
        ]
        for frames, fps in ((4, 15), (2, 15), (3, 10), (0, 15), (3, 0)):
            with pytest.raises(ValueError):
                list(scene_times(pair, frames, fps))


def test_cad_export_preserves_both_sampling_rates_and_joint_order(poses, tmp_path):
    from sim.motion.setup_protomotions import NAME, URDF, joint_specs, mjcf

    _, order = mjcf(joint_specs(), URDF.with_name(f"{NAME}_covers.urdf"))
    path, dest = tmp_path / "poses.npz", tmp_path / "cad"
    np.savez(path, **poses)
    render_tracking.score(path, ["same"], cad_dir=dest)
    with np.load(dest / "track/same.npz") as a, np.load(dest / "ref/same.npz") as b:
        assert (a["fps"], b["fps"]) == pytest.approx((50, 30))
        np.testing.assert_allclose(a["joint_angles"][:, order.index("left_knee")], [0, 1, 1, 2])
        np.testing.assert_allclose(b["joint_angles"][:, order.index("left_knee")], [0, 1, 2])
        np.testing.assert_allclose(a["base_frame_wxyz"][0], [0, 0, 0, 1])
    with pytest.raises(FileExistsError):
        render_tracking.score(path, ["reach"], cad_dir=dest)
