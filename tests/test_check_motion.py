"""Preserve the distinction between a pose review finding and a failed run."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.check_motion import (  # noqa: E402
    MAX_TRAVEL_ERROR_CM,
    check_frames,
    check_pose_samples,
    travel_errors,
)


def test_always_require_complete_motion_and_deep_tracking():
    clips = [
        dict(skill="one", status="missing", gate_failed=True),
        dict(skill="two", status="extra", gate_failed=True),
        dict(skill="three", status="incomplete", gate_failed=True),
        dict(skill="four", status="flagged", gate_failed=True, controller="deep_stance"),
        dict(skill="five", status="flagged", gate_failed=True, controller="guarded_policy"),
        dict(skill="six", status="clear", gate_failed=False, controller="deep_stance"),
    ]
    assert check_frames(clips) == ["one", "two", "three", "four"]
    assert check_frames(clips, strict=True) == ["one", "two", "three", "four", "five"]


def test_missed_step_cannot_hide_in_pelvis_relative_score():
    def clip(i, cm):
        return dict(
            skill="side",
            reference_index=i,
            status="flagged",
            metrics={"path": dict(peak_abs_error=cm, unit="cm")},
        )

    peaks = travel_errors([clip(0, 20.0), clip(1, 24.83), dict(status="incomplete")])
    assert [name for name, error in peaks.items() if error > MAX_TRAVEL_ERROR_CM] == ["001-side"]
    for value in (float("inf"), float("nan"), -1):
        with pytest.raises(ValueError, match="invalid path"):
            travel_errors([clip(1, value)])
    wrong_unit = clip(1, 0.25)
    wrong_unit["metrics"]["path"]["unit"] = "m"
    with pytest.raises(ValueError, match="invalid path"):
        travel_errors([wrong_unit])


def test_physics_samples_include_each_substep_and_the_initial_pose(tmp_path):
    np = pytest.importorskip("numpy")
    clips = [
        dict(status="clear", reference_index=5, skill="stand", frame_count=1),
        dict(status="flagged", reference_index=3, skill="side", frame_count=4),
    ]
    np.savez(tmp_path / "005-stand.npz", fps=250, joint_angles=np.zeros((1, 27)))

    def check(count, fps=250):
        np.savez(tmp_path / "003-side.npz", fps=fps, joint_angles=np.zeros((count, 27)))
        check_pose_samples(clips, tmp_path, control_dt=0.02, physics_dt=0.004)

    check(16)  # initial pose, then three intervals with five physics steps each
    for count in (1, 15, 17):
        with pytest.raises(ValueError, match=f"003-side: expected 16 physics samples, got {count}"):
            check(count)
    with pytest.raises(ValueError, match="sample rate"):
        check(16, fps=500)
    with pytest.raises(ValueError, match="timing"):
        check_pose_samples(clips, tmp_path, control_dt=float("nan"), physics_dt=0.004)
    # Matching the rounded frame count would hide drift between simulated
    # time and policy timestamps. A float32 period at 50 Hz is still valid.
    check(16)
    check_pose_samples(clips, tmp_path, control_dt=float(np.float32(0.02)), physics_dt=0.004)
    with pytest.raises(ValueError, match="whole number"):
        check_pose_samples(clips, tmp_path, control_dt=1 / 60, physics_dt=0.002)
