"""The optional CPU student consumes one clip at a time and has no default model."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
torch = pytest.importorskip("torch")
pytest.importorskip("mujoco")
pytest.importorskip("scipy")

from sim.motion.train_assist import LearnedPlanner, examples, features, train, transitions  # noqa: E402


def test_residual_pairs_the_actual_issue_frame_and_ignores_only_the_initial_nan():
    names = ["left_knee", "right_knee"]
    q = torch.arange(14, dtype=torch.float32).reshape(7, 2) * 0.01
    dt = 0.02
    x, base = features(q, dt, 11.1, 0.01, names)
    commanded = torch.full_like(q, torch.nan)
    commanded[1:] = base[:-1] + 0.1
    observed, residual = transitions(q, commanded, dt, 11.1, 0.01, names)
    torch.testing.assert_close(observed, x[:-1])
    torch.testing.assert_close(residual, torch.full_like(residual, 0.1))
    # Delay compensation uses the current speed of each channel.
    _, delayed = features(q, dt, 11.1, 0.02, names)
    torch.testing.assert_close(delayed - base, 0.01 * x[:, 2:4])
    commanded[1, 0] = torch.nan
    with pytest.raises(ValueError, match="nonfinite"):
        transitions(q, commanded, dt, 11.1, 0.01, names)


def test_residual_checkpoint_rejects_different_joint_order_or_sample_rate(tmp_path):
    names = ["left_knee", "right_knee"]
    checkpoint = tmp_path / "test.pt"
    x = torch.zeros(8, 6)
    state = train(x, torch.zeros(8, 2), names, 0.02, steps=2)
    torch.save(state, checkpoint)
    planner = LearnedPlanner(checkpoint)
    assert torch.isfinite(planner.residual(x, names, 0.02)).all()
    with pytest.raises(ValueError, match="joint order"):
        planner.residual(x, names[::-1], 0.02)
    with pytest.raises(ValueError, match="control step"):
        planner.residual(x, names, 0.01)
    with pytest.raises(ValueError, match="features"):
        planner.residual(x[:, :2], names, 0.02)
    state["scale"][0] = 0
    torch.save(state, checkpoint)
    with pytest.raises(ValueError, match="positive"):
        LearnedPlanner(checkpoint)


def test_teacher_trace_must_match_reference_and_use_default_planner(tmp_path):
    trace = tmp_path / "teacher.pt"
    library = tmp_path / "motions.pt"
    library.write_bytes(b"other motions")
    run = {"drive_trace": {"reference_sha256": "wrong", "policy_rad": [], "requested_rad": []}}
    torch.save(run, trace)
    with pytest.raises(ValueError, match="library does not match"):
        examples(trace, library)
    run["learned_plan_sha256"] = "another-student"
    torch.save(run, trace)
    with pytest.raises(ValueError, match="analytical"):
        examples(trace, library)
