"""Stance fitting must reject moving feet and unsupported contact labels."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
pytest.importorskip("scipy")
from sim.motion.fix_sole_height import stance_shift  # noqa: E402


def stance():
    feet = np.zeros((60, 2, 2))
    feet[:, :, 1] = np.array([0.045, -0.045]) + 0.025 * np.linspace(0, 1, 60)[:, None]
    sole_z = np.zeros((60, 2))
    down = np.ones((60, 2), dtype=bool)
    down[30:33, 0] = False
    sole_z[30:33, 0] = 0.0008
    return feet, sole_z, down


def test_shared_slide_can_be_removed_with_a_brief_grounded_gap():
    feet, z, down = stance()
    shifted = feet + stance_shift(feet, z, down, 30)[:, None]
    assert np.linalg.norm(shifted - shifted[0], axis=2).max() < 0.001
    np.testing.assert_allclose(shifted[:, 0] - shifted[:, 1], feet[:, 0] - feet[:, 1])


@pytest.mark.parametrize(
    "problem", ["step", "travel", "lift", "long_gap", "above_floor", "starts_lifted"]
)
def test_steps_and_unverified_contacts_are_rejected(problem):
    feet, z, down = stance()
    if problem == "step":
        feet[20:, 1, 0] += 0.03
    if problem == "travel":
        feet[:, :, 1] += np.linspace(0, 0.06, 60)[:, None]
    if problem == "lift":
        z[20, 1] = 0.012
    if problem == "long_gap":
        down[30:36, 0] = False
    if problem == "above_floor":
        z[30, 0] = 0.003
    if problem == "starts_lifted":
        down[0, 1] = False
    with pytest.raises(ValueError):
        stance_shift(feet, z, down, 30)
