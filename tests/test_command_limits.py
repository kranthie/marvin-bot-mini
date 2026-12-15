"""Command guards constrain the request without erasing the policy's raw output."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
from sim.motion.command_limits import CommandLimits  # noqa: E402

NAMES = [
    f"{side}_shoulder_{axis}" for side in ("left", "right") for axis in ("pitch", "roll", "yaw")
]
RANGES = np.deg2rad([[-120, 150], [-15, 120], [-30, 90]] * 2)


def test_limits_both_sides_and_covers_pitch_crossing_the_raised_floor():
    measured = np.deg2rad([-40, 3, 70, 70, 20, 10])
    raw = np.deg2rad([65, -15, 105, 65, -20, -42]).astype(np.float32)
    original = raw.copy()
    command = CommandLimits(NAMES, RANGES, 2.0)(raw, measured)
    np.testing.assert_allclose(np.rad2deg(command), [65, 6, 90, 65, -13, -30], atol=1e-5)
    np.testing.assert_array_equal(raw, original)
    assert command.dtype == raw.dtype


def test_guard_respects_a_sloped_floor_and_safe_requested_roll():
    target = np.deg2rad([45, -10, 70, 0, 15, 12])
    command = CommandLimits(NAMES, RANGES, 0)(target, target)
    np.testing.assert_allclose(np.rad2deg(command), [45, -8.5, 70, 0, 15, 12])


@pytest.mark.parametrize("margin", [-1, np.inf, 120])
def test_guard_rejects_invalid_margins(margin):
    with pytest.raises(ValueError):
        CommandLimits(NAMES, RANGES, margin)
