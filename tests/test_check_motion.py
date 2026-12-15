"""Preserve the distinction between a pose review finding and a failed run."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.check_motion import check_frames  # noqa: E402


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
