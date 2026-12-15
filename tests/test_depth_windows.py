"""Focused sampling must leave full skills intact and retain synchronized per-frame data."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
from sim.motion.depth_windows import depth_windows, training_library  # noqa: E402


def reference():
    pos = np.zeros((42, 2, 3))
    pos[:, :, 2] = 0.29
    pos[8:13, :, 2] = 0.14
    pos[25:32, :, 2] = 0.145
    pos[37, :, 2] = 0.145  # Brief low sample.
    return dict(
        motion_files=("soma_walk_keypoints.motion", "soma_squat_keypoints.motion"),
        motion_weights=np.array([1, 4], dtype=np.float32),
        motion_num_frames=np.array([6, 36]),
        motion_lengths=np.array([0.5, 3.5]),
        motion_dt=np.array([0.1, 0.1]),
        length_starts=np.array([0, 6]),
        gts=pos,
        contacts=np.arange(42) % 2 == 0,
        dps=np.arange(42)[:, None],
        lrs=None,
    )


def test_repeated_holds_share_extra_weight_and_keep_source_samples():
    lib = reference()
    out = training_library(lib, ["squat"], padding_s=0.3)
    assert out["motion_files"][2:] == ("squat_depth_0_9.motion", "squat_depth_16_28.motion")
    np.testing.assert_array_equal(out["motion_num_frames"], [6, 36, 10, 13])
    np.testing.assert_array_equal(out["length_starts"], [0, 6, 42, 52])
    np.testing.assert_array_equal(out["motion_weights"], [1, 4, 2, 2])
    np.testing.assert_allclose(out["motion_lengths"], [0.5, 3.5, 0.9, 1.2])
    for k in ("contacts", "gts", "dps"):
        np.testing.assert_array_equal(out[k][:42], lib[k])
        np.testing.assert_array_equal(out[k][42:52], lib[k][6:16])
        np.testing.assert_array_equal(out[k][52:], lib[k][22:35])
        assert out[k].dtype == lib[k].dtype
    assert out["lrs"] is None
    np.testing.assert_array_equal(lib["motion_weights"], [1, 4])


def test_context_merges_overlapping_windows_without_counting_a_brief_dip():
    height = reference()["gts"][:, 0, 2]
    assert depth_windows(height, 0.1, padding_s=0.7) == [(1, 39)]
    assert depth_windows(height, 0.1, padding_s=0.0, min_hold_s=0.5) == [(25, 32)]


@pytest.mark.parametrize("clips", [["walk"], ["unknown"], ["squat", "squat"], []])
def test_rejects_missing_or_uninformative_windows(clips):
    with pytest.raises(ValueError):
        training_library(reference(), clips)


def test_rejects_unknown_data_that_could_become_misaligned():
    with pytest.raises(ValueError, match="unsupported"):
        training_library(dict(reference(), extra=np.arange(42)), ["squat"])


def test_cannot_duplicate_a_window_or_slice_past_the_recording():
    train = training_library(reference(), ["squat"])
    with pytest.raises(ValueError, match="already exists"):
        training_library(train, ["squat"])
    malformed = reference()
    malformed["motion_num_frames"][1] += 1
    with pytest.raises(ValueError, match="bounds"):
        training_library(malformed, ["squat"])
