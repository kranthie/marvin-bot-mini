"""Timing, coordinates and sustained-error detection for motion review."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
from sim.motion.frame_diagnostics import Limits, analyze_clip, follows_depth, pelvis_depth  # noqa: E402

BODIES = ["pelvis", "hand"]
JOINTS = ["elbow", "wrist"]


def test_depth_requires_correct_height_and_continuous_hold_at_the_right_time():
    target = np.r_[28, 19, np.full(26, 13), 19, 28]
    actual = target + 0.3
    assert follows_depth(pelvis_depth(actual, target, 0.02))
    assert not follows_depth(pelvis_depth(target + 1.1, target, 0.02))
    assert not follows_depth(pelvis_depth(target - 1.1, target, 0.02))
    actual[15] = 14.1  # The minimum still matches, but the hold is interrupted.
    assert not follows_depth(pelvis_depth(actual, target, 0.02))
    actual[15] = 13
    actual[-2] = 21  # Miss the return, while the entire hold still passes.
    assert not follows_depth(pelvis_depth(actual, target, 0.02))


def poses(n):
    p = np.zeros((n, 2, 3))
    p[:, :, 2] = 0.3
    p[:, 1, 0] = 0.2
    q = np.zeros((n, 2, 4))
    q[..., 3] = 1
    return dict(gts=p, grs=q, dps=np.zeros((n, 2)))


def test_height_only_and_signed_joint_error_with_event_boundaries():
    ref, pred = poses(10), poses(10)
    pred["gts"][2:9, :, 2] += 0.08
    pred["dps"][2:6, 0] = np.deg2rad(-35)
    pred["dps"][6:9, 0] = np.deg2rad(-40)
    pred["dps"][-1, 1] = 1  # a separate one-frame joint excursion
    summary, frames = analyze_clip(pred, 0.02, ref, 0.02, BODIES, JOINTS)
    assert summary["complete"] and summary["coverage_fraction"] == 1
    assert [(e["channel"], e["name"]) for e in summary["events"]] == [
        ("height", "pelvis"),
        ("joint", "elbow"),
    ]
    height, joint = summary["events"]
    assert (joint["start_frame"], joint["peak_frame"], joint["end_frame"]) == (2, 6, 8)
    assert joint["peak_error"] == pytest.approx(-40)
    assert height["duration_s"] == pytest.approx(0.12)
    assert height["peak_error"] == pytest.approx(8)
    np.testing.assert_allclose(frames["body_local_error_cm"], 0, atol=1e-10)


def test_independent_world_origins_and_headings_are_separated_from_limb_errors():
    pred, ref = poses(5), poses(5)
    ref["gts"][:, :, 0] += np.arange(5)[:, None] * 0.1
    pred["gts"][:, :, 0] = 3
    pred["gts"][:, :, 1] = ref["gts"][:, :, 0] - 1  # yaw +90 degrees
    pred["grs"][..., 2:] = np.sqrt(0.5)
    _, f = analyze_clip(pred, 0.2, ref, 0.2, BODIES, JOINTS)
    np.testing.assert_allclose(f["root_path_error_cm"], 0, atol=1e-10)
    np.testing.assert_allclose(f["body_local_error_cm"], 0, atol=1e-10)
    np.testing.assert_allclose(f["heading_error_deg"], 90)
    np.testing.assert_allclose(f["tilt_error_deg"], 0)
    np.testing.assert_allclose(f["root_error_cm"][0], [300, -100, 0])


def test_interpolated_rotation_wrap_and_visible_tilt():
    ref, pred = poses(2), poses(3)
    for k, deg in enumerate([170, -170]):
        a = np.deg2rad(deg / 2)
        ref["grs"][k, 0] = [0, 0, np.sin(a), np.cos(a)]
    a = np.deg2rad(20 / 2)
    pred["grs"][1, 0] = [0, np.sin(a), 0, np.cos(a)]  # a pitch, no yaw
    _, f = analyze_clip(pred, 0.5, ref, 1.0, BODIES, JOINTS)
    np.testing.assert_allclose(np.abs(f["heading_error_deg"]), [170, 180, 170])
    np.testing.assert_allclose(f["tilt_error_deg"], [0, 20, 0])


def test_world_rotations_follow_each_link_at_the_scored_frame():
    ref, pred = poses(2), poses(5)
    # An antipodal quaternion represents the same endpoint. The hand should turn
    # +120 degrees about X, while the measured hand turns independently about Y.
    ref["grs"][1, 1] = [-np.sqrt(3), 0, 0, -1]
    pred["grs"][1, 1] = [0, 2, 0, 2]
    result, frames = analyze_clip(pred, 0.25, ref, 1.0, BODIES, JOINTS, alignment="player")
    target, actual = frames["reference_body_xyzw"], frames["actual_body_xyzw"]
    assert target.shape == actual.shape == (5, 2, 4)
    np.testing.assert_allclose(np.linalg.norm(target, axis=-1), 1)
    np.testing.assert_allclose(np.linalg.norm(actual, axis=-1), 1)
    angle = np.deg2rad(15)  # quaternion half-angle at one quarter of the clip
    np.testing.assert_allclose(target[1, 1], [np.sin(angle), 0, 0, np.cos(angle)])
    np.testing.assert_allclose(actual[1, 1], [0, np.sqrt(0.5), 0, np.sqrt(0.5)])
    np.testing.assert_allclose(target[:, 0], actual[:, 0])
    assert not result["events"]
    pred["grs"][2, 1] = 0
    with pytest.raises(ValueError, match="zero-length hand quaternion at frame 2"):
        analyze_clip(pred, 0.25, ref, 1.0, BODIES, JOINTS)


def test_different_rates_partial_subset_and_post_step_evaluator():
    ref = poses(5)
    ref["dps"][:, 0] = np.arange(5)
    pred = poses(3)
    # At 0.16s control dt the 0.4s reference spans two or three steps depending on
    # endpoint rounding. Use 0.15 so player has four frames, regardless of tie rounding.
    partial, f = analyze_clip(pred, 0.15, ref, 0.1, BODIES, JOINTS, alignment="player")
    assert partial["expected_frame_count"] == 4 and partial["coverage_fraction"] == 0.75
    assert not partial["complete"]
    np.testing.assert_allclose(f["reference_frame"], [0, 4 / 3, 8 / 3])
    np.testing.assert_allclose(f["reference_joint_deg"][:, 0], np.rad2deg(f["reference_frame"]))
    full, f = analyze_clip(pred, 0.15, ref, 0.1, BODIES, JOINTS, alignment="time")
    assert full["complete"]
    np.testing.assert_allclose(f["reference_frame"], [0, 1.5, 3])
    full, f = analyze_clip(pred, 0.15, ref, 0.1, BODIES, JOINTS, alignment="newton")
    assert full["complete"] and full["unscored_tail_frames"] == 1
    np.testing.assert_allclose(f["time_s"], [0.15, 0.3])
    np.testing.assert_allclose(f["reference_frame"], [1.5, 3])


@pytest.mark.parametrize("fps,count", [(30, 31), (50, 16), (60, 61)])
def test_uniform_capture_keeps_final_sample_at_stored_float32_rate(fps, count):
    ref = poses(count)
    dt = float(np.float32(1 / fps))
    result, frames = analyze_clip(ref, dt, ref, dt, BODIES, JOINTS, alignment="time")
    assert result["frame_count"] == result["expected_frame_count"] == count
    assert result["unscored_tail_frames"] == 0
    assert frames["reference_frame"][-1] == pytest.approx(count - 1)
    short, _ = analyze_clip(poses(count - 1), dt, ref, dt, BODIES, JOINTS, alignment="time")
    assert not short["complete"]


def test_different_limbs_cannot_form_one_sustained_event():
    ref, pred = poses(10), poses(10)
    pred["dps"][1:5, 0] = 1
    pred["dps"][5:9, 1] = 1
    summary, _ = analyze_clip(pred, 0.02, ref, 0.02, BODIES, JOINTS)
    assert not summary["events"]
    summary, _ = analyze_clip(
        pred, 0.02, ref, 0.02, BODIES, JOINTS, limits=Limits(min_duration_s=0)
    )
    assert [(e["name"], e["start_frame"], e["end_frame"]) for e in summary["events"]] == [
        ("elbow", 1, 4),
        ("wrist", 5, 8),
    ]


def test_single_pose_and_invalid_measurements():
    ref = poses(1)
    summary, _ = analyze_clip(ref, 0.02, ref, 0.02, BODIES, JOINTS, alignment="player")
    assert summary["complete"] and not summary["events"]
    with pytest.raises(ValueError, match="height_cm"):
        Limits(height_cm=float("nan"))
    ref["dps"][0, 1] = np.inf
    with pytest.raises(ValueError, match="dps"):
        analyze_clip(ref, 0.02, ref, 0.02, BODIES, JOINTS)


def test_pelvis_hold_uses_a_shared_depth_and_overlapping_intervals():
    ref, pred = poses(15), poses(15)
    ref["gts"][2:10, :, 2] = 0.14
    ref["gts"][3, :, 2] = 0.13
    pred["gts"][4:7, :, 2] = 0.13
    pred["gts"][7, :, 2] = 0.08  # below the target band
    pred["gts"][8:14, :, 2] = 0.13  # most of this pause is late
    summary, _ = analyze_clip(pred, 0.02, ref, 0.02, BODIES, JOINTS)
    d = summary["pelvis_depth"]
    assert (d["reference_min_frame"], d["actual_min_frame"]) == (3, 7)
    assert d["reference_min_cm"] == pytest.approx(13)
    assert d["actual_min_cm"] == pytest.approx(8)
    assert d["actual_at_reference_min_cm"] == pytest.approx(30)
    assert d["reference_hold_s"] == pytest.approx(0.14)
    assert d["actual_hold_s"] == pytest.approx(0.1)
    assert d["simultaneous_hold_s"] == pytest.approx(0.04)


def test_pelvis_hold_requires_two_observed_endpoints():
    ref, pred = poses(3), poses(3)
    ref["gts"][1, :, 2] = 0.14
    summary, _ = analyze_clip(pred, 0.02, ref, 0.02, BODIES, JOINTS)
    d = summary["pelvis_depth"]
    assert d["reference_hold_s"] == d["actual_hold_s"] == d["simultaneous_hold_s"] == 0
