"""Exercise the frame report CLI with tiny in-memory motion libraries."""

import base64
import json
import re
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
from sim.motion import diagnose_tracking as review  # noqa: E402
from sim.motion import inspection_model as visuals  # noqa: E402


def library(files, counts):
    n = sum(counts)
    rot = np.zeros((n, 2, 4))
    rot[..., 3] = 1
    return dict(
        motion_files=files,
        length_starts=np.cumsum([0] + counts[:-1]),
        motion_num_frames=counts,
        motion_dt=[0.02] * len(files),
        gts=np.zeros((n, 2, 3)),
        grs=rot,
        dps=np.zeros((n, 1)),
    )


def synthetic_trace(n):
    fields = {
        key: np.zeros((n, 1))
        for key in [
            "issued_rad",
            "applied_mean_rad",
            "peak_abs_torque_nm",
            "pwm_saturated_fraction",
        ]
    }
    for values in fields.values():
        values[0] = np.nan
    return dict(
        joint_names=["wrist"], joint_limits_rad=[[-1, 1]], reference_rad=np.zeros((n, 1)), **fields
    )


def clip_payload(folder):
    html = (folder / "clip-000.html").read_text()
    raw = re.search(r'<script id="data" type="application/json">(.*?)</script>', html, re.S)
    return json.loads(raw.group(1))


@pytest.fixture
def run_report(tmp_path, monkeypatch):
    model = tmp_path / "model.xml"
    model.write_text(
        '<mujoco><worldbody><body name="pelvis"><freejoint/>'
        '<body name="hand"><joint name="wrist"/></body></body></worldbody></mujoco>'
    )

    def run(rollout, reference, *options, exit_code=None):
        # Only the loader needs PyTorch. The actual CLI, scoring and file writers run normally.
        inputs = {"rollout.pt": rollout, "ref.pt": reference}
        monkeypatch.setitem(
            sys.modules,
            "torch",
            SimpleNamespace(load=lambda path, **kwargs: inputs[path.name]),
        )
        monkeypatch.setattr(
            sys,
            "argv",
            [
                "diagnose_tracking",
                "rollout.pt",
                "ref.pt",
                str(tmp_path),
                "--mjcf",
                str(model),
                *options,
            ],
        )
        if exit_code is None:
            review.main()
        else:
            with pytest.raises(SystemExit) as exc:
                review.main()
            assert exc.value.code == exit_code
        return tmp_path

    return run


def test_match_prefers_full_path_and_never_guesses_between_duplicates():
    names = ["/a/walk.motion", "/b/walk.motion", "/b/turn.motion"]
    assert review.match_clips(names, ["/new/turn.motion", "/b/walk.motion"]) == {2: 0, 1: 1}
    for ids in [["/new/walk.motion"], ["/b/walk.motion"] * 2, ["unknown.motion"]]:
        with pytest.raises(ValueError, match="unique"):
            review.match_clips(names, ids)


def test_gate_records_missing_and_truncated_clips_and_respects_selection(run_report):
    ref = library(
        ["dir/soma_step.motion", "dir/reach.motion", "turn.motion", "kick.motion"], [8] * 4
    )
    rollout = library(["moved/reach.motion", "moved/soma_step.motion", "turn.motion"], [8, 6, 0])
    rollout["reference_sampling"] = "motion_player"
    folder = run_report(rollout, ref, "--fail-on-findings", exit_code=1)
    report = json.loads((folder / "summary.json").read_text())
    assert report["frames"] == 14
    assert [(r["skill"], r["status"]) for r in report["clips"]] == [
        ("step", "incomplete"),
        ("reach", "clear"),
        ("turn", "missing"),
        ("kick", "missing"),
    ]
    assert report["clips"][0]["coverage_fraction"] == 0.75
    assert "page" not in report["clips"][2]
    run_report(rollout, ref, "--clip", "reach", "--fail-on-findings")
    assert [r["skill"] for r in json.loads((folder / "summary.json").read_text())["clips"]] == [
        "reach"
    ]


def test_cli_requires_alignment_for_legacy_and_gates_measured_errors(run_report, capsys):
    ref = library(["look.motion"], [12])
    rollout = library(["look.motion"], [12])
    rollout["dps"][1:10] = np.deg2rad(26)
    run_report(rollout, ref, exit_code=2)
    assert "unmarked rollout" in capsys.readouterr().err
    folder = run_report(rollout, ref, "--alignment", "time")
    report = json.loads((folder / "summary.json").read_text())
    (event,) = report["clips"][0]["events"]
    assert (event["name"], event["start_frame"], event["end_frame"]) == ("wrist", 1, 9)
    run_report(rollout, ref, "--alignment", "time", "--fail-on-findings", exit_code=1)
    run_report(rollout, ref, "--alignment", "time", "--joint-deg", "30", "--fail-on-findings")


def test_trace_preserves_reset_gap_and_matches_pose_before_reporting(run_report, capsys):
    ref = library(["source</script>/turn.motion"], [8])
    rollout = library(["turn.motion"], [8])
    rollout["reference_sampling"] = "motion_player"
    rollout["dps"][1:, 0] = np.deg2rad(-40)
    trace = synthetic_trace(8)
    trace["policy_rad"] = np.full((8, 1), np.deg2rad(-55))
    trace["requested_rad"] = np.full((8, 1), np.deg2rad(-33))
    rollout["clip_controllers"] = ["deep_stance"]
    rollout["hand_clearance_mm"] = 12
    trace["issued_rad"][1:] = np.deg2rad(-30)
    trace["applied_mean_rad"][1:] = np.deg2rad(-32)
    trace["pwm_saturated_fraction"][1:] = 0.4
    trace["peak_abs_torque_nm"][1:] = 1.5
    rollout["drive_trace"] = trace
    folder = run_report(rollout, ref)
    payload = clip_payload(folder)
    assert payload["model"] is None  # A different skeleton still supports the pose overlay.
    assert payload["summary"]["reference"] == ref["motion_files"][0]
    assert payload["parents"] == [-1, 0]
    assert payload["drive"]["applied"][0] == [None]
    assert payload["drive"]["applied"][1] == [-32]
    assert payload["drive"]["policy"][1] == [-55]
    assert payload["drive"]["requested"][1] == [-33]
    assert payload["summary"]["controller"] == "deep_stance"
    assert "predicted gap of 12 mm" in (folder / "index.html").read_text()
    evidence = payload["summary"]["events"][0]["drive"]
    assert evidence["largest_gap"] == "mean_abs_issued_minus_reference_deg"
    assert "issued command vs. target pose 30.0°" in (folder / "index.html").read_text()
    assert evidence["mean_abs_actual_minus_applied_deg"] == pytest.approx(8)
    assert evidence["mean_abs_applied_minus_issued_deg"] == pytest.approx(2)
    assert evidence["mean_abs_issued_minus_reference_deg"] == pytest.approx(30)
    trace["reference_rad"][4, 0] = 1.0
    run_report(rollout, ref, exit_code=2)
    assert "aligned target" in capsys.readouterr().err


@pytest.mark.parametrize("built", [False, True])
def test_report_embeds_link_geometry_and_world_rotations(run_report, tmp_path, monkeypatch, built):
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        '<robot name="test"><link name="hand"><visual><geometry><mesh filename="hand.stl"/>'
        '</geometry><material name="petg"/></visual></link><link name="pelvis"/></robot>'
    )
    monkeypatch.setattr(visuals, "DESCRIPTION", tmp_path)
    monkeypatch.setattr(
        review, "inspection_model", lambda names: visuals.inspection_model(names, urdf)
    )
    if built:
        # One binary STL face in link-local metres, including negative coordinates.
        triangle = [-0.03, 0, -0.01, 0.01, 0, -0.01, 0, 0.04, -0.01]
        (tmp_path / "hand.stl").write_bytes(struct.pack("<80sI12fH", b"", 1, 0, 0, 1, *triangle, 0))
    else:
        (tmp_path / "cad_model.yaml").write_text(
            "hand: {size_mm: [20, 40, 60], com: [-0.02, 0.01, 0.0]}"
        )
    ref, rollout = library(["wave.motion"], [2]), library(["wave.motion"], [2])
    ref["grs"][1, 1] = [1, 0, 0, 1]
    rollout["grs"][1, 1] = [0, -1, 0, 1]
    folder = run_report(rollout, ref, "--alignment", "time")
    payload = clip_payload(folder)
    assert payload["model"]["approximate"] is not built
    (part,) = payload["model"]["parts"]
    assert part["link"] == 1 and part["material"] == "petg"
    xyz = np.frombuffer(base64.b64decode(part["xyz"]), dtype="<i2").reshape(-1, 3)
    faces = np.frombuffer(base64.b64decode(part["faces"]), dtype="<u2").reshape(-1, 3)
    if built:
        np.testing.assert_array_equal(xyz[faces].ravel(), np.array(triangle) * 10000)
    else:
        assert len(faces) == 12
        np.testing.assert_array_equal(xyz.min(0), [-300, -100, -300])
        np.testing.assert_array_equal(xyz.max(0), [-100, 300, 300])
    for label, source in (("actual", rollout), ("reference", ref)):
        q = payload["frames"][f"{label}_body_xyzw"][1][1]
        np.testing.assert_allclose(q, source["grs"][1, 1] / np.sqrt(2), atol=1e-6)


def test_scoped_gate_preserves_all_findings_and_requires_coverage(run_report):
    ref = library(["gesture.motion", "new.motion"], [10, 10])
    rollout = library(["gesture.motion"], [10])
    rollout["reference_sampling"] = "motion_player"
    rollout["dps"][1:, 0] = np.deg2rad(50)
    gate = ("--gate-channel", "height", "--fail-on-findings")
    folder = run_report(rollout, ref, "--clip", "gesture", *gate)
    (skill,) = json.loads((folder / "summary.json").read_text())["clips"]
    assert [event["channel"] for event in skill["events"]] == ["joint"]
    run_report(rollout, ref, "--clip", "gesture", "--gate-channel", "joint", *gate, exit_code=1)
    run_report(rollout, ref, *gate, exit_code=1)
    assert json.loads((folder / "summary.json").read_text())["clips"][1]["status"] == "missing"


def test_surplus_rollout_frames_are_reported_even_with_recorded_drives(run_report):
    ref, rollout = library(["gesture.motion"], [8]), library(["gesture.motion"], [9])
    rollout["reference_sampling"] = "motion_player"
    rollout["drive_trace"] = synthetic_trace(9)
    folder = run_report(rollout, ref, "--fail-on-findings", exit_code=1)
    (skill,) = json.loads((folder / "summary.json").read_text())["clips"]
    assert skill["status"] == "extra"
    assert skill["frame_count"] == 8 and skill["unscored_tail_frames"] == 1


def test_capture_clock_preserves_player_and_newton_endpoint_rounding(run_report):
    # At an exact half-step a serialized float32 period can change the player's round().
    ref = library(["gesture.motion"], [400])
    ref["motion_dt"] = [np.float32(0.01)]
    rollout = library(["gesture.motion"], [200])
    rollout.update(
        reference_sampling="motion_player", control_dt=0.02, motion_dt=[np.float32(0.02)]
    )
    run_report(rollout, ref, "--fail-on-findings")

    # Newton floors the stored duration divided by the control period.
    ref = library(["gesture.motion"], [16])
    ref.update(motion_lengths=[np.float32(0.3)], motion_dt=[np.float32(0.02)])
    rollout = library(["gesture.motion"], [15])
    run_report(rollout, ref, "--alignment", "newton", "--fail-on-findings")


@pytest.mark.parametrize(
    "field,value",
    [
        ("joint_limits_rad", [[1, -1]]),
        ("joint_limits_rad", [[0, np.inf]]),
        ("pwm_saturated_fraction", [[np.nan], [1.01]]),
        ("pwm_saturated_fraction", [[np.nan], [-0.01]]),
        ("peak_abs_torque_nm", [[np.nan], [-1.0]]),
    ],
)
def test_invalid_measurements_cannot_supply_drive_evidence(field, value):
    f = {key: np.zeros((2, 1)) for key in ["actual_joint_deg", "reference_joint_deg"]}
    trace = synthetic_trace(2)
    trace[field] = np.asarray(value)
    with pytest.raises(ValueError):
        review.drive_view(trace, slice(0, 2), f, ["wrist"])


def test_depth_link_opens_lowest_target_frame_even_when_replay_is_late(run_report):
    ref = library(["squat.motion"], [12])
    replay = library(["squat.motion"], [12])
    ref["gts"][:, :, 2] = replay["gts"][:, :, 2] = 0.28
    ref["gts"][2:8, :, 2] = 0.14
    replay["gts"][4:10, :, 2] = 0.14
    folder = run_report(replay, ref, "--alignment", "time")
    html = (folder / "index.html").read_text()
    assert 'href="clip-000.html#frame=2">14.0 / 28.0 cm' in html
    assert "0.06 of 0.10 s" in html


def test_guarded_trace_separates_requested_and_issued_angles(run_report):
    ref = library(["step.motion"], [10])
    replay = library(["step.motion"], [10])
    replay["reference_sampling"] = "motion_player"
    replay["command_margin_deg"] = 2
    replay["dps"][1:, 0] = np.deg2rad(40)
    trace = synthetic_trace(10)
    trace["requested_rad"] = trace["issued_rad"].copy()
    trace["requested_rad"][1:] = np.deg2rad(77)
    trace["issued_rad"][1:] = np.deg2rad(56)
    replay["drive_trace"] = trace
    folder = run_report(replay, ref)
    payload = clip_payload(folder)
    assert payload["drive"]["requested"][1] == [77]
    assert payload["drive"]["issued"][1] == [56]
    assert payload["summary"]["events"][0]["drive"][
        "mean_abs_requested_minus_issued_deg"
    ] == pytest.approx(21)
    assert "2° margin above the coupled" in (folder / "index.html").read_text()


def test_controller_labels_follow_clip_identifiers_in_report_and_pages(run_report):
    ref = library(["wave.motion", "walk.motion"], [5, 5])
    rollout = library(["walk.motion", "wave.motion"], [5, 5])
    rollout["reference_sampling"] = "motion_player"
    rollout["clip_controllers"] = ["assisted_arms", "planted_gesture"]
    folder = run_report(rollout, ref)
    report = json.loads((folder / "summary.json").read_text())
    assert [(s["skill"], s["controller"]) for s in report["clips"]] == [
        ("wave", "planted_gesture"),
        ("walk", "assisted_arms"),
    ]
    index = (folder / "index.html").read_text()
    for title in ("Planted gesture", "Assisted arms"):
        assert f"<small>{title}</small>" in index
    assert clip_payload(folder)["summary"]["controller"] == "planted_gesture"
    selected = run_report(rollout, ref, "--clip", "walk")
    assert "Assisted arms" in (selected / "index.html").read_text()
    assert "Planted gesture" not in (selected / "index.html").read_text()


def test_legacy_labels_default_to_policy_but_missing_controllers_are_rejected(run_report, capsys):
    ref = library(["wave.motion"], [5])
    rollout = dict(ref, reference_sampling="motion_player")
    assert clip_payload(run_report(rollout, ref))["summary"]["controller"] == "policy"
    rollout["clip_controllers"] = []
    run_report(rollout, ref, exit_code=2)
    assert "one controller per clip" in capsys.readouterr().err
