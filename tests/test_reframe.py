"""Design invariants for the purchased kit and the two assembly datums."""

import sys
from collections import Counter
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
np = pytest.importorskip("numpy")
pytest.importorskip("manifold3d")
pytest.importorskip("trimesh")

from cad import drawing, electronics, export, frame, harness, layout, wiring  # noqa: E402
from tools.bom.book import read_book  # noqa: E402


def test_fasteners_and_attachments():
    # Purchased counts for the original frame, including both hands and all covers.
    parts = yaml.safe_load(export.MODEL.read_text())
    used = Counter()
    for part in parts.values():
        used.update(part["hardware"])
    expected = {
        "M2 x 5 pan head screw (servo case)": 192,
        "M2 x 3 heat-set insert": 35,
        "M2 x 6 screw (shell)": 35,
        "M2 x 6 screw (camera)": 2,
        "M2.5 x 6 screw (computer)": 4,
        "M2.5 x 8 screw (boards)": 16,
        "M3 x 6 button head screw (drive horn)": 48,
        "M3 x 6 button head screw (follower horn)": 12,
        "M3 x 8 button head screw (drive horn)": 56,
        "M3 x 8 button head screw (follower horn)": 48,
        "M3 x 12 button head screw (drive horn)": 4,
        "M6 eye bolt (back)": 2,
        "M6 hex nut (eye bolt)": 2,
    }
    assert {k: v for k, v in used.items() if k.startswith("M")} == expected
    assert used["TPU finger pad (glued)"] == export.PAD_QTY
    assert used["hook-and-loop strap, 12.7 x 200 mm (battery)"] == 2


def test_print_changes_cannot_hide_different_hardware_or_stock():
    data, rows = read_book(), export.part_rows()
    assert export.print_changes(data, rows)
    for field, value in (("material", "other"), ("qty", 2), ("part", "extra")):
        with pytest.raises(ValueError):
            export.print_changes(data, [dict(rows[0], **{field: value}), *rows[1:]])
    with pytest.raises(ValueError):
        export.print_changes(data, rows[1:])


def test_harness_fits_shortest_listed_lengths():
    rows = harness.table()
    assert harness.counts(rows) == {100: 4, 150: 7, 200: 6, 300: 5, 400: 5}
    legs = {r["chain"]: r["mm"] for r in rows if r["frm"] == "adapter"}
    assert legs["left leg"] < legs["right leg"] <= 300
    lengths = {row["chain"]: row["mm"] for row in rows}
    assert lengths["left power"] + lengths["right power"] <= 800
    assert lengths["camera ribbon"] <= 300
    assert lengths["IMU cable"] <= 450
    assert max(lengths[k] for k in lengths if k.startswith("USB,")) <= 300
    assert len(wiring.load()["straps"]) <= 20


def test_drawing_datums_and_imu():
    # The waist horn and case are drawn in different assemblies but must coincide.
    assert np.allclose(
        drawing.WAIST_DRIVE.at([0, 0, 0]) + drawing.UPPER_OFFSET,
        layout.SERVOS["waist_yaw"].at([0, 0, 0]),
    )
    for name, servo in drawing.SERVOS.items():
        actual = layout.SERVOS[name]
        assert np.allclose(
            servo.at([0, 0, 0]) - drawing.ORIGIN[servo.link],
            actual.at([0, 0, 0]) - layout.ORIGIN[servo.link],
        )
    imu = next(
        b for b in layout.SKEL["bodies"] if b["link"] == "pelvis" and b["budget"] == "electronics"
    )
    assert np.allclose(np.mean(electronics.IMU, axis=1), np.array(imu["xyz"]) * 1000, atol=0.1)


def test_sole_matches_support_polygon_extents():
    foot = next(c for c in layout.SKEL["collisions"] if c["link"] == "left_foot_link")
    bounds = np.array(frame.foot_sole().solid.bounding_box()).reshape(2, 3)
    size = np.array(foot["size"]) * 1000
    center = np.array(foot["xyz"]) * 1000
    assert np.allclose(np.ptp(bounds, axis=0)[:2], size[:2])
    assert np.allclose(bounds.mean(axis=0)[:2], center[:2])
    assert bounds[0, 2] == pytest.approx(center[2] - size[2] / 2)


def test_checklist_keeps_purchases_and_isolates_prints(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "tools" / "bom"))
    import checklist  # noqa: PLC0415

    monkeypatch.setattr(checklist, "STATE", tmp_path / "progress.json")
    purchased = read_book()["lines"]
    buy_key = "buy/" + purchased[0]["id"]
    checklist.save({buy_key: {"inHand": True}, "make/pelvis": {"ordered": True}})
    items = {r["key"]: r for r in checklist.catalog()}
    assert {k for k in items if k.startswith("buy/")} == {"buy/" + r["id"] for r in purchased}
    assert "make/pelvis" not in items
    key = "make/pelvis/reframe"
    size = next(p["size_mm"] for p in export.part_rows() if p["part"] == "pelvis")
    assert items[key]["detail"].startswith(size + " mm")
    checklist.save({key: {"inHand": True}})
    state = checklist.read_state()
    assert state[buy_key]["inHand"] and state["make/pelvis"]["ordered"]
    assert state[key]["inHand"] and not state[key]["ordered"]


def test_route_requiring_more_cables_preserves_fitted_harness(tmp_path, monkeypatch):
    candidate = wiring.load()
    candidate["leads"][0]["routed_mm"] = 500
    fitted = tmp_path / "harness_routes.yaml"
    fitted.write_text("fitted")
    monkeypatch.setattr(wiring, "ROOT", tmp_path)
    monkeypatch.setattr(wiring, "OUT", fitted)
    monkeypatch.setattr(wiring, "route", lambda: candidate)
    assert wiring.main() == 1
    assert fitted.read_text() == "fitted"
    path = tmp_path / "outputs" / "reframe" / "candidate_routes.yaml"
    assert yaml.safe_load(path.read_text()) == candidate


def test_hip_guards_clear_belt_in_combined_flexion():
    # The front lip of each hip guard can swing into the belt even when
    # independent pitch and roll sweeps both pass.
    from cad import check, shells

    pieces = [frame.pelvis(), frame.hip_pitch_bracket()]
    frames = {p.name: p.solid.translate(drawing.ORIGIN[p.link]) for p in pieces}
    belt = shells.girdle(frames)[0].solid
    pod = shells.hip_guard(frames)[0]
    hip = "left_hip_pitch_link"
    for roll, pitch in ((0, 120), (15, 80), (30, 75), (45, 65)):
        poses = check.link_poses({"left_hip_pitch": pitch, "left_hip_roll": roll})
        placed = drawing.to_link(pod, hip).transform(poses[hip][:3])
        assert (placed ^ belt).volume() < 1e-5, (roll, pitch)


def test_wrist_passes_hip_guard_at_inward_roll_limit():
    # The closest approach is between the sampled shoulder poses, just
    # before the coupled roll limit reaches its minimum at 15 degrees.
    from cad import check, shells

    pieces = [
        frame.hip_pitch_bracket(),
        frame.shoulder_bracket(),
        frame.upper_arm(),
        frame.forearm(),
        frame.palm(),
    ]
    frames = {p.name: p.solid.translate(drawing.ORIGIN[p.link]) for p in pieces}
    guard = shells.hip_guard(frames)[0]
    hand = next(p for p in shells.arm_shells(frames) if p.name == "left_hand_cover")
    for pitch in (13, 13.4, 13.5, 14, 15, 16):
        pose = {"left_shoulder_pitch": pitch}
        pose["left_shoulder_roll"] = check.lowest("left_shoulder_roll", pose)
        world = check.link_poses(pose)
        placed = hand.solid.transform(world[hand.link][:3])
        assert placed.min_gap(guard, 2) > 1, pitch
