"""The unpowered variant must admit an actual case and preserve the screw seats."""

import io
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
pytest.importorskip("manifold3d")
trimesh = pytest.importorskip("trimesh")

from cad import check, drawing, electronics, frame, servo, torso_fit  # noqa: E402
from cad import fit_kit as kit  # noqa: E402
from cad.build import DENSITY  # noqa: E402
from cad.lib import cyl, transform, union  # noqa: E402


@pytest.fixture(scope="module")
def stock():
    return kit.all_parts()


@pytest.fixture(scope="module")
def hosts(stock):
    return list(kit.variants(stock))


def test_case_sweeps_and_retainer_integrity(hosts):
    total = cases = pieces = 0
    for host, mounts, followers in hosts:
        parts, rows = kit.build_host(host, mounts, followers)
        cases += len(rows)
        pieces += len(parts)
        assert set(rows) == set(mounts)
        delta = sum(p.volume() for p in parts.values()) - host.solid.volume()
        if host.name == "torso":
            # Fixed 2.4 mm shoulders behind the six pre-installed seats.
            assert 0 < delta * DENSITY[host.material] * 1e-6 < 1.30
        elif host.name.endswith("_shin"):
            # The reinforced drive plate stays on one side of the split.
            assert 0 < delta * DENSITY[host.material] * 1e-6 < 14.5
            assert kit.overlap_mm3(*parts.values()) < 0.001
        else:
            assert delta <= 1e-4
        assert all(not s.is_empty() for s in parts.values())
        for joint, row in rows.items():
            total += row["screws"]
            for key in ("seated_mm3", "sweep_mm3", "rail_path_mm3"):
                assert row[key] < 0.001, (joint, key, row)
            original = kit.drive_sweep(host, joint, follower=joint in followers)
            if row["screws"] == 8:
                assert original.extra_mm3 > 1
            # Compare all material directly beneath each original M2 head.
            seats = union(
                *(
                    cyl(servo.PAN_HEAD, servo.TAB_T, "z", (x, y, z + servo.TAB_T / 2))
                    for x, y, z in servo._holes(row["screws"] == 8, True)
                )
            )
            seats = transform(seats, kit.to_host(host.link, joint))
            before = (host.solid ^ seats).volume()
            after = sum((p ^ seats).volume() for p in parts.values())
            assert before > row["screws"] * 10
            if host.name == "torso":
                # Near tabs recover some bearing surface where the former
                # cross-drilled relief for another screw cut into the seat.
                assert after >= before - 0.001
                assert ((host.solid ^ seats) - union(*parts.values())).volume() < 0.001
            else:
                assert after == pytest.approx(before, abs=0.001), joint
    assert (len(hosts), cases, pieces, total) == (19, 27, 65, 192)


def test_shin_backing_clears_shells_servos_and_fasteners(stock):
    shins = {p.name: p for p in stock if p.name.endswith("_shin")}
    host = shins["left_shin"]
    backing = kit.cheek_backing(host)
    reflected = kit.cheek_backing(shins["right_shin"]).mirror([0, 1, 0])
    assert (backing - reflected).volume() < 0.001
    assert (reflected - backing).volume() < 0.001
    others = [row for row in check.solids(stock) if row[0] != host.name]
    others.extend((label, item.link, item.solid) for label, item in check.hardware_items(stock))
    for pose, angles in check.poses():
        if angles and not any(k.startswith(("left_knee", "left_ankle")) for k in angles):
            continue
        frames = check.link_poses(check.allowed(angles))
        local = np.linalg.inv(frames[host.link])
        for name, link, solid in others:
            if link not in frames:
                continue
            other = transform(solid, local @ frames[link])
            if name == "left_thigh_back" and angles.get("left_knee") == 135:
                assert backing.min_gap(other, 2) > 1
            if not check._boxes_apart(backing, other):
                assert kit.overlap_mm3(backing, other) < 0.001, (pose, name)


def test_torso_prefits_and_driver_routes(hosts):
    host, mounts, followers = next(row for row in hosts if row[0].name == "torso")
    parts, _ = kit.build_host(host, mounts, followers)
    matrices = {j: kit.to_host(host.link, j) for j in mounts}
    assert len(parts) == 11
    assert len(torso_fit.bench_heads(host, parts, matrices)) == 6
    report = torso_fit.trial(host, parts, matrices)
    for joint, row in report.items():
        assert row["bench"] == row["inside"] == 2
        assert row.get("outward", 0) == (0 if joint == "neck_yaw" else 4)
        assert row["prefit_sweep_mm3"] < 0.001
        assert row["transfer_gap_mm"] >= 1
        inward = -matrices[joint][:3, 2]
        for name in torso_fit.seat_names(joint):
            seat = parts[name]
            assert kit.encode(name, seat)
            assert (seat ^ parts["torso"]).volume() < 0.001
            # At least 19 mm² under each seat on the fixed backing.
            assert (seat.translate(0.1 * inward) ^ parts["torso"]).volume() > 1.9
    fitted = union(*parts.values())
    extra = (fitted - host.solid).translate(drawing.ORIGIN[host.link])
    for part in electronics.torso_items():
        assert (extra ^ part.solid).volume() < 0.001
    for tool in frame.board_tools():
        assert (extra ^ tool).volume() < 0.001

    # A wider grip cannot follow the same route through the chest.
    wide = []
    for _, joint, role, head, axis, sign in torso_fit._screws(host, matrices):
        if role == "inside" and joint.endswith("shoulder_pitch"):
            _, travel = torso_fit.driver_path(head, axis, sign, True, grip=15)
            wide.append((fitted ^ travel).volume())
    assert len(wide) == 4 and min(wide) > 1


def test_knee_trial_stls_and_access_ports(hosts):
    count = 0
    legs, prints = {}, {}
    for host, mounts, followers in hosts:
        if host.name not in {"left_shin", "left_thigh", "left_upper_arm", "right_upper_arm"}:
            continue
        parts, _ = kit.build_host(host, mounts, followers)
        if not host.name.endswith("_upper_arm"):
            legs[host.name] = host
            prints.update(parts)
            for name, solid in parts.items():
                stl = trimesh.load_mesh(io.BytesIO(kit.encode(name, solid)), file_type="stl")
                assert stl.is_volume and stl.body_count == 1
                count += 1
            continue
        ports = kit.arm_ports(host)
        assert (host.solid ^ ports).volume() > 90
        assert sum((p ^ ports).volume() for p in parts.values()) < 0.001
    assert count == 5
    paths = kit.knee_access.trial(legs["left_thigh"], legs["left_shin"], prints)
    assert paths["closed_shin_overlap_at_6mm_mm3"] > 6
    assert paths["final_driver_paths"] == 12
    for key in ("open_shin", "drive_cheek"):
        assert paths[key]["seated_mm3"] < 0.001
        assert paths[key]["travel_mm"] > 1


def test_approach_rejects_interference_between_clear_endpoints():
    # A very thin wall lies between the clear starting and ending positions.
    block = kit.span((0, 2), (0, 0.05), (0, 1))
    wall = kit.span((0, 2), (2.2, 2.21), (0, 1))
    with pytest.raises(ValueError, match="blocked"):
        kit.knee_access.approach(wall, block, 1)
    assert kit.knee_access.approach(wall, block, -1)["seated_mm3"] == 0


def test_existing_output_is_never_replaced(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["fit_kit", "--out", str(tmp_path)])
    with pytest.raises(SystemExit, match="2"):
        kit.main()
