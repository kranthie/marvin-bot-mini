"""Driver access includes both ends of every mirrored axis and the assembly step."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
pytest.importorskip("manifold3d")
pytest.importorskip("trimesh")

from cad import case_access, driver_trials, hardware, layout, servo  # noqa: E402
from cad import tool_access_audit as audit  # noqa: E402
from cad.lib import Part, box  # noqa: E402


@pytest.mark.parametrize("pan", [True, False])
@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("axis", range(3))
def test_shaft_starts_at_head_and_extends_away_from_shank(pan, direction, axis):
    point = np.array([3.5, 6.8, -9.1])
    inward = direction * np.eye(3)[axis]
    screw = hardware.screw(
        2 if pan else 3, 5 if pan else 12, point, inward, pan=pan, button=not pan
    )
    head, index, sign, tool = audit.shaft(screw, 3, 40)
    assert (index, sign) == (axis, -direction)
    expected = point - inward * (1.6 if pan else 1.65)
    assert head == pytest.approx(expected)
    lo, hi = np.array(tool.bounding_box()).reshape(2, 3)
    assert (lo + hi) / 2 == pytest.approx(expected - inward * 20)
    assert hi - lo == pytest.approx(3 + abs(inward) * 37)


@pytest.mark.parametrize("direction", [-1, 1])
def test_first_hit_omits_later_steps(monkeypatch, direction):
    monkeypatch.setattr(audit.layout, "SERVOS", {})
    monkeypatch.setattr(audit.layout, "ORIGIN", {"left_test": np.array([0, 10, 0])})
    name = "M2 x 5 pan head screw (servo case)"
    screw = hardware.screw(2, 5, [0, 0, 0], [0, -direction, 0], pan=True)
    item = hardware.Item(name, screw, into="left_case", link="left_test", access=box([1] * 3))
    block = box([4, 2, 4], [0, 12.6 * direction, 0])
    host = Part(
        "left_host",
        "left_test",
        "pa_cf",
        block,
        "test",
        hardware={name: 1},
        step=2,
        extra={"hardware": [item]},
    ).mirrored()
    first = Part("first", "right_test", "pa_cf", host.solid, "test", step=1)
    last = Part("last", "right_test", "pa_cf", host.solid, "test", step=3)
    parts = [host, first, last]
    (result,) = audit.inspect(parts, 40, 3, 2.4)
    assert result[2] == "right_case"
    assert result[3] == pytest.approx([0, -10 - direction * 1.6, 0])
    assert {h.obstacle: h.distance for h in result[-1]} == pytest.approx(
        {"first": 10, "right_host": 10}
    )
    (short,) = audit.inspect(parts, 9, 3, 2.4)
    assert not short[-1]
    host.extra["hardware"].clear()
    with pytest.raises(ValueError, match="missing"):
        list(audit.inspect(parts, 40, 3, 2.4))


def test_staged_groups_keep_every_joined_obstacle(monkeypatch):
    # Two separate sleeves each acquire their servo. Joining the second to
    # the first horn brings all four objects into the final operation.
    case = hardware.Item("M2 (servo case)", box([1] * 3))
    plate = hardware.Item("M3 (drive horn)", box([1] * 3))
    a = Part("a", "a", "pa_cf", box([1] * 3), "test")
    b = Part("b", "b", "pa_cf", box([1] * 3), "test")
    screws = [(a, case, "shoulder"), (b, case, "elbow"), (b, plate, "shoulder")]
    order = [("shoulder", "case"), ("elbow", "case"), ("shoulder", "horn")]
    monkeypatch.setattr(audit, "_order", lambda: order)
    groups = audit.assemblies(screws)
    assert groups[order[0]] == {"a", "shoulder servo"}
    assert groups[order[1]] == {"b", "elbow servo"}
    assert groups[order[2]] == {"a", "b", "shoulder servo", "elbow servo"}
    order.append(order[0])
    with pytest.raises(ValueError, match="exactly once"):
        audit.assemblies(screws)


def test_bench_operation_keeps_the_seat_and_servo_but_omits_the_frame(monkeypatch):
    monkeypatch.setattr(audit.layout, "ORIGIN", {"torso_link": np.array([0, 0, 7])})
    monkeypatch.setattr(audit, "_order", lambda: iter([("neck_yaw", "case")]))
    name = "M2 x 5 pan head screw (servo case)"
    screw = hardware.screw(2, 5, [0, 0, 0], [0, 0, -1], pan=True)
    item = hardware.Item(name, screw, into="neck_yaw", link="torso_link", access=box([1] * 3))
    head = audit.shaft(screw, 3, 40)[0]
    fixed = box([3, 3, 1], [0, 0, 16])
    host = Part(
        "torso",
        "torso_link",
        "pa_cf",
        fixed,
        "test",
        hardware={name: 1},
        extra={"hardware": [item]},
    )

    def obstacles(parts, stages):
        yield host.name, host.step, host.solid.translate(audit._origin(host.link))
        yield "neck_yaw servo", 0, box([3, 3, 1], [0, 0, 12])

    monkeypatch.setattr(audit, "_obstacles", obstacles)

    def obstructions(staged):
        (row,) = audit.inspect([host], 40, 3, 2.4, staged=staged)
        return {h.obstacle: h.distance for h in row[-1]}

    host.extra["bench_heads"] = [(head, box([3, 3, 1], [8, 0, 0]))]
    assert obstructions(False) == pytest.approx({"neck_yaw servo": 2.9, "torso": 13.9})
    assert obstructions(True) == pytest.approx({"neck_yaw servo": 2.9})
    # A seat that itself blocks the driver still fails the staged check.
    host.extra["bench_heads"] = [(head, box([3, 3, 1], [0, 0, 9]))]
    assert obstructions(True) == pytest.approx({"neck_yaw servo": 2.9, "torso": 6.9})


def _host(solid):
    motor = layout.SERVOS["left_knee"]
    shape = layout.to_link(servo.place(motor, solid), motor.link)
    return Part("left_test", motor.link, "pa_cf", shape, "test")


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("lips", [True, False])
def test_opposing_tabs_trap_even_the_bare_case(side, lips):
    joint = side + "_knee"
    for capped in (True, False):
        part = _host(servo.sleeve(top=capped, lips=lips)[0])
        if side == "right":
            part = part.mirrored()
        assert case_access.trapped(part, joint) == capped
        result = case_access.drive_sweep(part, joint, follower=True)
        assert result.seated_mm3 == pytest.approx(0, abs=1e-6)
        if capped:
            assert result.extra_mm3 > 100
        else:
            assert result.swept_mm3 < 1e-6


def test_sweep_includes_thin_remote_obstacle_and_seated_overlap_separately():
    fixed = box([1, 1, 1], [0, 0, -10]) + box([2, 3, 0.1], [10, 0, 132.7])
    result = case_access.drive_sweep(_host(fixed), "left_knee")
    assert result.seated_mm3 == pytest.approx(1)
    assert result.swept_mm3 == pytest.approx(1.6)
    assert result.extra_mm3 == pytest.approx(0.6)


def test_sweep_fills_space_between_rear_flange_and_case():
    part = _host(box([1, 1, 0.5], [-7, 0, -29.7]))
    assert case_access.drive_sweep(part, "left_knee").swept_mm3 == 0
    result = case_access.drive_sweep(part, "left_knee", follower=True)
    assert result.seated_mm3 == 0
    assert result.extra_mm3 == pytest.approx(0.5)


def test_key_trial_covers_indexing_sector_and_lateral_translation():
    trial = driver_trials.Key(27, 7, 270)
    turn, slide, screw = driver_trials.key_envelope(trial)
    for angle in (240, 262.5, 300):
        x, y = trial.arm * np.array([np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))])
        for height in (trial.short - 1.65, trial.short + trial.lift):
            assert (turn ^ box([0.1] * 3, [x, y, height])).volume() > 0
    assert (turn ^ box([1] * 3, [0, 30, 27])).is_empty()
    assert (slide ^ box([1] * 3, [0, -75, 12])).volume() > 0
    assert (screw ^ box([1] * 3, [0, -75, 12])).volume() > 0
