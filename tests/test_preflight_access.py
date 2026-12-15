"""Driver access includes both ends of every mirrored axis and the assembly step."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
pytest.importorskip("manifold3d")
pytest.importorskip("trimesh")

from cad import hardware  # noqa: E402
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
