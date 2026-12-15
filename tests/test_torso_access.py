"""Assembly checks for the board carrier, before fitting the switch and the shells."""

import itertools
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip("manifold3d")

from cad import drawing, frame, layout, wiring  # noqa: E402
from cad import electronics as el  # noqa: E402
from cad.lib import span, union  # noqa: E402


@pytest.fixture(scope="module")
def printed():
    # Include the permanent cable clips, even though the cables are still out.
    torso = frame.torso()
    clips, _ = wiring.features(torso.name, layout.ORIGIN[torso.link])
    return union(torso.solid, *clips).translate(drawing.ORIGIN[torso.link])


def test_frame_clears_all_board_screw_axes(printed):
    tools = list(frame.board_tools())
    assert len(tools) == 20
    contact = span(*el.ESTOP[-1])
    for tool in tools:
        assert (printed ^ tool).volume() < 0.001, tool.bounding_box()
        assert (contact ^ tool).volume() < 0.001, tool.bounding_box()


def test_computer_can_enter_from_front(printed):
    x, y, z = frame.COMPUTER
    assert (span((x[0], 65.0), y, z) ^ printed).volume() < 0.05


def test_battery_straps_fit_through_both_lips(printed):
    # The 12.7 × 1.5 mm band must pass through each slot without thinning
    # or stepping sideways. The printed post must also survive the slot cut.
    straps = [it.solid for it in el.torso_items() if it.name.startswith("hook-and-loop strap")]
    assert len(straps) == 2
    x = el.PACK[0][1]
    for strap, (z0, z1) in zip(straps, el.STRAPS_Z, strict=True):
        assert z1 - z0 == pytest.approx(12.7)
        for side in (-1, 1):
            y = tuple(sorted(side * v for v in el.LIP_Y))
            band = span((x, x + 1.5), y, (z0, z1))
            post = span((el.LIP_FRONT - 2.0, el.LIP_FRONT), y, (z0, z1))
            assert (band - strap).volume() < 0.001
            assert band.min_gap(printed, 1.0) >= 0.3 - 1e-6
            assert (post - printed).volume() < 0.001


def test_back_bay_loading_order(printed):
    # First stage the contact block at the top. The two upper boards pass under
    # the pod and lift 11.5 mm, staying 2 mm clear of the standoffs until seated.
    # The lower pair goes straight in. Leave the cables unplugged throughout.
    contact, base = frame.switch_access()
    assert (contact ^ printed).volume() < 0.05
    obstacles = union(printed, span(*el.ESTOP[-1]))
    face = el.MID_FACE - el.STANDOFF
    for y, z in (el.POWER, *(adapter[:2] for adapter in el.ADAPTERS.values())):
        rear = face - el.PCB - (el.RELAY[2] if (y, z) == el.POWER else el.ADAPTER_H)
        if z[1] > frame.ESTOP_Z - frame.POD[1]:
            path = union(
                span((-80, face - 2), y, (z[0] - 11.5, z[1] - 11.5)),
                span((rear - 2, face - 2), y, (z[0] - 11.5, z[1])),
                span((rear - 2, face), y, z),
            )
        else:
            path = span((-80, face), y, z)
        assert (path ^ obstacles).volume() < 0.05, (y, z)
        obstacles += span((rear, face), y, z)
    # The base passes behind all four boards before the switch head is fitted.
    assert (base ^ obstacles).volume() < 0.05


def test_power_components_fit_beside_mounting_screws():
    # Stock bus adapters are single envelope models. On the custom board each
    # component has a placement, so also check those against one another.
    tools = union(*frame.board_tools())
    envelopes = [el.RELAY, el.TERMINALS, *el.FUSES, *el.HEADERS]
    for y, z, h in envelopes:
        for extent, board in zip((y, z), el.POWER, strict=True):
            assert board[0] <= extent[0] < extent[1] <= board[1]
        x = el.power_face((y, z, h))[0]
        assert (span((x, x + h), y, z) ^ tools).volume() < 0.001, (y, z)
    for (y, z, _), (other_y, other_z, _) in itertools.combinations(envelopes, 2):
        assert y[1] < other_y[0] or other_y[1] < y[0] or z[1] < other_z[0] or other_z[1] < z[0]


def test_header_rows_fit_the_perfboard_grid():
    centers = [sum(z) / 2 for _, z, _ in el.HEADERS]
    assert (centers[1] - centers[0]) / 2.54 == pytest.approx(9)
