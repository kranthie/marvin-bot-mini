"""The visor and side inserts need both an insertion path and a surface to glue to."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip("manifold3d")

from cad import check, drawing, frame, shells  # noqa: E402
from cad.lib import Part, cyl, hull  # noqa: E402


@pytest.fixture(scope="module")
def helmet():
    head = frame.head_frame()
    frames = {head.name: head.solid.translate(drawing.ORIGIN[head.link])}
    covers = {p.name: p.solid for p in shells.head_shells(frames)}
    return {**covers, head.name: drawing.to_link(frames[head.name], head.link)}


@pytest.mark.parametrize(
    "insert, shell, direction",
    [
        ("head_face_panel", "head_cover_face", (1, 0, 0)),
        ("head_ear_pod_l", "head_cover_back", (0, -1, 0)),
        ("head_ear_pod_r", "head_cover_back", (0, 1, 0)),
    ],
)
def test_glued_inserts(helmet, insert, shell, direction):
    part, seat = helmet[insert], helmet[shell]
    # The convex envelope includes the windows in each vented insert.
    # Sweep that envelope in from behind the face or outside each side.
    sweep = hull(part, part.translate([-24 * v for v in direction]))
    assert (sweep ^ seat).volume() < 0.001
    # A 0.05 mm virtual overtravel measures the projected seating area.
    # A floating panel or an edge-only contact cannot support the glue.
    past = part.translate([0.05 * v for v in direction])
    assert (past ^ seat).volume() / 0.05 > 100  # mm²


def test_camera_path(helmet):
    # A 7.8 mm gauge through the nominal 8 mm mount, centred on the
    # camera axis in the head link frame, must also clear the visor.
    gauge = cyl(7.8, 20, "x", (38, 0, 20))
    for name, part in helmet.items():
        assert (gauge ^ part).volume() < 0.001, name


def test_same_link_check_catches_a_buried_insert(helmet):
    parts = [
        Part(name, "head_link", "petg", helmet[name], "shells", "cover")
        for name in ("head_cover_back", "head_ear_pod_l")
    ]
    assert not check.own_link(parts)
    parts[1].solid = parts[1].solid.translate([0, -0.05, 0])
    failures = check.own_link(parts)
    assert len(failures) == 1
    assert all(p.name in failures[0] for p in parts)
