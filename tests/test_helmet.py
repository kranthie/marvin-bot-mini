"""Check the helmet's glued seats, optical path and clearance at the neck."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
mf = pytest.importorskip("manifold3d")

from cad import check, drawing, frame, layout, shells, wiring  # noqa: E402
from cad.lib import Part, cyl, hull, union  # noqa: E402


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
    sections = (part,)
    start = [-24 * v for v in direction]
    if insert == "head_face_panel":
        # Feed the visor up and forward beneath the roof screw posts. Sweep
        # both sides of the face plane separately so the convex hull doesn't
        # fill the empty space from the raised brow to the lower glue flange.
        start = (-32, 0, -32)
        sections = part.split_by_plane((1, 0, 0), shells.VISOR_FACE_X)
    for section in sections:
        sweep = hull(section, section.translate(start))
        assert (sweep ^ seat).volume() < 0.001
    # A 0.05 mm virtual overtravel measures the projected seating area.
    # A floating panel or an edge-only contact cannot support the glue.
    past = part.translate([0.05 * v for v in direction])
    assert (past ^ seat).volume() / 0.05 > 100  # mm²


def test_brow_is_integral_to_the_visor(helmet):
    panel = helmet["head_face_panel"]
    brow = shells.visor_brow()
    assert len(panel.decompose()) == 1
    assert (brow - panel).volume() < 0.001
    assert len((panel - brow).decompose()) == 1


def test_camera_path(helmet):
    # A 7.8 mm gauge through the nominal 8 mm mount, centred on the
    # camera axis in the head link frame, must also clear the visor.
    gauge = cyl(7.8, 20, "x", (38, 0, 20))
    for name, part in helmet.items():
        assert (gauge ^ part).volume() < 0.001, name


def test_visor_view_cone(helmet):
    # The curved visor flares away from a 100° cone with its vertex at
    # the centre of the camera plate's outer face. This gauges the opening
    # independently of the lens installed on the build.
    cone = mf.Manifold.cylinder(9, 0, 9 * math.tan(math.radians(50)), 64)
    cone = cone.rotate((0, 90, 0)).translate((32, 0, 20))
    for name, part in helmet.items():
        assert (cone ^ part).volume() < 0.001, name


def test_chin_clears_wired_yoke(helmet):
    # The cable guides sit closer to the jaw than the bare yoke at full nod.
    yoke = frame.neck_yoke()
    clips, _ = wiring.features(yoke.name, layout.ORIGIN[yoke.link])
    neck = union(yoke.solid, *clips).translate(
        layout.ORIGIN[yoke.link] - layout.ORIGIN["head_link"]
    )
    lo, hi = layout.RANGES["neck_pitch"]
    for pitch in range(lo, hi + 1):
        chin = helmet["head_cover_face"].rotate((0, pitch, 0))
        assert chin.min_gap(neck, 2) >= 1, pitch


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
