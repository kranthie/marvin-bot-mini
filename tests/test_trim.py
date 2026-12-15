"""The Max-style detail is a filament choice within the original print envelope."""

import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip("manifold3d")
np = pytest.importorskip("numpy")
trimesh = pytest.importorskip("trimesh")

from cad import frame, shells, trim  # noqa: E402
from cad.drawing import ORIGIN, to_link  # noqa: E402


def test_two_colour_prints_preserve_shape_and_do_not_add_parts(tmp_path):
    head = frame.head_frame()
    covers = shells.head_shells({head.name: head.solid.translate(ORIGIN[head.link])})
    solids = {p.name: p.solid for p in covers}
    # Exercise the same-shaped capsule on a continuous wall, including the white centre.
    solids["torso_cover_front"] = to_link(shells._cowl(0) - shells._cowl(shells.SKIN), "torso_link")
    assert trim.split("head_cover_face", solids["head_cover_face"]) == {}
    for part in ("head_face_panel", "torso_cover_front"):
        solid = solids[part]
        white, black = trim.split(part, solid).values()
        assert (white ^ black).volume() < 1e-6
        assert (solid - (white + black)).volume() < 1e-6
        path = tmp_path / (part + ".3mf")
        trim.write(path, solid, np.eye(4))
        with zipfile.ZipFile(path) as z:
            model = ET.fromstring(z.read("3D/3dmodel.model"))
        assert model.get("unit") == "millimeter"
        assert len(model.findall(".//{*}build/{*}item")) == 1
        assert len(model.findall(".//{*}component")) == 2
        volume = 0
        for mesh in model.findall(".//{*}mesh"):
            vertices = [[float(v.get(i)) for i in "xyz"] for v in mesh.find("{*}vertices")]
            faces = [[int(t.get(i)) for i in ("v1", "v2", "v3")] for t in mesh.find("{*}triangles")]
            m = trimesh.Trimesh(vertices, faces, process=False)
            assert m.is_volume and np.all(m.area_faces > 0)
            volume += m.volume
        assert volume == pytest.approx(solid.volume(), rel=5e-6)
