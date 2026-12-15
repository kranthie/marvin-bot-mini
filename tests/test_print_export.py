"""STLs lose vertex identity, so check geometry after an actual binary round trip."""

import io
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
trimesh = pytest.importorskip("trimesh")
pytest.importorskip("manifold3d")

from cad import export, frame  # noqa: E402


def test_neck_yoke_survives_stl_welding():
    solid = frame.neck_yoke().solid
    g = solid.to_mesh64()
    mesh = export.lay_flat(trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts, process=False))
    raw = export.print_stl(mesh, "neck_yoke", solid.volume())
    loaded = trimesh.load_mesh(io.BytesIO(raw), file_type="stl")
    assert loaded.is_volume
    assert np.all(np.bincount(loaded.edges_unique_inverse) == 2)
    assert np.all(loaded.area_faces > 0)
    assert loaded.volume == pytest.approx(solid.volume(), rel=5e-6)
    np.testing.assert_allclose(loaded.bounds, mesh.bounds, atol=0.001, rtol=0)
    assert loaded.bounds[0, 2] == 0


def test_export_rejects_open_mesh_or_wrong_volume():
    mesh = trimesh.creation.box(export.PAD_MM)
    volume = float(np.prod(export.PAD_MM))
    with pytest.raises(ValueError, match="volume"):
        export.print_stl(mesh, "oversize", volume * 2)
    mesh.update_faces(np.arange(len(mesh.faces) - 1))
    with pytest.raises(ValueError, match="non-manifold"):
        export.print_stl(mesh, "open", volume)
