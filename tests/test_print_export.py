"""STLs lose vertex identity, so check geometry after an actual binary round trip."""

import csv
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


def test_omitted_covers_leave_purchase_and_progress_intact(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(export.ROOT / "tools" / "bom"))
    import checklist  # noqa: PLC0415

    data = export.read_book()
    retired = {"pelvis_cover", "left_hip_pod", "right_hip_pod"}
    rows = export.part_rows()
    assert not retired.intersection(r["part"] for r in rows)
    changes = export.print_changes(data, rows)
    omitted = {r["part"] for r in csv.DictReader(io.StringIO(changes)) if r["reframe_qty"] == "0"}
    assert omitted == retired
    with pytest.raises(ValueError, match="retired cover"):
        export.print_changes(data, [*rows, {"part": "pelvis_cover"}])

    # Read the generated delta and an old local state without touching the checkout.
    monkeypatch.setattr(checklist, "BOOK", tmp_path / "bom" / "bom.xlsx")
    monkeypatch.setattr(checklist, "STATE", tmp_path / "progress.json")
    (tmp_path / "description").mkdir()
    (tmp_path / "description" / "print_changes.csv").write_text(changes)
    saved = {f"make/{name}/reframe": {"inHand": True} for name in retired}
    checklist.save(saved)
    keys = {r["key"] for r in checklist.catalog()}
    assert keys.isdisjoint(saved)
    assert {k for k in keys if k.startswith("make/")} == {f"make/{r['part']}/reframe" for r in rows}
    checklist.save({"make/pelvis/reframe": {"ordered": True}})
    assert all(checklist.read_state()[key]["inHand"] for key in saved)


def test_archive_only_retired_slicer_files(tmp_path):
    retired = tmp_path / "retired"
    retired.mkdir()
    (retired / "pelvis_cover.stl").write_bytes(b"earlier")
    for folder, ext in (("stl", ".stl"), ("two-colour", ".3mf")):
        directory = tmp_path / folder
        directory.mkdir()
        for name in (*export.RETIRED_COVERS, "pelvis", "personal"):
            (directory / (name + ext)).write_bytes(b"print")
    export.archive_retired(tmp_path)
    export.archive_retired(tmp_path)
    for folder in ("stl", "two-colour"):
        assert {p.stem for p in (tmp_path / folder).iterdir()} == {"pelvis", "personal"}
    assert (retired / "pelvis_cover.stl").read_bytes() == b"earlier"
    assert sorted(p.read_bytes() for p in retired.iterdir()) == [b"earlier"] + [b"print"] * 6
