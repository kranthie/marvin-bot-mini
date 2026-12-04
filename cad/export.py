"""Export the code-CAD parts for making them, and their list into the BOM workbook.

Writes:
  outputs/stl/<part>.stl            each printed part in millimetres, as built by cad/frame.py
                                    and cad/shells.py (the right side mirrored), for a slicer:
                                    laid on the face it stands on best (the most of it on the
                                    bed) that fits the printer, centred on the bed; STLs of
                                    parts no longer made are removed
  outputs/stl/finger_pad.stl        the grippers' pads (4, TPU, glued to the jaws' faces)
  bom/bom.xlsx "Made parts (CAD)"   one row per part: quantity, process, material, mass and size,
                                    from description/cad_model.yaml (python -m cad.build); the
                                    Status and Build notes columns are the builder's and are kept

Adapted from Marvin Bot's cad/export.py (every part here is printed, so no DXF).

Usage:
  python -m cad.export           # STLs and the workbook sheet
  python -m cad.export --check   # exit 1 if the workbook sheet is out of date (CI)

Needs: pip install -e ".[cad]"
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import trimesh
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from bom.book import (  # noqa: E402
    PARTS,
    generated_stale,
    merge_generated,
    read_book,
    save,
)

from .build import MODEL, PRINT_MM, mesh_of, parts  # noqa: E402

STL_DIR = ROOT / "outputs" / "stl"
MATERIALS = {
    "pa_cf": ("PA6-CF or PAHT-CF", "nylon-carbon, printed dry; the load-carrying leg parts"),
    "petg": ("PETG", ""),
    "petg_black": ("PETG, black", "palms and jaws, hip girdle, abdomen, the head's trim"),
    "tpu": ("TPU 95A", "printed flexible"),
}


# The pads glued to the jaws' gripping faces (cad/frame.py palm, jaw), the four alike: the faces
# stand 2 mm apart closed, so two 1 mm pads meet. Sized to the narrower moving jaw's face, near
# the tips: 12 mm across (the faces taper from 16 to 12) and 14 mm along them.
PAD_MM = (12.0, 14.0, 1.0)
PAD_QTY = 4


def lay_flat(mesh: trimesh.Trimesh, tries: int = 24) -> trimesh.Trimesh:
    """The mesh (mm) turned to stand on the face of its convex hull that puts the most of its
    own surface on the bed and fits the printer, on the bed (z = 0) and centred on it. A plate
    lies flat and a sleeve stands on a side wall."""
    hull = mesh.convex_hull
    best, best_area = None, -1.0
    for i in np.argsort(hull.facets_area)[::-1][:tries]:
        T = np.eye(4)
        T[:3, :3] = trimesh.geometry.align_vectors(hull.facets_normal[i], [0, 0, -1])[:3, :3]
        v = trimesh.transform_points(mesh.vertices, T)
        if np.any(np.ptp(v, axis=0) > np.array(PRINT_MM)):
            continue
        z0 = v[:, 2].min()
        on_bed = np.all(np.abs(v[mesh.faces][:, :, 2] - z0) < 0.05, axis=1)
        area = float(mesh.area_faces[on_bed].sum())
        if area > best_area:
            best, best_area = T, area
    if best is None:  # nothing fits standing on a hull face: as drawn (cad.build checks the fit)
        best = np.eye(4)
    out = mesh.copy().apply_transform(best)
    lo, hi = out.bounds
    out.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    return out


def part_rows() -> list[dict]:
    """The Made parts sheet's generated columns, one row per part (left and right separate)."""
    model = yaml.safe_load(MODEL.read_text())
    rows = []
    for name, p in model.items():
        material, notes = MATERIALS[p["material"]]
        rows.append(
            dict(
                part=name,
                qty=1,
                process=p["process"],
                material=material,
                form="FDM",
                stock_mm=None,
                mass_g=round(p["mass"] * 1000, 1),
                size_mm=" x ".join(f"{v:.0f}" for v in p["size_mm"]),
                notes=notes or None,
            )
        )
    rows.append(
        dict(
            part="finger_pad",
            qty=PAD_QTY,
            process="print",
            material=MATERIALS["tpu"][0],
            form="FDM",
            stock_mm=None,
            mass_g=round(np.prod(PAD_MM) * 1.21e-3, 1),  # TPU 95A, 1.21 g/cm3
            size_mm=" x ".join(f"{v:.0f}" for v in PAD_MM),
            notes="glued to the jaws' gripping faces, near the tips",
        )
    )
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="fail if the workbook is out of date")
    args = ap.parse_args()
    rows = part_rows()
    data = read_book()
    if args.check:
        stale = generated_stale(data, rows)
        if stale:
            print(f"bom/bom.xlsx: {', '.join(stale)} out of date: run python -m cad.export")
            return 1
        print(f"bom/bom.xlsx: {PARTS} up to date")
        return 0
    STL_DIR.mkdir(parents=True, exist_ok=True)
    made = set()
    for name, solid, *_ in parts():
        mesh = mesh_of(solid)
        mesh.apply_scale(1000.0)  # back to millimetres for a slicer
        lay_flat(mesh).export(STL_DIR / f"{name}.stl")
        made.add(name)
    pad = trimesh.creation.box(PAD_MM)
    pad.apply_translation([0, 0, PAD_MM[2] / 2])
    pad.export(STL_DIR / "finger_pad.stl")
    made.add("finger_pad")
    for old in sorted(STL_DIR.glob("*.stl")):
        if old.stem not in made:  # a part renamed or dropped: don't leave it to be printed
            old.unlink()
            print(f"removed {old.relative_to(ROOT)}")
    changed = save(merge_generated(data, rows))
    print(f"wrote {len(rows)} STLs to {STL_DIR.relative_to(ROOT)}")
    print(f"bom/bom.xlsx {'updated' if changed else 'unchanged'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
