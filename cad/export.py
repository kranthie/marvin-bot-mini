"""Export Reframe parts without modifying the purchase workbook or the original prints.

Writes slicer-ready STLs in mm to outputs/reframe/stl/ and a workbook copy with the
revised Made parts sheet to outputs/reframe/reframe.xlsx. The grippers take four copies
of finger_pad.stl. Each part is laid on its largest supporting face that fits the bed.
The tracked description/print_changes.csv records print changes and retired covers.

Adapted from Marvin Bot's cad/export.py (every part here is printed, so no DXF).

Usage:
  python -m cad.export           # STLs and the workbook sheet
  python -m cad.export --check   # exit 1 if part identities or the print comparison are stale (CI)

Needs: pip install -e ".[cad]"
"""

import argparse
import csv
import io
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import trimesh
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from bom.book import (  # noqa: E402
    BOOK,
    generated_stale,
    merge_generated,
    normalised_bytes,
    read_book,
)

from . import frame, trim  # noqa: E402
from .build import MODEL, PRINT_MM, parts  # noqa: E402

OUTPUT = ROOT / "outputs" / "reframe"
STL_DIR = OUTPUT / "stl"
CHANGES = MODEL.with_name("print_changes.csv")
RETIRED_COVERS = ("pelvis_cover", "left_hip_pod", "right_hip_pod")
MATERIALS = {
    "pa_cf": ("PA6-CF or PAHT-CF", "nylon-carbon, printed dry; the load-carrying leg parts"),
    "petg": ("PETG", ""),
    "petg_black": ("PETG, black", "palms and jaws, abdomen, the head's trim"),
    "tpu": ("TPU 95A", "printed flexible"),
}
# Only these originally white PETG parts move to another spool already in the kit.
FRAME_STOCK = {
    "torso": "pa_cf",
    "left_shoulder_yoke": "pa_cf",
    "right_shoulder_yoke": "pa_cf",
    "left_shoulder_bracket": "petg_black",
    "right_shoulder_bracket": "petg_black",
    "left_upper_arm": "petg_black",
    "right_upper_arm": "petg_black",
    "left_forearm": "petg_black",
    "right_forearm": "petg_black",
    "head_frame": "petg_black",
    "neck_yoke": "petg_black",
}
FRAME_NOTES = {"pa_cf": "Black nylon-carbon, printed dry", "petg_black": "Black PETG frame"}
# Purchase line and grams per spool. The quantities come from the workbook.
SPOOLS = {
    "pa_cf": ("filament-pa-cf", 1000),
    "petg": ("filament-petg", 1000),
    "petg_black": ("filament-petg-black", 500),
    "tpu": ("filament-tpu", 500),
}


# The pads glued to the jaws' gripping faces (cad/frame.py palm, jaw), the four alike: the faces
# stand 2 mm apart closed, so two 1 mm pads meet. Sized to the narrower moving jaw's face, near
# the tips: 12 mm across and 14 mm along them.
PAD_MM = frame.PAD_MM
PAD_QTY = 4


def bed_transform(mesh: trimesh.Trimesh, tries: int = 24) -> np.ndarray:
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
    best[:3, 3] = [-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]]
    return best


def lay_flat(mesh: trimesh.Trimesh, tries: int = 24) -> trimesh.Trimesh:
    return mesh.copy().apply_transform(bed_transform(mesh, tries))


def print_stl(mesh: trimesh.Trimesh, name: str, volume: float) -> bytes:
    """Encode a bed-oriented mesh (mm), checking the actual STL after vertex welding."""
    # STL stores float32 coordinates without vertex indices. A rounding collision can
    # weld separate edges or flatten a triangle even when the indexed CAD mesh is closed.
    v = mesh.vertices.copy()
    rounded = v.astype(np.float32).astype(np.float64)
    # Match trimesh's eight-decimal weld when reading the file back.
    _, inv, counts = np.unique(rounded.round(8), axis=0, return_inverse=True, return_counts=True)
    affected = counts[inv.ravel()] > 1
    quantized = trimesh.Trimesh(rounded, mesh.faces, process=False)
    affected[mesh.faces[quantized.area_faces < 1e-10]] = True
    if affected.any():
        # Move only these vertices 0.1 micron towards their own ring of neighbours.
        # Unit edge vectors keep a long edge from dominating the displacement.
        start, end = mesh.edges.T
        direction = np.zeros_like(v)
        np.add.at(direction, start, trimesh.util.unitize(v[end] - v[start]))
        v[affected] += 0.0001 * trimesh.util.unitize(direction[affected])
        v[:, 2] -= v[:, 2].min()
    raw = trimesh.Trimesh(v, mesh.faces, process=False).export(file_type="stl")
    check = trimesh.load_mesh(io.BytesIO(raw), file_type="stl")
    if not check.is_volume or np.any(check.area_faces == 0):
        raise ValueError(f"{name}: non-manifold or degenerate STL")
    if not np.isclose(check.volume, volume, rtol=5e-6, atol=0):
        raise ValueError(f"{name}: STL volume differs from CAD by more than 5 ppm")
    if not np.allclose(check.bounds, mesh.bounds, rtol=0, atol=0.001):
        raise ValueError(f"{name}: STL bounds changed by more than 0.001 mm")
    return raw


def part_rows() -> list[dict]:
    """The Made parts sheet's generated columns, one row per part (left and right separate)."""
    model = yaml.safe_load(MODEL.read_text())
    rows = []
    for name, p in model.items():
        material, notes = MATERIALS[p["material"]]
        if name in FRAME_STOCK:
            notes = FRAME_NOTES[FRAME_STOCK[name]]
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


def print_changes(data, rows):
    """Allow only the three retired covers and reviewed filament assignments."""
    original = {p["part"]: p for p in data["parts"]}
    if not set(RETIRED_COVERS) <= original.keys():
        raise ValueError("original cover list is missing from the purchase workbook")
    # Compare all retained rows against the original kit, including process and quantity.
    retained = [p for p in data["parts"] if p["part"] not in RETIRED_COVERS]
    same_spec = []
    used = Counter()
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    fields = ("mass_g", "size_mm", "material")
    writer.writerow(
        [
            "part",
            "original_g",
            "reframe_g",
            "original_mm",
            "reframe_mm",
            "original_material",
            "reframe_material",
            "reframe_notes",
            "reframe_qty",
        ]
    )
    for part in rows:
        name = part["part"]
        if name in RETIRED_COVERS:
            raise ValueError(f"retired cover still present in CAD: {name}")
        if name not in original:
            raise ValueError(f"additional part: {name}")
        old = original[name]
        check = dict(part, mass_g=old["mass_g"], size_mm=old["size_mm"])
        if name in FRAME_STOCK:
            stock = FRAME_STOCK[name]
            if (
                old["material"] != MATERIALS["petg"][0]
                or part["material"] != MATERIALS[stock][0]
                or part["notes"] != FRAME_NOTES[stock]
            ):
                raise ValueError(f"{name}: expected white PETG to {MATERIALS[stock][0]}")
            check.update(material=old["material"], notes=old["notes"])
        elif old["material"] == MATERIALS["petg_black"][0]:
            # The original black PETG note still lists the retired hip girdle.
            if part["notes"] != MATERIALS["petg_black"][1]:
                raise ValueError(f"{name}: unexpected black PETG notes")
            check["notes"] = old["notes"]
        same_spec.append(check)
        used[part["material"]] += part["mass_g"] * part["qty"]
        if any(old[f] != part[f] for f in fields) or old["notes"] != part["notes"]:
            writer.writerow(
                [name, *(p[f] for f in fields for p in (old, part)), part["notes"], part["qty"]]
            )
    for name in RETIRED_COVERS:
        old = original[name]
        writer.writerow(
            [name, old["mass_g"], 0, old["size_mm"], "", old["material"], "", "Omitted cover", 0]
        )
    if generated_stale(dict(data, parts=retained), same_spec):
        raise ValueError("part list, quantities, materials or processes changed from the BOM")
    # Single-colour printed parts only. Supports, purge and failed prints use the remainder.
    qty = {line["id"]: line["qty"] for line in data["lines"]}
    for stock, (line_id, grams) in SPOOLS.items():
        label = MATERIALS[stock][0]
        needed = round(used[label], 1)
        available = grams * qty.get(line_id, 0)
        if needed > available:
            raise ValueError(f"{label}: prints need {needed} g, BOM provides {available} g")
    return out.getvalue()


def archive_retired(output: Path) -> None:
    """Move only previously exported hip and pelvis covers out of the slicer folders."""
    retired = output / "retired"
    for folder, ext in (("stl", ".stl"), ("two-colour", ".3mf")):
        for name in RETIRED_COVERS:
            path = output / folder / (name + ext)
            if not path.is_file():
                continue
            retired.mkdir(exist_ok=True)
            target = retired / path.name
            version = 1
            while target.exists():
                target = retired / f"{name}-{version}{ext}"
                version += 1
            path.rename(target)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="check print changes against the BOM")
    args = ap.parse_args()
    rows = part_rows()
    data = read_book()
    changes = print_changes(data, rows)
    if args.check:
        if not CHANGES.exists() or CHANGES.read_text() != changes:
            print("description/print_changes.csv out of date: run python -m cad.export")
            return 1
        print("Print quantities, filament budgets and recorded changes match")
        return 0
    print(
        "HOLD full print run: 21 standard sleeves trap the modeled servo case. "
        "See docs/fit-kit.md for the separate unpowered knee trial.",
        file=sys.stderr,
    )
    CHANGES.write_text(changes)
    STL_DIR.mkdir(parents=True, exist_ok=True)
    two_colour = OUTPUT / "two-colour"
    two_colour.mkdir(exist_ok=True)
    for name, solid, *_ in parts():
        g = solid.to_mesh64()  # keep CAD precision in mm through bed alignment
        mesh = trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts, process=False)
        transform = bed_transform(mesh)
        raw = print_stl(mesh.apply_transform(transform), name, solid.volume())
        trim.write(two_colour / f"{name}.3mf", solid, transform)
        (STL_DIR / f"{name}.stl").write_bytes(raw)
    pad = trimesh.creation.box(PAD_MM)
    pad.apply_translation([0, 0, PAD_MM[2] / 2])
    (STL_DIR / "finger_pad.stl").write_bytes(print_stl(pad, "finger_pad", np.prod(PAD_MM)))
    archive_retired(OUTPUT)
    raw, _, _ = normalised_bytes(BOOK, merge_generated(data, rows))
    (OUTPUT / "reframe.xlsx").write_bytes(raw)
    print(f"wrote {len(rows)} STLs and a workbook copy under {OUTPUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
