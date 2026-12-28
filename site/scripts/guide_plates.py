"""Build geometry-only 3MF plates for the assembly guide's unpowered fit trials.

Run `python site/scripts/guide_plates.py` with the project's CAD dependencies.
Use the checked fit-kit STLs, including their print orientation and mm units.
No standard frame prints, slicer profiles or machine instructions are included.
"""

import json
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cad.build import DENSITY, PRINT_MM  # noqa: E402

OUT = ROOT / "site/public/guide/plates"

# Each row gives the fit-kit part, its slicer label and the XY centre in mm.
# Preserve the original knee layouts. The +/- signs follow servo-local Y.
PLATES = {
    "01-fit-only-thigh-and-rails.3mf": [
        ("left_thigh", "Thigh", 85, 110),
        ("left_knee_plus", "Forward rail (+Y)", 151, 99),
        ("left_knee_minus", "Rear rail (-Y)", 151, 121),
    ],
    "02-fit-only-shin-and-side-plate.3mf": [
        ("left_shin", "Open shin", 110, 139),
        ("left_ankle_pitch_cheek", "Long side plate", 110, 75),
    ],
    "03-fit-only-torso-rails-and-seats.3mf": [
        ("torso", "Open torso", 110, 117),
        ("left_shoulder_pitch_minus", "Left shoulder front rail (-Y)", 30, 110),
        ("left_shoulder_pitch_plus", "Left shoulder rear rail (+Y)", 30, 136),
        ("right_shoulder_pitch_minus", "Right shoulder front rail (-Y)", 190, 110),
        ("right_shoulder_pitch_plus", "Right shoulder rear rail (+Y)", 190, 136),
        ("seat_left_shoulder_pitch_minus", "Left shoulder front seat (-Y)", 30, 54),
        ("seat_left_shoulder_pitch_plus", "Left shoulder rear seat (+Y)", 30, 78),
        ("seat_right_shoulder_pitch_minus", "Right shoulder front seat (-Y)", 190, 54),
        ("seat_right_shoulder_pitch_plus", "Right shoulder rear seat (+Y)", 190, 78),
        ("seat_neck_yaw_minus", "Neck left seat (-Y)", 95, 25),
        ("seat_neck_yaw_plus", "Neck right seat (+Y)", 125, 25),
    ],
}

TYPES = """<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>"""
RELS = """<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
<Relationship Id="r1" Target="/3D/3dmodel.model"
Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>"""


def _check_placement(name, bounds, placed):
    """Reject geometry drift off the bed or into another part's bounding box."""
    lo, hi = bounds
    if abs(lo[2]) > 1e-5 or hi[2] > PRINT_MM[2]:
        raise ValueError(f"{name}: not seated or too tall")
    if np.any(lo[:2] < 8) or np.any(hi[:2] > np.array(PRINT_MM[:2]) - 8):
        raise ValueError(f"{name}: insufficient bed margin")
    for other, (start, end) in placed.items():
        if np.maximum(lo - end, start - hi)[:2].max() < 8:
            raise ValueError(f"{name}: less than 8 mm of spacing from {other}")
    placed[name] = bounds


def _plate(path, rows, stls):
    model = ET.Element(
        "model",
        xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
        unit="millimeter",
        **{"xml:lang": "en-US"},
    )
    ET.SubElement(model, "metadata", name="Title").text = path.stem
    ET.SubElement(model, "metadata", name="Description").text = (
        "Marvin Bot Mini. Unpowered, unloaded fit trial only. "
        "Black PAHT-CF at 100% scale. Source: https://github.com/kranthie/marvin-bot-mini"
    )
    ET.SubElement(model, "metadata", name="Designer").text = "The Marvin Bot contributors"
    ET.SubElement(model, "metadata", name="LicenseTerms").text = "CERN-OHL-S-2.0"
    resources = ET.SubElement(model, "resources")
    items = ET.SubElement(model, "build")
    placed = {}
    volume = 0
    for i, (name, label, x, y) in enumerate(rows, 1):
        part = f"fit_only_{name}"
        mesh = trimesh.load_mesh(stls / f"{part}.stl")
        _check_placement(name, mesh.bounds + [x, y, 0], placed)
        volume += mesh.volume
        obj = ET.SubElement(
            resources,
            "object",
            id=str(i),
            type="model",
            name=f"Fit only - {label}",
            partnumber=part,
        )
        body = ET.SubElement(obj, "mesh")
        vertices = ET.SubElement(body, "vertices")
        for vx, vy, vz in mesh.vertices:
            ET.SubElement(vertices, "vertex", x=str(vx), y=str(vy), z=str(vz))
        triangles = ET.SubElement(body, "triangles")
        for a, b, c in mesh.faces:
            ET.SubElement(triangles, "triangle", v1=str(a), v2=str(b), v3=str(c))
        # Keep the printed mesh unchanged and give each piece a separate build item.
        ET.SubElement(items, "item", objectid=str(i), transform=f"1 0 0 0 1 0 0 0 1 {x} {y} 0")
    xml = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    with ZipFile(path, "w") as archive:
        # Fixed ZIP timestamps keep repeated builds byte-identical.
        archive.writestr(ZipInfo("[Content_Types].xml"), TYPES, ZIP_DEFLATED)
        archive.writestr(ZipInfo("_rels/.rels"), RELS, ZIP_DEFLATED)
        archive.writestr(ZipInfo("3D/3dmodel.model"), xml, ZIP_DEFLATED)
    return round(float(volume) * DENSITY["pa_cf"] / 1e6, 1)


def _package(stls: Path, out: Path):
    report = (stls / "fit_only.json").read_bytes()
    hosts = json.loads(report)
    if set(hosts) != {rows[0][0] for rows in PLATES.values()}:
        raise ValueError("The fit-kit hosts do not match the guide")
    out.mkdir(parents=True, exist_ok=True)
    plates = []
    for number, (file, rows) in enumerate(PLATES.items(), 1):
        host = hosts[rows[0][0]]
        parts = [row[0] for row in rows]
        if host["material"] != "pa_cf" or sorted(parts) != sorted(host["parts"]):
            raise ValueError(f"{file}: update layout for changed trial parts")
        solid_g = _plate(out / file, rows, stls)
        labels = {name: label for name, label, _, _ in rows}
        plates.append(dict(id=number, file=file, parts=parts, labels=labels, solid_g=solid_g))
    (out / "fit_only.json").write_bytes(report)
    (out / "manifest.json").write_text(json.dumps(plates, indent=2) + "\n")
    return plates


def build(out: Path = OUT):
    """Publish only a complete set from one successful CAD fit-kit run."""
    with TemporaryDirectory() as folder:
        stls = Path(folder) / "fit"
        # The ordinary CLI checks case sweeps, knee removal, torso driver
        # access, single-body connectivity and STL fidelity against the CAD.
        subprocess.run(
            [
                sys.executable,
                "-m",
                "cad.fit_kit",
                "--host",
                "left_thigh",
                "left_shin",
                "torso",
                "--out",
                str(stls),
            ],
            cwd=ROOT,
            check=True,
        )
        return _package(stls, out)


if __name__ == "__main__":
    for plate in build():
        print(f"{plate['file']} · {len(plate['parts'])} pieces · {plate['solid_g']} g solid")
