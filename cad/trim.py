"""Max V2 details in the two PETG colours already specified for Mini.

Each optional 3MF has one build item, subdivided into registered colour regions.
The ordinary single-colour STL retains the identical outer shape and wall.
"""

import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np
import trimesh

from . import shells
from .drawing import to_link
from .lib import cyl, half

COLOURS = {"petg": "#F0F1F2", "petg_black": "#171B21"}


def split(name, solid):
    """Partition a print in link coordinates (mm), preserving its complete volume."""
    left = name.replace("right_", "left_")
    if name == "torso_cover_front":
        # Leave a white pill through the black surround, even with the power off.
        ink = shells.chest_badge(44, 9) - shells.chest_badge(31, 2.3)
        mask = to_link(ink, "torso_link")
    elif name == "pelvis_cover":
        # The lower white shield continues the hip pods, below the black belt.
        mask = half("z", 1, 35)
    elif name == "head_face_panel":
        # The brow is the only white region of the dark visor.
        mask = shells.visor_brow(clearance=0.01)
    elif left == "left_hip_pod":
        # Centred on the hip pitch axis. Keep an unbroken white rim.
        mask = cyl(23, 28, "y", (0, 30, 0), 80)
    elif left == "left_shoulder_cover":
        # Project the roll bearing onto the front of the shoulder dome.
        at = (34, 25, 0)
        mask = cyl(24, 16, "x", at, 80) - cyl(17, 18, "x", at, 80)
    else:
        return {}
    if name.startswith("right_"):
        mask = mask.mirror([0, 1, 0])
    accent, base = solid.split(mask)
    if name == "head_face_panel":
        accent, base = base, accent
    return {"petg": base, "petg_black": accent}


def _mesh(obj, solid, transform):
    # Collapse collinear hull edges before writing indexed triangles.
    g = solid.simplify(1e-6).to_mesh64()
    vertices = trimesh.transform_points(g.vert_properties[:, :3], transform)
    mesh = trimesh.Trimesh(vertices, g.tri_verts, process=False)
    if (
        not mesh.is_volume
        or not np.isclose(mesh.volume, solid.volume(), rtol=5e-6)
        or np.any(mesh.area_faces <= 0)
    ):
        raise ValueError(f"{obj.get('name')}: invalid colour region")
    node = ET.SubElement(obj, "mesh")
    pts = ET.SubElement(node, "vertices")
    for x, y, z in vertices:
        ET.SubElement(pts, "vertex", x=str(x), y=str(y), z=str(z))
    faces = ET.SubElement(node, "triangles")
    for a, b, c in mesh.faces:
        ET.SubElement(faces, "triangle", v1=str(a), v2=str(b), v3=str(c))


def write(path: Path, solid, transform):
    """Write one two-colour object on the same print bed as the regular STL."""
    regions = split(path.stem, solid)
    if not regions:
        return
    if abs(sum(m.volume() for m in regions.values()) - solid.volume()) > 1e-5:
        raise ValueError(f"{path.name}: colour split changed volume")
    core = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    model = ET.Element("model", unit="millimeter", xmlns=core)
    res = ET.SubElement(model, "resources")
    materials = ET.SubElement(res, "basematerials", id="1")
    for i, (key, region) in enumerate(regions.items()):
        label = "White PETG" if key == "petg" else "Black PETG"
        ET.SubElement(materials, "base", name=label, displaycolor=COLOURS[key])
        obj = ET.SubElement(
            res, "object", id=str(i + 2), type="model", name=label, pid="1", pindex=str(i)
        )
        _mesh(obj, region, transform)
    assembly = ET.SubElement(res, "object", id="4", type="model", name=path.stem)
    group = ET.SubElement(assembly, "components")
    for ref in ("2", "3"):
        ET.SubElement(group, "component", objectid=ref)
    ET.SubElement(ET.SubElement(model, "build"), "item", objectid="4")
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as z:
        z.writestr(
            "[Content_Types].xml",
            """<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>""",
        )
        z.writestr(
            "_rels/.rels",
            """<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
<Relationship Id="r1" Target="/3D/3dmodel.model"
Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>""",
        )
        z.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8", xml_declaration=True))
