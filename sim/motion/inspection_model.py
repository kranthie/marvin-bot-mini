"""Pack link-local Mini visuals for a standalone frame report, via diagnose_tracking.py."""

import base64
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

DESCRIPTION = Path(__file__).resolve().parents[2] / "description"
COVERED_URDF = DESCRIPTION / "urdf" / "marvin_bot_mini_covers.urdf"
# cad.build writes binary STL, with coordinates in metres in each part's link frame.
STL_TRIANGLE = np.dtype([("normal", "<3f4"), ("vertices", "<9f4"), ("attribute", "<u2")])


def _mesh(path):
    # Cluster nearby vertices for the small, real-time comparison views. Use their
    # mean position to keep the curved surfaces and remove collapsed triangles.
    triangles = np.fromfile(path, dtype=STL_TRIANGLE, offset=84)
    points = triangles["vertices"].reshape(-1, 3)
    cell = 0.001 if "cover" in path.stem or path.stem.startswith("head_") else 0.0025
    grid = np.rint(points / cell).astype(np.int16)
    _, index, counts = np.unique(grid, axis=0, return_inverse=True, return_counts=True)
    index = index.ravel()
    vertices = np.column_stack([np.bincount(index, weights=c) / counts for c in points.T])
    a, b, c = index.reshape(-1, 3).T
    keep = (a != b) & (a != c) & (b != c)
    return vertices, index.reshape(-1, 3)[keep]


def _box(size, center):
    x, y, z = np.asarray(size) / 2
    points = np.array(
        [
            [-x, -y, -z],
            [x, -y, -z],
            [x, y, -z],
            [-x, y, -z],
            [-x, -y, z],
            [x, -y, z],
            [x, y, z],
            [-x, y, z],
        ]
    )
    faces = np.array(
        [
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ]
    )
    return points + center, faces


def inspection_model(bodies, urdf=COVERED_URDF):
    """Use the same covered URDF as the gallery. Match by name, independent of body order."""
    links = ET.parse(urdf).findall("link")
    if not all(link.attrib["name"] in bodies for link in links if link.findall("visual")):
        return None  # Other skeletons can still be inspected as pose overlays.
    parts = []
    dimensions = None
    for link in links:
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is not None:
                path = urdf.parent / mesh.attrib["filename"]
                if path.is_file():
                    points, faces = _mesh(path)
                else:
                    # A clean checkout has part dimensions, before its first CAD build.
                    if dimensions is None:
                        dimensions = yaml.safe_load((DESCRIPTION / "cad_model.yaml").read_text())
                    part = dimensions[path.stem]
                    points, faces = _box(np.array(part["size_mm"]) / 1000, part["com"])
            else:
                box = visual.find("geometry/box")
                size = np.fromstring(box.attrib["size"], sep=" ")
                center = np.fromstring(visual.find("origin").attrib["xyz"], sep=" ")
                points, faces = _box(size, center)
            if len(points) > 65536 or np.max(np.abs(points)) > 3.27:
                raise ValueError(f"visual too large for frame viewer on {link.attrib['name']}")
            # Flat 16-bit arrays keep each HTML file usable offline at any location.
            parts.append(
                {
                    "link": bodies.index(link.attrib["name"]),
                    "material": visual.find("material").attrib["name"],
                    "xyz": base64.b64encode(np.rint(points * 10000).astype("<i2")).decode(),
                    "faces": base64.b64encode(faces.astype("<u2")).decode(),
                }
            )
    return {"parts": parts, "approximate": dimensions is not None}
