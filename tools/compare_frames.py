"""Create the local, self-contained comparison from the two generated URDF and STL sets.
Run python tools/compare_frames.py <original-description> after building the meshes
in both versions. See docs/reframe.md for creating a baseline from the original kit.
Use --style to compare the earlier Reframe shells or --frame to compare the bare
frames of two revisions, including revisions with different cover sets.
Measurements cover the printed torso and thigh. Use cad.check_thigh_clearance for
the installed assembly, the full pitch range or retargeted clips.
"""

import argparse
import base64
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "reframe"
sys.path.insert(0, str(ROOT))
from cad import trim  # noqa: E402
from sim.motion.inspection_model import STL_TRIANGLE, _box  # noqa: E402

LIMIT = 12.0


def vector(el, key="xyz"):
    return np.array([float(x) for x in el.attrib[key].split()])


def encode(a, dtype):
    return base64.b64encode(a.astype(dtype).tobytes()).decode()


def geometry(fn, material, shell):
    # Preserve the shell curves in close-ups, simplify the internal parts for
    # display and use the original meshes separately to check clearances.
    stl = np.fromfile(fn, dtype=STL_TRIANGLE, offset=84)
    v = stl["vertices"].reshape(-1, 3) * 1000
    cell = 0.01 if shell else 0.25 if material in ("petg", "petg_black") else 0.56
    _, inv, count = np.unique(
        np.rint(v / cell).astype("i4"), axis=0, return_inverse=True, return_counts=True
    )
    inv = inv.ravel()
    points = np.column_stack([np.bincount(inv, weights=a) / count for a in v.T])
    a, b, c = inv.reshape(-1, 3).T
    return points, inv.reshape(-1, 3)[(a != b) & (a != c) & (b != c)]


def viewer_part(link, material, shell, points, faces):
    assert len(points) < 65536
    xyz = np.rint(points * 100)  # hundredths of a millimetre, decoded in the viewer
    assert np.abs(xyz).max() < 32768
    return dict(
        link=link,
        material=material,
        shell=shell,
        xyz=encode(xyz, "<i2"),
        faces=encode(faces, "<u2"),
    )


def read_solid(fn):
    m = trimesh.load(fn)
    solid = mf.Manifold(mf.Mesh((m.vertices * 1000).astype("f4"), m.faces.astype("u4")))
    volume = m.volume * 1e9
    assert solid.volume() > 0 and abs(volume - solid.volume()) < abs(volume) * 0.002, (
        fn,
        solid.status(),
    )
    return solid


def read_model(folder, *, two_tone=False):
    print("Reading", folder, flush=True)
    data = yaml.safe_load((folder / "cad_model.yaml").read_text())
    urdf = folder / "urdf" / "marvin_bot_mini_covers.urdf"
    root = ET.parse(urdf)
    links = [x.attrib["name"] for x in root.findall("link")]
    spaces = {"torso_link": [], "left_thigh_link": []}
    parts = []
    for index, link in enumerate(root.findall("link")):
        name = link.attrib["name"]
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            mat = visual.find("material").attrib["name"]
            if mesh is None:
                points, faces = _box(
                    vector(visual.find("geometry/box"), "size") * 1000,
                    vector(visual.find("origin")) * 1000,
                )
                parts.append(viewer_part(index, mat, False, points, faces))
                continue

            fn = urdf.parent / mesh.attrib["filename"]
            shell = data[fn.stem]["process"] == "cover"
            # Measurements always use the full, unsplit STL.
            regions = {}
            if name in spaces or (two_tone and shell):
                solid = read_solid(fn)
                if name in spaces:
                    spaces[name].append((fn.stem, shell, solid))
                if two_tone and shell:
                    regions = trim.split(fn.stem, solid)
            if regions:
                for color, region in regions.items():
                    if not region.is_empty():
                        g = region.to_mesh()
                        points = g.vert_properties[:, :3]
                        parts.append(viewer_part(index, color, shell, points, g.tri_verts))
            else:
                parts.append(viewer_part(index, mat, shell, *geometry(fn, mat, shell)))
    joints = []
    for j in root.findall("joint"):
        assert "rpy" not in j.find("origin").attrib
        joints.append(
            (
                j.attrib["name"],
                j.find("parent").attrib["link"],
                j.find("child").attrib["link"],
                vector(j.find("origin")) * 1000,
                vector(j.find("axis")),
            )
        )
    frames = []
    gaps = []
    intersections = []
    for pitch in range(121):
        T = {"pelvis": np.eye(4)}
        for joint, parent, child, xyz, axis in joints:
            a = (
                pitch
                if joint in ("left_hip_pitch", "left_knee")
                else (10 if "shoulder_roll" in joint else 0)
            )
            M = np.eye(4)
            M[:3, :3] = Rotation.from_rotvec(axis * np.radians(a)).as_matrix()
            M[:3, 3] = xyz
            T[child] = T[parent] @ M
        frames.append([T[n][:3].round(7).ravel().tolist() for n in links])
        if pitch == 0:
            waist = T["torso_link"][:3, 3].round(1).tolist()
        apron = [(n, s, g.transform(T["torso_link"][:3])) for n, s, g in spaces["torso_link"]]
        leg = [
            (n, s, g.transform(T["left_thigh_link"][:3])) for n, s, g in spaces["left_thigh_link"]
        ]
        nearest = [LIMIT, LIMIT]
        shapes = [None, None]
        for _, s, g in leg:
            lo = np.array(g.bounding_box())
            for _, e, h in apron:
                hi = np.array(h.bounding_box())
                if np.any(lo[:3] > hi[3:] + LIMIT) or np.any(lo[3:] + LIMIT < hi[:3]):
                    continue
                overlap = g ^ h
                volume = overlap.volume()
                gap = -volume if volume > 1e-5 else g.min_gap(h, LIMIT)
                for i in [1] if (s or e) else [0, 1]:
                    if gap < nearest[i]:
                        nearest[i] = gap
                        if gap < 0:
                            vertices = np.asarray(overlap.to_mesh().vert_properties)[:, :3]
                            shapes[i] = np.round(vertices, 3).ravel().tolist()
        gaps.append(nearest)
        intersections.append(shapes)

    def mass(file):
        return round(
            sum(float(x.attrib["value"]) for x in ET.parse(file).findall("link/inertial/mass"))
            * 1000,
            3,
        )

    print(
        "120 degrees",
        gaps[-1],
        "first overlap",
        next((i for i, (_, g) in enumerate(gaps) if g < 0), None),
        flush=True,
    )
    return dict(
        parts=parts,
        frames=frames,
        links=links,
        gaps=gaps,
        intersections=intersections,
        waist=waist,
        width=data["left_foot_sole"]["size_mm"][1],
        grams={
            key: round(1000 * sum(p["mass"] for p in data.values() if p["material"] == key))
            for key in ("pa_cf", "petg_black")
        },
        mass=[mass(urdf.with_name("marvin_bot_mini.urdf")), mass(urdf)],
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("baseline", type=Path, help="earlier description folder with meshes and URDFs")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument(
        "--frame",
        action="store_true",
        help="compare the previous and current black frame revisions in frame.html",
    )
    mode.add_argument(
        "--style",
        action="store_true",
        help="compare the earlier Reframe shells with the current design in style.html",
    )
    args = ap.parse_args()
    for folder in (args.baseline, ROOT / "description"):
        if not (folder / "meshes" / "pelvis.stl").is_file():
            ap.error(f"Missing meshes in {folder}. Run python -m cad.build in that revision.")
    models = [
        read_model(args.baseline, two_tone=args.frame),
        read_model(ROOT / "description", two_tone=True),
    ]
    # Use the same offline software rasterizer as the skill inspection reports.
    render = (ROOT / "sim/motion/inspection_model.js").read_text()
    raster = render[render.index("  function paint(") : render.index("  function draw(")]
    data = json.dumps(models, separators=(",", ":"), allow_nan=False).replace("<", r"\u003c")
    html = (
        Path(__file__)
        .with_suffix(".html")
        .read_text()
        .replace("/*RASTER*/", raster)
        .replace("/*STYLE*/", json.dumps(args.style))
        .replace("/*FRAME*/", json.dumps(args.frame))
        .replace("/*DATA*/", data)
    )
    OUT.mkdir(parents=True, exist_ok=True)
    output = OUT / ("frame.html" if args.frame else "style.html" if args.style else "compare.html")
    output.write_text(html)
    print("Wrote", output)


if __name__ == "__main__":
    main()
