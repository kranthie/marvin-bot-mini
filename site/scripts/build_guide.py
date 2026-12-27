"""Export inspectable assembly meshes from the same solids as the fit trials.

Run with the project's CAD dependencies. Parts are seated in the CAD zero
pose. Only positions are converted to metres for the shared three.js renderer.
All exploded offsets remain in millimetres to match the bench drawings.
"""

import json
import sys
from pathlib import Path

import numpy as np
import yaml
from build_model import encode_mesh_data, wiring_routes

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import guide_fit  # noqa: E402
import guide_frame  # noqa: E402

from cad.build import all_parts  # noqa: E402
from cad.tool_access_audit import _origin  # noqa: E402

OUT = ROOT / "site/public/guide/model/assembly.js"


def guide_routes():
    """Put the model viewer’s link-local waypoints into the fixed frame at zero pose."""
    cad = yaml.safe_load((ROOT / "description/cad_model.yaml").read_text())
    routes = wiring_routes(cad)
    for route in routes:
        route["points"] = [
            (np.array(p["xyz"]) + _origin(p["link"]) / 1000).round(6).tolist()
            for p in route["points"]
        ]
    return routes


def build(out: Path = OUT):
    data = bytearray()
    meshes = []
    buffers = {}

    def pack(array):
        raw = array.tobytes()
        if raw not in buffers:
            data.extend(b"\0" * (-len(data) % 4))
            buffers[raw] = len(data)
            data.extend(raw)
        return buffers[raw]

    def add(group, label, kind, solid, offset, stage=0):
        mesh = solid.to_mesh64()
        vertices = np.asarray(mesh.vert_properties)[:, :3]
        faces = np.asarray(mesh.tri_verts)
        lo = vertices.min(0)
        span = vertices.max(0) - lo
        if not np.all(span > 0) or not len(faces):
            raise ValueError(f"Empty part in assembly guide: {label}")
        q = np.rint((vertices - lo) / span * 65535).astype("<u2")
        idx = faces.astype("<u2" if len(vertices) < 65536 else "<u4")
        meshes.append(
            dict(
                group=group,
                label=label,
                role=kind,
                stage=int(stage),
                offset=np.asarray(offset, dtype=float).round(6).tolist(),
                kind="mesh",
                lo=(lo / 1000).round(9).tolist(),
                span=(span / 1000).round(9).tolist(),
                v=[pack(q), len(q)],
                i=[pack(idx), idx.size, idx.itemsize],
            )
        )

    parts = all_parts()
    guide_fit.collect(parts, add)
    guide_frame.collect(parts, add)
    payload = dict(
        parts=meshes, routes=guide_routes(), encoding="delta16-zlib", bin=encode_mesh_data(data)
    )
    out.parent.mkdir(exist_ok=True, parents=True)
    body = json.dumps(payload, allow_nan=False, separators=(",", ":"))
    out.write_text(f"/* Marvin Bot Mini CAD (CERN-OHL-S-2.0) */\nwindow.MARVIN_ASSEMBLY={body};\n")
    print(f"{len(meshes)} parts, {out.stat().st_size / 1e6:.2f} MB -> {out}")


if __name__ == "__main__":
    build()
