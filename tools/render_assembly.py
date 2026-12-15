"""Render the build order (docs/assembly.md) from the code-CAD: one picture per step, on one sheet.

Each picture shows the robot as built up to that step at its zero pose: the step's own parts in
orange, the earlier steps' in light grey, the servos dark and the screws and inserts it fits in
steel blue (cad/hardware.py draws them where the parts' holes are). The camera
frames the step's parts. Writes outputs/renders/assembly_steps.png by default.

Usage:
  MUJOCO_GL=egl python tools/render_assembly.py

Needs: pip install -e ".[cad,sim]" pillow; MUJOCO_GL=egl without a display.
"""

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cad import servo as sv  # noqa: E402
from cad.build import all_parts  # noqa: E402
from cad.layout import ORIGIN, SERVOS  # noqa: E402

DEFAULT_OUT = ROOT / "outputs" / "renders"
W = H = 300
COLS = 3
NEW = [0.93, 0.55, 0.16, 1]
OLD = [0.86, 0.86, 0.84, 1]
SERVO = [0.18, 0.18, 0.2, 1]
STEEL = [0.35, 0.5, 0.75, 1]
TITLES = {
    1: "pelvis, waist and hip roll servos",
    2: "hip roll brackets",
    3: "hip pitch brackets",
    4: "thighs",
    5: "shins",
    6: "ankle brackets",
    7: "feet and soles",
    8: "torso frame",
    9: "shoulder brackets",
    10: "shoulder yokes",
    11: "upper arms",
    12: "forearms",
    13: "palms and jaws",
    14: "neck yoke",
    15: "head frame",
    16: "limb shells",
    17: "torso shells",
    18: "head shells",
}


def world_mesh(solid, link: str) -> trimesh.Trimesh:
    """A solid in its link's frame (mm), in the world at the zero pose (m)."""
    if link.startswith("right_"):  # the left link's origin, mirrored
        o = ORIGIN[link.replace("right_", "left_", 1)] * np.array([1, -1, 1])
    else:
        o = ORIGIN[link]
    g = solid.translate(list(o)).to_mesh()
    v = np.asarray(g.vert_properties)[:, :3] / 1000.0
    return trimesh.Trimesh(v, np.asarray(g.tri_verts), process=False)


def servo_cases():
    """Yield each servo and its case mesh in world-space metres at the CAD zero pose."""
    for s in SERVOS.values():
        g = sv.body(s).to_mesh()
        v = np.asarray(g.vert_properties)[:, :3] / 1000.0
        m = trimesh.Trimesh(v, np.asarray(g.tri_verts), process=False)
        yield s, m
        if s.name.startswith("left_"):
            r = m.copy()
            r.vertices[:, 1] *= -1
            r.invert()
            yield s, r


def scene() -> tuple[list, list, list]:
    parts = all_parts()
    pieces = [(p.step, world_mesh(p.solid, p.link)) for p in parts]
    hw = [
        (p.step, world_mesh(it.solid, it.link)) for p in parts for it in p.extra.get("hardware", [])
    ]
    step = {p.link: p.step for p in parts if p.process != "cover" and p.material != "tpu"}
    return pieces, [(step[s.link], mesh) for s, mesh in servo_cases()], hw


def render(pieces, cases, hw, k: int) -> np.ndarray:
    spec = mujoco.MjSpec()
    spec.visual.headlight.ambient = [0.45, 0.45, 0.45]
    spec.visual.headlight.diffuse = [0.6, 0.6, 0.6]
    spec.add_texture(
        name="sky",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
        rgb1=[0.91, 0.93, 0.94],
        rgb2=[0.91, 0.93, 0.94],
        width=8,
        height=8,
    )
    groups = {"new": [], "old": [], "servo": [], "hw": []}
    for s, m in pieces:
        if s <= k:
            groups["new" if s == k else "old"].append(m)
    groups["servo"] = [m for s, m in cases if s <= k]
    groups["hw"] = [m for s, m in hw if s <= k]
    colour = {"new": NEW, "old": OLD, "servo": SERVO, "hw": STEEL}
    for name, ms in groups.items():
        if not ms:
            continue
        m = trimesh.util.concatenate(ms)
        spec.add_mesh(name=name, uservert=m.vertices.ravel(), userface=m.faces.ravel())
        spec.worldbody.add_geom(
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=name,
            rgba=colour[name],
            contype=0,
            conaffinity=0,
        )
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    lo, hi = trimesh.util.concatenate(groups["new"]).bounds
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation = 145, -20
    cam.lookat[:] = (lo + hi) / 2
    cam.distance = max(0.2, 1.5 * float(np.linalg.norm(hi - lo)))
    with mujoco.Renderer(model, H, W) as rd:
        rd.update_scene(data, cam)
        img = Image.fromarray(rd.render())
    return captioned(img, f"{k}. {TITLES[k]}", 17)


def captioned(img: Image.Image, title: str, size: int) -> np.ndarray:
    """Keep diagram labels on a separate strip so they never cover a joint or cable."""
    tile = Image.new("RGB", (img.width, img.height + 2 * size), (240, 245, 245))
    tile.paste(img, (0, 2 * size))
    draw = ImageDraw.Draw(tile)
    draw.text((10, size), title, font=ImageFont.load_default(size), fill="#233943", anchor="lm")
    return np.asarray(tile)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_OUT,
        help="write assembly_steps.png here (default: outputs/renders)",
    )
    out = ap.parse_args().out_dir / "assembly_steps.png"
    pieces, cases, hw = scene()
    steps = sorted({s for s, _ in pieces})
    tiles = [render(pieces, cases, hw, k) for k in steps]
    rows = [tiles[i : i + COLS] for i in range(0, len(tiles), COLS)]
    blank = np.full_like(tiles[0], 255)
    sheet = np.concatenate(
        [np.concatenate(r + [blank] * (COLS - len(r)), axis=1) for r in rows], axis=0
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(sheet).save(out, optimize=True)
    print(f"wrote {out}: {len(steps)} steps")
    return 0


if __name__ == "__main__":
    sys.exit(main())
