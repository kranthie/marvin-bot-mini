"""Render the wiring from the code-CAD: every lead and cable on its route, the boards where they go.

The frame in light grey, the servos dark, the computer as its outline in slate, the bought
electronics (cad/electronics.py) in green, the pack in blue and its straps in charcoal; the
servo bus leads (description/harness_routes.yaml, the right side's mirrored from the left's) in
red, the power cables in orange, the signal cables (USB, the IMU's) in blue and the camera's
ribbon in gold. The printed clips and strap loops are part of the frame. Six views:
the robot from the front and the back without its shells, then its left side close up (the USB
leads and the boost regulator outside the side frame), the chest, the board
bay behind the computer (through the back plate's window) and the waist. Writes
docs/media/wiring.png.

Usage:
  MUJOCO_GL=egl python tools/render_wiring.py

Needs: pip install -e ".[cad,sim]" pillow; MUJOCO_GL=egl without a display.
"""

import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh
import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cad import electronics, frame, harness  # noqa: E402
from cad.build import all_parts  # noqa: E402
from cad.drawing import UPPER_OFFSET  # noqa: E402
from tools.render_assembly import captioned, servo_cases, world_mesh  # noqa: E402

OUT = ROOT / "docs" / "media" / "wiring.png"
ROUTES = ROOT / "description" / "harness_routes.yaml"
W = H = 480
FRAME = [0.86, 0.86, 0.84, 1]
SERVO = [0.2, 0.2, 0.22, 1]
BOARD = [0.2, 0.55, 0.32, 1]
PACK = [0.25, 0.35, 0.65, 1]
STRAP = [0.3, 0.3, 0.3, 1]
COMPUTER = [0.45, 0.5, 0.58, 1]
LEAD = [0.85, 0.15, 0.12, 1]
RUN = {"power": [0.95, 0.55, 0.1, 1], "signal": [0.15, 0.45, 0.9, 1]}
RIBBON = [0.9, 0.75, 0.15, 1]
# (title, azimuth, elevation, look-at (m), distance (m), what to leave out)
VIEWS = [
    ("Front", 180, -5, (0.0, 0.0, 0.015), 0.82, {"cover"}),
    ("Back", 0, -5, (0.0, 0.0, 0.015), 0.82, {"cover"}),
    (
        "Left side with arm removed · USB and boost regulator",
        270,
        -5,
        (-0.018, 0.04, 0.14),
        0.3,
        {"cover", "arm", "arm_servo"},
    ),
    ("Chest and battery pack", 160, -15, (0.022, 0.0, 0.175), 0.32, {"cover"}),
    ("Board bay from behind", 20, -10, (-0.038, 0.0, 0.125), 0.3, {"cover"}),
    ("Waist and pelvis", 140, -25, (0.0, 0.0, 0.03), 0.3, {"cover"}),
]


def tube(points, r: float) -> trimesh.Trimesh:
    P = np.asarray(points, float) / 1000.0
    segs = [
        trimesh.creation.cylinder(r / 1000.0, segment=[a, b], sections=8)
        for a, b in zip(P[:-1], P[1:], strict=True)
        if np.linalg.norm(b - a) > 1e-4
    ]
    return trimesh.util.concatenate(segs)


def is_arm(link: str) -> bool:
    return any(k in link for k in ("shoulder", "elbow", "arm", "wrist", "palm", "jaw", "gripper"))


def scene():
    parts = all_parts()
    groups: dict = {
        "frame": [],
        "cover": [],
        "servo": [],
        "board": [],
        "pack": [],
        "strap": [],
        "computer": [],
        "arm": [],
        "arm_servo": [],
    }
    for p in parts:
        key = "cover" if p.process == "cover" else "arm" if is_arm(p.link) else "frame"
        groups[key].append(world_mesh(p.solid, p.link))
        for it in p.extra.get("hardware", []):
            name = it.name
            if name.startswith(("M2", "M3", "M6")):
                continue
            key = "pack" if name in ("battery pack", "BMS board") else "board"
            key = "strap" if name.startswith("hook-and-loop") else key
            groups[key].append(world_mesh(it.solid, it.link or p.link))
    (x0, x1), (y0, y1), (z0, z1) = frame.COMPUTER  # the computer's outline, world mm
    groups["computer"].append(
        trimesh.creation.box(bounds=(np.array([[x0, y0, z0], [x1, y1, z1]]) + UPPER_OFFSET) / 1000)
    )
    for s, m in servo_cases():
        key = "arm_servo" if is_arm(s.link) else "servo"
        groups[key].append(m)
    return groups, wire_meshes()


def arm_rotation(roll, side=1):
    """Rotate a world-space mesh in metres about the shoulder roll axis."""
    from cad.layout import ORIGIN

    pivot = ORIGIN["left_shoulder_roll_link"] * [1, side, 1] / 1000
    return trimesh.transformations.rotation_matrix(np.radians(roll * side), [1, 0, 0], pivot)


def wire_meshes(roll=0):
    """Routed cables in metres. The optional splay approximates the arm service loop."""

    routes = yaml.safe_load(ROUTES.read_text())
    wires: dict = {"lead": [], "power": [], "signal": [], "ribbon": []}
    for lead in routes["leads"]:
        P = np.asarray(lead["path"], float)
        if (
            roll
            and lead["chain"] == "left arm"
            and lead["to"] not in ("left_shoulder_pitch", "left_shoulder_roll")
        ):
            # At the pivot blend the fixed end into the moving portion.
            moved = trimesh.transform_points(P / 1000, arm_rotation(roll)) * 1000
            if lead["to"] == "left_shoulder_yaw":
                from cad.layout import ORIGIN

                h = ORIGIN["left_shoulder_roll_link"][2]
                moved = P + (moved - P) * np.clip((h + 10 - P[:, 2:3]) / 20, 0, 1)
            P = moved
        wires["lead"].append(tube(P, 1.6))
        if lead["chain"].startswith("left"):
            right = P * [1, -1, 1]
            # The frame clips mirror across the centreline. The leg adapters
            # are rotated relative to one another, and both arms share one board.
            if lead["frm"] == "adapter":
                socket = electronics.servo_socket("right leg") + UPPER_OFFSET
                right = np.vstack((socket, right))
            elif lead["frm"] == "power board":
                right = np.vstack((harness.POWER_BOARD, right))
            wires["lead"].append(tube(right, 1.6))
    for run in routes.get("runs", []):
        P = np.asarray(run["path"], float)
        key = "ribbon" if "ribbon" in run["name"] else run["kind"]
        wires[key].append(tube(P, 3.0 if key == "ribbon" else 2.0))
    return wires


def render(groups, wires, view) -> np.ndarray:
    title, az, el, look, dist, skip = view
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
    colour = {
        "frame": FRAME,
        "arm": FRAME,
        "arm_servo": SERVO,
        "cover": [0.97, 0.97, 0.97, 1],
        "servo": SERVO,
        "board": BOARD,
        "pack": PACK,
        "strap": STRAP,
        "computer": COMPUTER,
        "lead": LEAD,
        "power": RUN["power"],
        "signal": RUN["signal"],
        "ribbon": RIBBON,
    }
    for name, ms in {**groups, **wires}.items():
        if name in skip or not ms:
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
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = az, el, dist
    cam.lookat[:] = look
    with mujoco.Renderer(model, H, W) as rd:
        rd.update_scene(data, cam)
        img = Image.fromarray(rd.render())
    return captioned(img, title, 17)


def main() -> int:
    groups, wires = scene()
    tiles = [render(groups, wires, v) for v in VIEWS]
    sheet = np.concatenate(
        [np.concatenate(tiles[:3], axis=1), np.concatenate(tiles[3:], axis=1)], axis=0
    )
    OUT.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(sheet).save(OUT, optimize=True)
    print(f"wrote {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
