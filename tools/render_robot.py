"""Render the robot in MuJoCo: a still of the stance and animations of the torque check's cases.

Save robot.png (four sides, bare and covered) and one WebP per moving torque case in
outputs/renders. The simulated servos drive the covered robot at the pack's empty voltage.
Use --out-dir to choose a different destination. Only point it at docs/media when publishing.

With --scene DIR it writes scene files instead (sim/mujoco/scene.py) for the path-traced renders
the docs show (tools/render_isaac.py): DIR/stance_bare.npz and DIR/stance_covers.npz, the stance
three-quarter on, and DIR/<case>.npz.

Usage:
  MUJOCO_GL=egl python tools/render_robot.py              # still and every animation
  MUJOCO_GL=egl python tools/render_robot.py --case squat  # one animation
  python tools/render_robot.py --scene <dir> --two-colour [--case squat]
  python tools/render_robot.py --cad-stills <dir>  # detailed bare and shelled CAD with arms apart

Install the sim extra (cad for --cad-stills or --two-colour). Use MUJOCO_GL=egl without a display.
"""

import argparse
import sys
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.mujoco import check_torques  # noqa: E402
from sim.mujoco.model import Robot  # noqa: E402
from sim.mujoco.scene import Recorder, View  # noqa: E402

DEFAULT_OUT = ROOT / "outputs" / "renders"
W, H = 360, 360
FPS = 15


def camera(azimuth: float, elevation: float = -12, distance: float = 0.95, z: float = 0.28):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    cam.lookat[:] = [0, 0, z]
    return cam


def frame(r: Robot, renderer: mujoco.Renderer, cam: mujoco.MjvCamera, follow=True) -> np.ndarray:
    if follow:
        cam.lookat[:2] = r.data.qpos[:2]
    renderer.update_scene(r.data, cam)
    return renderer.render()


def still(out_dir: Path) -> Path:
    """The stance from four sides, the bare frame above and with the clip-on shells below."""
    rows = []
    for covers in (False, True):
        r = Robot(visual=True, covers=covers)
        r.set_pose(check_torques.STANCE)
        r.place_on_floor()
        with mujoco.Renderer(r.model, H, W) as rd:
            rows.append(
                np.concatenate([frame(r, rd, camera(az)) for az in (150, 90, 180, 30)], axis=1)
            )
    out = out_dir / "robot.png"
    Image.fromarray(np.concatenate(rows, axis=0)).save(out)
    return out


def stance_scenes(out_dir: Path, *, two_colour: bool = False) -> list[Path]:
    """The stance as two scene files, the bare frame and with the shells."""
    paths = []
    for name, covers in (("bare", False), ("covers", True)):
        r = Robot(visual=True, covers=covers)
        r.set_pose(check_torques.STANCE)
        r.place_on_floor()
        rec = Recorder(
            r.model,
            1,
            View(azimuth=146, elevation=-10, distance=1.9, fov=25),
            two_colour=two_colour,
        )
        rec.add(r.data)
        paths.append(out_dir / f"stance_{name}.npz")
        rec.save(paths[-1])
    return paths


def cad_stills(out_dir: Path) -> list[Path]:
    """CAD assembly views with the arms clear of the hips and optional PETG trim."""
    import trimesh

    from cad import frame, trim
    from cad.build import all_parts
    from cad.drawing import UPPER_OFFSET, to_link
    from tools.render_assembly import servo_cases, world_mesh
    from tools.render_wiring import arm_rotation, is_arm, wire_meshes

    parts = all_parts()
    # Combine meshes by finish to keep the exported stage small. All coordinates here are
    # world-space metres. The renderer lifts the whole assembly by the sole height.
    finishes = {
        "petg": (0.90, 0.91, 0.92),
        "petg_black": (0.13, 0.14, 0.15),
        "visor": (0.06, 0.07, 0.08),
        "pa_cf": (0.16, 0.17, 0.19),
        "tpu": (0.12, 0.13, 0.14),
        "servo": (0.16, 0.17, 0.19),
        "metal": (0.54, 0.56, 0.58),
        "board": (0.15, 0.25, 0.22),
        "pack": (0.15, 0.17, 0.19),
        "lead": (0.23, 0.20, 0.20),
        "power": (0.57, 0.21, 0.13),
        "signal": (0.15, 0.17, 0.20),
        "ribbon": (0.62, 0.46, 0.26),
    }
    roll = 10  # degrees, as in the frame comparison viewer

    def pose(mesh, link):
        if is_arm(link) and not link.endswith("shoulder_pitch_link"):
            side = 1 if mesh.bounds[:, 1].mean() > 0 else -1
            # servo_cases mirrors its first result lazily. Keep the source unposed.
            mesh = mesh.copy().apply_transform(arm_rotation(roll, side))
        return mesh

    common = {"servo": [pose(m, s.link) for s, m in servo_cases()], **wire_meshes(roll)}
    (x0, x1), (y0, y1), (z0, z1) = frame.COMPUTER
    common["pack"] = [
        trimesh.creation.box(bounds=(np.array([[x0, y0, z0], [x1, y1, z1]]) + UPPER_OFFSET) / 1000)
    ]
    for moving in (False, True):
        link = "left_jaw_link" if moving else "left_palm_link"
        pad = to_link(frame.finger_pad(moving), link)
        for side, part in (("left", pad), ("right", pad.mirror([0, 1, 0]))):
            name = link.replace("left", side)
            common.setdefault("tpu", []).append(pose(world_mesh(part, name), name))
    paths = []
    for covered in (False, True):
        groups = {k: list(v) for k, v in common.items()}
        for p in parts:
            if not covered and p.process == "cover":
                continue
            # The face insert uses the same black stock with a smooth finish.
            regions = trim.split(p.name, p.solid) or {p.material: p.solid}
            for material, solid in regions.items():
                visor = p.name == "head_face_panel" and material == "petg_black"
                finish = "visor" if visor else material
                groups.setdefault(finish, []).append(pose(world_mesh(solid, p.link), p.link))
            for it in p.extra.get("hardware", []):
                if it.name.startswith(("M2", "M3", "M6")):
                    key = "metal"
                elif it.name.startswith(("battery", "hook-and-loop", "e-stop")):
                    key = "pack"
                else:
                    key = "board"
                link = it.link or p.link
                groups.setdefault(key, []).append(pose(world_mesh(it.solid, link), link))
        geom = {}
        floor = np.inf
        for i, (finish, pieces) in enumerate(groups.items()):
            m = trimesh.util.concatenate(pieces)
            geom.update(
                {
                    f"b{i}": 1,
                    f"finish{i}": finish,
                    f"c{i}": np.array([*finishes[finish], 1]),
                    f"v{i}": m.vertices.astype(np.float32),
                    f"f{i}": m.faces.astype(np.int32),
                }
            )
            floor = min(floor, m.bounds[0, 2])
        view = View(azimuth=149, elevation=-9, distance=1.62, fov=25, aim_z=0.30)
        path = out_dir / ("assembly_covers.npz" if covered else "assembly_bare.npz")
        np.savez_compressed(
            path,
            **geom,
            ngeom=len(groups),
            pos=[[[0, 0, 0], [0, 0, -floor]]],
            quat=[[[1, 0, 0, 0], [1, 0, 0, 0]]],
            fps=1,
            label="With shells" if covered else "Frame and harness",
            **{f"view_{k}": v for k, v in asdict(view).items()},
        )
        paths.append(path)
    return paths


def animate(
    case: str, out_dir: Path, *, scene: bool = False, two_colour: bool = False, azimuth: float = 140
) -> Path:
    # Show the covered frame from the side for the deep-flexion regression.
    deep = case == "deep-squat"
    if deep:
        azimuth = 113
    r = Robot(v_supply=check_torques.V_EMPTY, visual=True, covers=True)
    frames = []
    every = int(round(1 / (FPS * r.model.opt.timestep)))
    size = (480, 480) if deep else (H, W)
    rd = None if scene else mujoco.Renderer(r.model, *size)
    aim = 0.2 if case in ("push-up", "sit-up") else 0.27
    cam = camera(azimuth, z=aim)
    if deep:
        cam.elevation, cam.distance, cam.lookat[2] = -6, 0.88, 0.285
    rec = Recorder(
        r.model, FPS, View(azimuth, elevation=-12, distance=1.6, aim_z=aim), two_colour=two_colour
    )

    def record(i):
        if i % every == 0:
            if rd is None:
                rec.add(r.data)
            else:
                frames.append(Image.fromarray(frame(r, rd, cam, follow=not deep)))

    try:
        check_torques.CASES[case](r, on_step=record)
    finally:
        if rd is not None:
            rd.close()
    if scene:
        out = out_dir / f"{case}.npz"
        rec.save(out)
        return out
    out = out_dir / f"{case}.webp"
    frames[0].save(
        out, save_all=True, append_images=frames[1:], duration=1000 // FPS, loop=0, quality=70
    )
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--case", choices=sorted(check_torques.CASES), action="append")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_OUT,
        help="save MuJoCo previews here (default: outputs/renders)",
    )
    mode.add_argument("--scene", type=Path, help="write scene files to this directory instead")
    ap.add_argument(
        "--two-colour", action="store_true", help="use 3MF colours with --scene (cad extra)"
    )
    mode.add_argument(
        "--cad-stills",
        type=Path,
        metavar="DIR",
        help="export detailed CAD assembly scenes for the README",
    )
    args = ap.parse_args()
    if args.two_colour and not args.scene:
        ap.error("--two-colour requires --scene")
    if args.cad_stills and args.case:
        ap.error("--case does not apply to --cad-stills")
    if args.cad_stills:
        args.cad_stills.mkdir(parents=True, exist_ok=True)
        for path in cad_stills(args.cad_stills):
            print(f"wrote {path}")
        return 0
    cases = args.case or [c for c in check_torques.CASES if c != "stand"]
    out_dir = args.scene or args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    if not args.case:
        if args.scene:
            for path in stance_scenes(out_dir, two_colour=args.two_colour):
                print(f"wrote {path}")
        else:
            print(f"wrote {still(out_dir)}")
    for case in cases:
        path = animate(case, out_dir, scene=bool(args.scene), two_colour=args.two_colour)
        print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
