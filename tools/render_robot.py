"""Render the robot in MuJoCo: a still of the stance and animations of the torque check's cases.

Writes docs/media/robot.png (the stance from four sides, the bare frame and with the shells) and an
animated WebP per moving case of sim/mujoco/check_torques.py (docs/media/<case>.webp), played by the
simulated servos at the pack's empty voltage, as the check runs them.

With --scene DIR it writes scene files instead (sim/mujoco/scene.py) for the path-traced renders
the docs show (tools/render_isaac.py): DIR/stance_bare.npz and DIR/stance_covers.npz, the stance
three-quarter on, and DIR/<case>.npz.

Usage:
  MUJOCO_GL=egl python tools/render_robot.py              # still and every animation
  MUJOCO_GL=egl python tools/render_robot.py --case squat  # one animation
  python tools/render_robot.py --scene <dir> [--case squat]

Needs: pip install -e ".[sim]" pillow; MUJOCO_GL=egl without a display.
"""

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.mujoco import check_torques  # noqa: E402
from sim.mujoco.model import Robot  # noqa: E402
from sim.mujoco.scene import Recorder, View  # noqa: E402

MEDIA = ROOT / "docs" / "media"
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


def still() -> Path:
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
    out = MEDIA / "robot.png"
    Image.fromarray(np.concatenate(rows, axis=0)).save(out)
    return out


def stance_scenes(out_dir: Path) -> list[Path]:
    """The stance as two scene files, the bare frame and with the shells."""
    paths = []
    for name, covers in (("bare", False), ("covers", True)):
        r = Robot(visual=True, covers=covers)
        r.set_pose(check_torques.STANCE)
        r.place_on_floor()
        rec = Recorder(r.model, 1, View(azimuth=146, elevation=-10, distance=1.9, fov=25))
        rec.add(r.data)
        paths.append(out_dir / f"stance_{name}.npz")
        rec.save(paths[-1])
    return paths


def animate(case: str, azimuth: float = 140, scene_dir: Path | None = None) -> Path:
    r = Robot(v_supply=check_torques.V_EMPTY, visual=True)
    frames = []
    every = int(round(1 / (FPS * r.model.opt.timestep)))
    rd = None if scene_dir else mujoco.Renderer(r.model, H, W)
    aim = 0.2 if case in ("push-up", "sit-up") else 0.27
    cam = camera(azimuth, z=aim)
    rec = Recorder(r.model, FPS, View(azimuth, elevation=-12, distance=1.6, aim_z=aim))
    plain_run = check_torques.run

    def recording_run(robot, goals_at, duration, settle=0.5):
        n = int(duration / robot.model.opt.timestep)
        taus = []
        for i in range(n):
            t = i * robot.model.opt.timestep
            tau = robot.step(goals_at(t))
            if i % every == 0 and rd is None:
                rec.add(robot.data)
            elif i % every == 0:
                frames.append(Image.fromarray(frame(robot, rd, cam)))
            if t >= settle:
                taus.append(tau)
        return np.abs(np.array(taus))

    check_torques.run = recording_run
    try:
        check_torques.CASES[case](r)
    finally:
        check_torques.run = plain_run
        if rd is not None:
            rd.close()
    if scene_dir:
        out = scene_dir / f"{case}.npz"
        rec.save(out)
        return out
    out = MEDIA / f"{case}.webp"
    frames[0].save(
        out, save_all=True, append_images=frames[1:], duration=1000 // FPS, loop=0, quality=70
    )
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--case", choices=sorted(check_torques.CASES), action="append")
    ap.add_argument("--scene", type=Path, help="write scene files to this directory instead")
    args = ap.parse_args()
    cases = args.case or [c for c in check_torques.CASES if c != "stand"]
    if args.scene:
        args.scene.mkdir(parents=True, exist_ok=True)
        for path in ([] if args.case else stance_scenes(args.scene)) + [
            animate(c, scene_dir=args.scene) for c in cases
        ]:
            print(f"wrote {path}")
        return 0
    MEDIA.mkdir(parents=True, exist_ok=True)
    if not args.case:
        print(f"wrote {still().relative_to(ROOT)}")
    for case in cases:
        print(f"wrote {animate(case).relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
