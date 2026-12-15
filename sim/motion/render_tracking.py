"""Export motion-tracking poses for the gallery, or render a MuJoCo diagnostic overlay.

  export (ProtoMotions environment, from its checkout): read a policy rollout and its packaged
      reference motions into one .npz. For the docs, use the MuJoCo rollout produced by
      replay_mujoco.py. To compare Newton and MuJoCo, pass the Newton rollout first and add
      --mujoco <rollout.pt>.
  score (this repo's environment with the sim extra): measure the two poses on the current
      robot at every rollout sample, even when the library contains older body positions.
  scene (this repo's environment): write <out dir>/<clip>.npz with both sets of body poses.
      tools/render_isaac.py --compare renders the policy and reference side by side.
  render (this repo's environment with the sim extra and CAD meshes): draw each <clip>.webp in
      MuJoCo with a magenta reference overlay. An additional MuJoCo rollout appears in orange.
      --plot adds the pelvis-relative hand, foot and head errors at render time.

Usage:
  python sim/motion/render_tracking.py export <predicted_motion_lib.pt> <motions.pt> <out.npz> \
      [--mujoco <rollout.pt>]
  python sim/motion/render_tracking.py score <motions.npz> [clip ...] [--cad-dir <new dir>]
  python sim/motion/render_tracking.py render <motions.npz> <out dir> [clip ...] [--plot]
  python sim/motion/render_tracking.py scene <motions.npz> <out dir> [clip ...] [--two-colour]
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
W, H = 640, 480  # rendered; the WebP is scaled to 480 x 360
FPS = 15  # WebP frame rate (the references are 30 fps)
PLOT_H = 130  # height of the error strip in the WebP, pixels
PLOT_MAX = 0.25  # m at the top of the strip
# The palm link origins are at the wrists, where the tracking model places the hands.
HANDS = ("left_palm_link", "right_palm_link")
FEET = ("left_foot_link", "right_foot_link")
CURVES = [
    ("hands", HANDS, (220, 90, 40)),
    ("feet", FEET, (40, 140, 70)),
    ("head", ("head_link",), (90, 70, 200)),
]


def clip_name(path: str) -> str:
    name = Path(path).name.split("__")[0]
    name = re.sub(r"(_keypoints)?(_retargeted)?(\.motion)?$", "", name)
    return re.sub(r"^(soma_)?(proto_)?", "", name)


def export(pred: str, ref: str, out: str, mujoco_rollout: str | None = None) -> None:
    import torch  # noqa: PLC0415

    xml = Path("protomotions/data/assets/mjcf/marvin_bot_mini.xml").read_text()
    joints = [n for n in re.findall(r'<joint name="([^"]+)"', xml) if n != "root"]
    data = {}
    runs = [("ref", ref), ("track", pred)] + (
        [("mujoco", mujoco_rollout)] if mujoco_rollout else []
    )
    for kind, path in runs:
        lib = torch.load(path, weights_only=False, map_location="cpu")
        controllers = lib.get("clip_controllers")
        if controllers is not None and len(controllers) != len(lib["motion_files"]):
            raise ValueError(f"{kind}: expected one controller per clip")
        for i, f in enumerate(lib["motion_files"]):
            s, n = int(lib["length_starts"][i]), int(lib["motion_num_frames"][i])
            key = f"{kind}|{clip_name(f)}|"
            data[key + "pos"] = lib["gts"][s : s + n, 0].numpy()
            data[key + "quat"] = lib["grs"][s : s + n, 0].numpy()  # x, y, z, w
            data[key + "q"] = lib["dps"][s : s + n].numpy()
            data[key + "dt"] = np.array(float(lib["motion_dt"][i]))
            if controllers is not None:
                data[key + "controller"] = np.array(str(controllers[i]))
    np.savez(out, joints=np.array(joints), **data)
    print(f"wrote {out}: {sorted({k.split('|')[1] for k in data})}")


def local_pos(dd, bodies: list[int]):
    """Body positions relative to the pelvis, rotated so the pelvis faces +x."""
    pelvis = dd.xpos[1]
    fwd = dd.xmat[1].reshape(3, 3)[:, 0]
    th = np.arctan2(fwd[1], fwd[0])
    c, s = np.cos(-th), np.sin(-th)
    d = dd.xpos[bodies] - pelvis
    return np.stack([c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1], d[:, 2]], -1)


def score(npz: str, clips: list[str], *, cad_dir: Path | None = None) -> None:
    """Recompute both panels' wrist and foot positions using the current covered URDF."""
    sys.path.insert(0, str(ROOT))
    import mujoco  # noqa: PLC0415

    from sim.mujoco.model import Robot  # noqa: PLC0415

    robot = Robot(covers=True)
    model, data = robot.model, robot.data
    bodies = [model.body(name).id for name in HANDS + FEET]

    def series(clip, kind):
        prefix = f"{kind}|{clip}|"
        pos, quat, q, dt = (d[prefix + k] for k in ("pos", "quat", "q", "dt"))
        n = len(pos)
        if not n or not np.isfinite(dt) or dt <= 0:
            raise ValueError(f"invalid sample count or time step in {kind} {clip}")
        for values, width in ((pos, 3), (quat, 4), (q, len(adr))):
            if values.shape != (n, width) or not np.isfinite(values).all():
                raise ValueError(f"invalid pose data in {kind} {clip}")
        if cad_dir is not None:
            if not re.fullmatch(r"[\w.-]+", clip):
                raise ValueError(f"invalid file name for CAD export: {clip!r}")
            # CAD consumes MJCF joint order and scalar-first quaternions. Preserve each
            # stream's native sample clock, including instants between displayed frames.
            np.savez(
                cad_dir / kind / f"{clip}.npz",
                joint_angles=q[:, cad_order],
                base_frame_pos=pos,
                base_frame_wxyz=quat[:, [3, 0, 1, 2]],
                fps=1 / float(dt),
            )
        points = []
        for root, rot, angles in zip(pos, quat, q, strict=True):
            data.qpos[:3] = root
            data.qpos[3:7] = rot[[3, 0, 1, 2]]
            data.qpos[adr] = angles
            mujoco.mj_kinematics(model, data)
            points.append(local_pos(data, bodies))
        return np.array(points), pos[:, 2].min(), q[:, grip], float(dt)

    with np.load(npz) as d:
        names = d["joints"].tolist()
        if sorted(names) != sorted(robot.names):
            raise ValueError("pose joints must match the robot's joints exactly")
        adr = [model.jnt_qposadr[model.joint(n).id] for n in names]
        grip = names.index("right_gripper")
        available = sorted(
            k.split("|")[1] for k in d.files if k.startswith("track|") and k.endswith("|pos")
        )
        if not available or set(clips) - set(available):
            raise ValueError(f"choose a recorded clip from {available}")
        if cad_dir is not None:
            from sim.motion.setup_protomotions import NAME, URDF, joint_specs, mjcf

            _, order = mjcf(joint_specs(), URDF.with_name(f"{NAME}_covers.urdf"))
            cad_order = [names.index(joint) for joint in order]
            # A new destination prevents a subset rerun retaining stale clips.
            cad_dir.mkdir(parents=True, exist_ok=False)
            for kind in ("ref", "track"):
                (cad_dir / kind).mkdir()
        print("clip               hands     feet   pelvis min (target/replay)   right grip RMS")
        means = []
        for clip in clips or available:
            ref, rz, rg, rdt = series(clip, "ref")
            track, tz, tg, tdt = series(clip, "track")
            # Match check_tracking.py's nearest-sample convention, before render decimation.
            idx = np.minimum(np.rint(np.arange(len(track)) * tdt / rdt).astype(int), len(ref) - 1)
            error = np.linalg.norm(track - ref[idx], axis=-1) * 100
            hands, feet = error[:, :2].mean(), error[:, 2:].mean()
            means.append((hands, feet))
            gap = np.degrees(np.sqrt(np.mean((tg - rg[idx]) ** 2)))
            print(
                f"{clip:16} {hands:5.1f} cm {feet:5.1f} cm"
                f"         {rz * 1000:4.0f} / {tz * 1000:4.0f} mm            {gap:5.1f}°"
            )
        hands, feet = np.mean(means, axis=0)
        print(f"Mean per clip    {hands:5.1f} cm {feet:5.1f} cm")


def strip(errors: np.ndarray, k: int, font):
    """The error curves (frames x curves, metres) with a cursor at frame k."""
    from PIL import Image, ImageDraw  # noqa: PLC0415

    w, h, left, top = 480, PLOT_H, 44, 8
    im = Image.new("RGB", (w, h), (250, 250, 250))
    dr = ImageDraw.Draw(im)
    ph = h - top - 22

    def y(v):
        return top + ph * (1 - min(v, PLOT_MAX) / PLOT_MAX)

    for cm in (0, 10, 20):
        dr.line([(left, y(cm / 100)), (w - 6, y(cm / 100))], fill=(215, 215, 215))
        dr.text((6, y(cm / 100) - 7), f"{cm} cm", fill=(110, 110, 110), font=font)
    n = len(errors)
    xs = left + (w - 6 - left) * np.arange(n) / max(n - 1, 1)
    for j, (label, _, col) in enumerate(CURVES):
        dr.line(list(zip(xs, [y(v) for v in errors[:, j]], strict=True)), fill=col, width=2)
        dr.text(
            (left + 8 + 92 * j, h - 18), f"{label} {100 * errors[k, j]:4.1f}", fill=col, font=font
        )
    dr.line([(xs[k], top), (xs[k], top + ph)], fill=(40, 40, 40), width=1)
    return im


def render(npz: str, out_dir: str, clips: list[str], plot: bool = False) -> None:
    sys.path.insert(0, str(ROOT))
    import mujoco  # noqa: PLC0415
    from PIL import Image, ImageDraw, ImageFont  # noqa: PLC0415

    from sim.mujoco.model import Robot  # noqa: PLC0415

    model = Robot(visual=True, covers=True).model
    data = mujoco.MjData(model)
    floor = model.geom("floor").id
    scale = 40.0 / model.geom_size[floor, 0]  # a large floor: the clips travel several metres
    model.geom_size[floor, :2] = 40.0
    model.mat_texrepeat[model.geom_matid[floor]] *= scale
    ghost = mujoco.MjData(model)
    other = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, H, W)
    opt, pert = mujoco.MjvOption(), mujoco.MjvPerturb()
    font = ImageFont.truetype("DejaVuSans.ttf", 22)
    small = ImageFont.truetype("DejaVuSans.ttf", 13)
    groups = [[model.body(b).id for b in bodies] for _, bodies, _ in CURVES]

    d = np.load(npz)
    adr = [model.jnt_qposadr[model.joint(str(n)).id] for n in d["joints"]]
    names = sorted({k.split("|")[1] for k in d.files if k.startswith("track|")})
    Path(out_dir).mkdir(parents=True, exist_ok=True)

    def series(kind, clip):
        p = f"{kind}|{clip}|"
        return d[p + "pos"], d[p + "quat"], d[p + "q"], float(d[p + "dt"])

    def pose(dd, pos, quat, q, origin):
        dd.qpos[:] = 0
        dd.qpos[:3] = pos - origin
        dd.qpos[3:7] = [quat[3], quat[0], quat[1], quat[2]]
        for a, v in zip(adr, q, strict=True):
            dd.qpos[a] = v
        mujoco.mj_forward(model, dd)

    for clip in clips or names:
        rp, rq, rj, rdt = series("ref", clip)
        tp, tq, tj, tdt = series("track", clip)
        mj = series("mujoco", clip) if f"mujoco|{clip}|pos" in d.files else None
        n = int(len(rp) * rdt * FPS)
        ts = np.arange(n) / FPS
        ri = np.minimum((ts / rdt).round().astype(int), len(rp) - 1)
        ti = np.minimum((ts / tdt).round().astype(int), len(tp) - 1)
        frames, errors = [], []
        for k in range(n):
            # both start at the origin, so the ghost shows where the robot should be
            pose(data, tp[ti[k]], tq[ti[k]], tj[ti[k]], tp[0] * [1, 1, 0])
            pose(ghost, rp[ri[k]], rq[ri[k]], rj[ri[k]], rp[0] * [1, 1, 0])
            ghosts = [(ghost, [0.93, 0.3, 0.7, 0.28])]  # the reference: translucent magenta
            if mj:
                mp, mq, mjq, mdt = mj
                mi = min(round(ts[k] / mdt), len(mp) - 1)
                pose(other, mp[mi], mq[mi], mjq[mi], mp[0] * [1, 1, 0])
                ghosts.append((other, [1.0, 0.55, 0.15, 0.35]))  # MuJoCo: translucent orange
            cam = mujoco.MjvCamera()
            if plot:
                errors.append(
                    [
                        np.linalg.norm(local_pos(data, g) - local_pos(ghost, g), axis=1).mean()
                        for g in groups
                    ]
                )
            mid = (data.qpos[:2] + ghost.qpos[:2]) / 2
            cam.lookat[:] = [mid[0], mid[1], 0.30]
            cam.distance, cam.azimuth, cam.elevation = 1.15, 215, -8
            renderer.update_scene(data, cam)
            scn = renderer.scene
            for dd, rgba in ghosts:
                first = scn.ngeom
                mujoco.mjv_addGeoms(model, dd, opt, pert, mujoco.mjtCatBit.mjCAT_DYNAMIC, scn)
                for g in range(first, scn.ngeom):
                    scn.geoms[g].rgba[:] = rgba
            im = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(im)
            draw.text((14, 10), clip.replace("_", " "), fill=(25, 27, 31), font=font)
            if mj:
                for i, (label, col) in enumerate(
                    (
                        ("Newton", (60, 60, 60)),
                        ("MuJoCo", (230, 120, 20)),
                        ("reference", (70, 130, 230)),
                    )
                ):
                    draw.text((W - 150, 12 + 26 * i), label, fill=col, font=font)
            frames.append(im.resize((480, 360), Image.LANCZOS))
        if plot:
            errors = np.array(errors)
            for k, im in enumerate(frames):
                both = Image.new("RGB", (480, 360 + PLOT_H))
                both.paste(im, (0, 0))
                both.paste(strip(errors, k, small), (0, 360))
                frames[k] = both
        path = Path(out_dir) / f"{clip}.webp"
        frames[0].save(
            path,
            save_all=True,
            append_images=frames[1:],
            duration=round(1000 / FPS),
            loop=0,
            quality=60,
            method=6,
        )
        print(f"wrote {path} ({path.stat().st_size // 1024} kB)", flush=True)


def scene(npz: str, out_dir: str, clips: list[str], *, two_colour: bool = False) -> None:
    """Each clip as a scene file for tools/render_isaac.py: the tracker and its reference, timed and
    placed as render() draws them."""
    sys.path.insert(0, str(ROOT))
    import mujoco  # noqa: PLC0415

    from sim.mujoco.model import Robot  # noqa: PLC0415
    from sim.mujoco.scene import Recorder, View  # noqa: PLC0415

    model = Robot(visual=True, covers=True).model
    data, ghost = mujoco.MjData(model), mujoco.MjData(model)
    d = np.load(npz)
    adr = [model.jnt_qposadr[model.joint(str(n)).id] for n in d["joints"]]
    names = sorted({k.split("|")[1] for k in d.files if k.startswith("track|")})
    Path(out_dir).mkdir(parents=True, exist_ok=True)

    def pose(dd, kind, clip, t):
        p = f"{kind}|{clip}|"
        pos, i = d[p + "pos"], min(round(t / float(d[p + "dt"])), len(d[p + "pos"]) - 1)
        dd.qpos[:] = 0
        dd.qpos[:3] = pos[i] - pos[0] * [1, 1, 0]  # both start at the origin
        x, y, z, w = d[p + "quat"][i]
        dd.qpos[3:7] = [w, x, y, z]
        for a, v in zip(adr, d[p + "q"][i], strict=True):
            dd.qpos[a] = v
        mujoco.mj_forward(model, dd)

    # The five hand clips act with the right wrist and pincer. Keep them on the near side.
    hand_clips = {"pour", "drink", "turn_knob", "screw_bulb", "hand_over"}
    for clip in clips or names:
        azimuth = 215
        if clip in hand_clips:
            pose(ghost, "ref", clip, 0)
            forward = ghost.xmat[1].reshape(3, 3)[:, 0]
            heading = np.degrees(np.arctan2(forward[1], forward[0]))
            azimuth = heading + 180 - 42  # camera looks back toward the right hand
        rec = Recorder(model, FPS, View(azimuth=azimuth, elevation=-8), two_colour=two_colour)
        n = int(len(d[f"ref|{clip}|pos"]) * float(d[f"ref|{clip}|dt"]) * FPS)
        for k in range(n):
            pose(data, "track", clip, k / FPS)
            pose(ghost, "ref", clip, k / FPS)
            rec.add(data, ghost)
        path = Path(out_dir) / f"{clip}.npz"
        controller = str(d.get(f"track|{clip}|controller", "policy"))
        rec.save(path, label=clip.replace("_", " "), controller=controller)
        print(f"wrote {path} ({n} frames)", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("export")
    e.add_argument("pred")
    e.add_argument("ref")
    e.add_argument("out")
    e.add_argument("--mujoco", help="the same tracker's MuJoCo replay (replay_mujoco.py)")
    s = sub.add_parser("score", help="measure target and replay on the current robot")
    s.add_argument("npz")
    s.add_argument("clips", nargs="*")
    s.add_argument(
        "--cad-dir", type=Path, help="export all samples to a new folder for the CAD contact checks"
    )
    r = sub.add_parser("render")
    r.add_argument("npz")
    r.add_argument("out_dir")
    r.add_argument("clips", nargs="*")
    r.add_argument("--plot", action="store_true", help="add the error strip under the scene")
    c = sub.add_parser("scene")
    c.add_argument("npz")
    c.add_argument("out_dir")
    c.add_argument("clips", nargs="*")
    c.add_argument(
        "--two-colour", action="store_true", help="use the optional 3MF colours (cad extra)"
    )
    args = ap.parse_args()
    if args.cmd == "export":
        export(args.pred, args.ref, args.out, args.mujoco)
    elif args.cmd == "score":
        score(args.npz, args.clips, cad_dir=args.cad_dir)
    elif args.cmd == "scene":
        scene(args.npz, args.out_dir, args.clips, two_colour=args.two_colour)
    else:
        render(args.npz, args.out_dir, args.clips, args.plot)


if __name__ == "__main__":
    main()
