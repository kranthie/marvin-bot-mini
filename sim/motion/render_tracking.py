"""Render motion-tracking clips for the docs: the trained tracker (solid) with its reference
motion as a translucent magenta ghost in the same scene, one animated WebP per clip. Marvin Bot's
renderer on the mini's model (sim/mujoco/model.py) and camera.

Two steps, in two environments:

  export (ProtoMotions environment, from its checkout, which has the mini's MJCF): reads the
      rollout a training run wrote (results/<run>/results/predicted_motion_lib_epoch_*.pt) and
      the packaged reference motions it was trained on, and writes joint angles and base poses
      to one .npz; --mujoco adds the same tracker's MuJoCo replay (sim/motion/replay_mujoco.py);
  render (this repo's environment, with the sim extra and the CAD meshes; MUJOCO_GL=egl without
      a display): draws each clip with the robot as the renders draw it (sim/mujoco/model.py)
      and writes
      <out dir>/<clip>.webp;
  scene (this repo's environment): writes <out dir>/<clip>.npz instead, the robot with its shells
      and the reference as its ghost, for the path-traced renders (tools/render_isaac.py), which
      draw the docs' clips. A MuJoCo replay in the .npz is drawn as a translucent orange robot
      over the solid (Newton) one, so where the two simulators part is visible. With --plot, a
      strip under the scene plots how far the tracker is from its reference, frame by frame: the
      hands, the feet and the head, each in the pelvis frame (heading-aligned, as
      sim/motion/check_tracking.py scores them), with a cursor at the current frame.

Usage:
  python sim/motion/render_tracking.py export <predicted_motion_lib.pt> <motions.pt> <out.npz> \
      [--mujoco <rollout.pt>]
  python sim/motion/render_tracking.py render <motions.npz> <out dir> [clip ...] [--plot]
  python sim/motion/render_tracking.py scene <motions.npz> <out dir> [clip ...]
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
# (label, bodies, colour) of the error curves; a hand is the point at its forearm's end
FOREARM = 0.08  # m, robot.yaml forearm: elbow axis to the wrist, where the hand is measured
CURVES = [
    ("hands", ("left_forearm_link", "right_forearm_link"), (220, 90, 40)),
    ("feet", ("left_foot_link", "right_foot_link"), (40, 140, 70)),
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
        for i, f in enumerate(lib["motion_files"]):
            s, n = int(lib["length_starts"][i]), int(lib["motion_num_frames"][i])
            key = f"{kind}|{clip_name(f)}|"
            data[key + "pos"] = lib["gts"][s : s + n, 0].numpy()
            data[key + "quat"] = lib["grs"][s : s + n, 0].numpy()  # x, y, z, w
            data[key + "q"] = lib["dps"][s : s + n].numpy()
            data[key + "dt"] = np.array(float(lib["motion_dt"][i]))
    np.savez(out, joints=np.array(joints), **data)
    print(f"wrote {out}: {sorted({k.split('|')[1] for k in data})}")


def local_pos(model, dd, bodies: list[int], reach: float = 0.0):
    """Positions of the bodies (or of the points reach down each body's z axis) relative to the
    pelvis, rotated so the pelvis faces +x."""
    pelvis = dd.xpos[1]
    fwd = dd.xmat[1].reshape(3, 3)[:, 0]
    th = np.arctan2(fwd[1], fwd[0])
    c, s = np.cos(-th), np.sin(-th)
    pts = dd.xpos[bodies] - reach * dd.xmat[bodies].reshape(-1, 3, 3)[:, :, 2]
    d = pts - pelvis
    return np.stack([c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1], d[:, 2]], -1)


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

    model = Robot(visual=True).model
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
    reaches = [FOREARM if label == "hands" else 0.0 for label, _, _ in CURVES]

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
                        np.linalg.norm(
                            local_pos(model, data, g, r) - local_pos(model, ghost, g, r), axis=1
                        ).mean()
                        for g, r in zip(groups, reaches, strict=True)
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


def scene(npz: str, out_dir: str, clips: list[str]) -> None:
    """Each clip as a scene file for tools/render_isaac.py: the tracker and its reference, timed and
    placed as render() draws them, the camera on the same side."""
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

    for clip in clips or names:
        rec = Recorder(model, FPS, View(azimuth=215, elevation=-8))
        n = int(len(d[f"ref|{clip}|pos"]) * float(d[f"ref|{clip}|dt"]) * FPS)
        for k in range(n):
            pose(data, "track", clip, k / FPS)
            pose(ghost, "ref", clip, k / FPS)
            rec.add(data, ghost)
        path = Path(out_dir) / f"{clip}.npz"
        rec.save(path, label=clip.replace("_", " "))
        print(f"wrote {path} ({n} frames)", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("export")
    e.add_argument("pred")
    e.add_argument("ref")
    e.add_argument("out")
    e.add_argument("--mujoco", help="the same tracker's MuJoCo replay (replay_mujoco.py)")
    r = sub.add_parser("render")
    r.add_argument("npz")
    r.add_argument("out_dir")
    r.add_argument("clips", nargs="*")
    r.add_argument("--plot", action="store_true", help="add the error strip under the scene")
    c = sub.add_parser("scene")
    c.add_argument("npz")
    c.add_argument("out_dir")
    c.add_argument("clips", nargs="*")
    args = ap.parse_args()
    if args.cmd == "export":
        export(args.pred, args.ref, args.out, args.mujoco)
    elif args.cmd == "scene":
        scene(args.npz, args.out_dir, args.clips)
    else:
        render(args.npz, args.out_dir, args.clips, args.plot)


if __name__ == "__main__":
    main()
