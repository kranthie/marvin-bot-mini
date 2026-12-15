"""Compose the human motion, retargeted goal and MuJoCo policy replay into one gallery animation.

Use the sim and cad extras, and MUJOCO_GL=egl on a headless machine. The work directory holds the
original npz/ and retargeted/ clips. The input WebPs come from tools/render_isaac.py --compare.
The skin is Kimodo's kimodo/assets/skeletons/somaskel77/skin_standard.npz.

  python sim/motion/render_showcase.py WORK SCENES PAIRS OUT --skin SKIN [--clip walk]
"""

import argparse
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

# The same world transform as ProtoMotions' convert_soma23_to_proto.py: Y-up to Z-up.
WORLD = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], dtype=float)


def quats(matrices):
    rotations = Rotation.from_matrix(matrices.reshape(-1, 3, 3))
    return rotations.as_quat()[:, [3, 0, 1, 2]].reshape(*matrices.shape[:-2], 4)


def human_model(skin_path, width, height):
    spec = mujoco.MjSpec()
    spec.visual.global_.offwidth, spec.visual.global_.offheight = width, height
    # Frame the lights around a person even though the studio floor extends beyond the camera.
    spec.stat.extent = 2.4
    spec.visual.quality.shadowsize = 2048
    spec.visual.headlight.ambient = [0.36, 0.36, 0.36]
    spec.visual.headlight.diffuse = [0.55, 0.55, 0.55]
    spec.visual.headlight.specular = [0.06, 0.06, 0.06]
    sky = [0.55, 0.62, 0.66]
    spec.add_texture(
        name="sky",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
        rgb1=sky,
        rgb2=sky,
        width=8,
        height=8,
    )
    spec.worldbody.add_geom(
        type=mujoco.mjtGeom.mjGEOM_PLANE, size=[32, 32, 0.1], rgba=[0.59, 0.66, 0.70, 1]
    )
    spec.worldbody.add_light(pos=[0.7, -0.3, 5], dir=[-0.14, 0.06, -1], diffuse=[0.34] * 3)
    spec.worldbody.add_camera(name="studio", proj=mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC)
    with np.load(skin_path) as skin:
        bones = skin["rig_joint_names"].tolist()
        bind = skin["bind_rig_transform"]
        indices, weights = skin["lbs_indices"], skin["lbs_weights"]
        vertices, influences = [], []
        for name in bones:
            spec.worldbody.add_body(name=name, mocap=True)
        used = np.unique(indices[weights > 0])
        for i in used:
            v, slot = np.nonzero((indices == i) & (weights > 0))
            vertices.append(v.tolist())
            influences.append(weights[v, slot].tolist())
        spec.add_skin(
            name="SOMA",
            vert=skin["bind_vertices"].ravel(),
            face=skin["faces"].ravel(),
            bodyname=[bones[i] for i in used],
            bindpos=bind[used, :3, 3].ravel(),
            bindquat=quats(bind[used, :3, :3]).ravel(),
            vertid=vertices,
            vertweight=influences,
            rgba=[0.57, 0.52, 0.76, 1],
        )
    return spec.compile()


def source_camera(model, joints, azimuth, elevation, aspect):
    az, el = np.radians([azimuth, elevation])
    forward = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    right = np.array([np.sin(az), -np.cos(az), 0.0])
    up = np.cross(right, forward)
    # The camera tracks the hips horizontally. Fit the entire motion at one scale, including
    # fingers and feet, so reaching overhead or extending an arm cannot move the zoom.
    pelvis = joints[:, 0] * [1, 1, 0]
    points = joints - pelvis[:, None]
    x, y = points @ right, points @ up
    height = 1.14 * max(1.78, np.ptp(y), np.ptp(x) / aspect)
    middle = right * ((x.min() + x.max()) / 2) + up * (y.min() + 0.44 * height)
    model.cam_fovy[0] = height
    model.cam_quat[0] = quats(np.column_stack((right, up, -forward)))
    return pelvis + middle - 4 * forward


def scene_times(pair, frames, fps):
    """Step through the paired WebP on the scene clock, including coalesced still frames."""
    if not np.isfinite(fps) or not 0 < fps <= 1000 or frames < 1:
        raise ValueError("invalid scene frame count or frame rate")
    index, end_ms = 0, 0
    for frame in range(frames):
        start = round(frame * 1000 / fps)
        if start == end_ms:
            if index >= pair.n_frames:
                raise ValueError("robot animation ended before the scene")
            pair.seek(index)
            pair.load()
            end_ms += pair.info["duration"]
            index += 1
        stop = round((frame + 1) * 1000 / fps)
        if end_ms < stop:
            raise ValueError(f"robot animation is out of sync at scene frame {frame}")
        yield start, stop - start
    if index != pair.n_frames or end_ms != stop:
        raise ValueError("robot animation extends beyond the scene")


def compose(name, args):
    with np.load(args.work / "npz" / f"{name}.npz") as source:
        joints = source["posed_joints"] @ WORLD.T
        orientations = quats(WORLD @ source["global_rot_mats"])
    with np.load(args.work / "retargeted" / f"soma_{name}_keypoints_retargeted.npz") as target:
        source_fps = float(target["source_fps"])
        target_s = len(target["base_frame_pos"]) / float(target["fps"])
        lead = max(0.0, target_s - len(joints) / source_fps)
    with np.load(args.scenes / f"{name}.npz") as scene:
        az, el = float(scene["view_azimuth"]), float(scene["view_elevation"])
        count, fps = len(scene["pos"]), float(scene["fps"])
        replay_label = str(scene.get("replay_label", "Policy replay"))
        if len(scene["gpos"]) != count or abs(target_s * fps - count) > 1.001:
            raise ValueError(f"{name}: scene and retargeted motion have different durations")

    frames, durations = [], []
    with Image.open(args.pairs / f"{name}.webp") as pair:
        w, h = pair.width // 2, args.scene_height
        if pair.width % 2 or pair.height <= h:
            raise ValueError(f"{name}: expected a comparison render with a caption strip")
        model = human_model(args.skin, w, h)
        data = mujoco.MjData(model)
        camera = source_camera(model, joints, az, el, w / h)
        try:
            font = ImageFont.truetype("DejaVuSans.ttf", max(14, round(h / 22)))
        except OSError:
            font = ImageFont.load_default(size=max(14, round(h / 22)))
        strip = Image.new("RGB", (3 * w, pair.height - h), "#f0f5f5")
        draw = ImageDraw.Draw(strip)
        for i, (label, ink) in enumerate(
            (("Human source", "#554a76"), ("Robot target", "#1c625d"), (replay_label, "#233943"))
        ):
            draw.text(((i + 0.5) * w, 6), label, font=font, fill=ink, anchor="mt")
        last = -1
        with mujoco.Renderer(model, h, w) as renderer:
            for elapsed, duration in scene_times(pair, count, fps):
                i = int(np.clip(round((elapsed / 1000 - lead) * source_fps), 0, len(joints) - 1))
                if i != last:
                    data.mocap_pos[:] = joints[i]
                    data.mocap_quat[:] = orientations[i]
                    model.cam_pos[0] = camera[i]
                    model.light_pos[0, :2] = joints[i, 0, :2] + [0.7, -0.3]
                    mujoco.mj_forward(model, data)
                    renderer.update_scene(data, camera="studio")
                    human = Image.fromarray(renderer.render())
                    last = i
                frame = Image.new("RGB", (3 * w, pair.height))
                frame.paste(human, (0, 0))
                frame.paste(pair.crop((w, 0, 2 * w, h)), (w, 0))
                frame.paste(pair.crop((0, 0, w, h)), (2 * w, 0))
                frame.paste(strip, (0, h))
                frames.append(frame)
                durations.append(duration)
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / f"{name}.webp"
    frames[0].save(
        path,
        save_all=True,
        append_images=frames[1:],
        duration=durations,
        loop=0,
        quality=82,
        method=4,
    )
    print(f"wrote {path} ({len(frames)} frames, {lead:.2f} s robot lead-in)", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for arg in ("work", "scenes", "pairs", "out"):
        parser.add_argument(arg, type=Path)
    parser.add_argument("--skin", required=True, type=Path)
    parser.add_argument("--clip", action="append")
    parser.add_argument("--scene-height", type=int, default=384)
    args = parser.parse_args()
    for name in args.clip or sorted(p.stem for p in args.scenes.glob("*.npz")):
        compose(name, args)


if __name__ == "__main__":
    main()
