"""Put the soles of retargeted Marvin Bot Mini motions on the floor (Marvin Bot's fix).

ProtoMotions' converter lifts each motion until its lowest body origin is 4 cm above the floor,
which suits G1, whose foot origin sits about that high. The foot origin here is the ankle roll axis,
2.8 cm above the sole (6 cm on Marvin Bot, whose soles ended up to 4.6 cm below the floor with the
toe or heel down). This lifts each clip, as a whole, until the stance foot is on the floor: in each
frame the flatter foot's lowest collision-box corner, taking its 5th percentile over the clip.
(Lifting until the clip's single lowest corner touched the floor left the walks 3-5 cm in the air:
that corner is a toe or heel tipped 25-45 deg at push-off or heel strike, which the retargeted foot
reaches without raising the ankle, and the trackers hopped to follow.) Those tipped toes and heels
now dip up to 4 cm into the floor for a few frames. In the get-up clips, which lie on the floor
before they stand, the lowest corner of any body's box is put on the floor in every frame (the
scaled-down hips lie lower than the robot's trunk lets it). Edits the .motion files in place.

For clips known to keep both feet planted, --stationary also removes shared XY drift
and bridges short contact gaps only where the sole is within 1 mm of the floor. Use
the option once on newly converted clips, before packaging the motion library.

Usage (in the ProtoMotions environment):
  python sim/motion/fix_sole_height.py /path/to/ProtoMotions <folder of .motion files>
"""

import argparse
from itertools import product
from pathlib import Path

import numpy as np

FEET = ("left_foot_link", "right_foot_link")


def stance_shift(foot_xy, sole_z, contacts, fps):
    """Shared translation for a confirmed stationary stance. Reject steps and lifts."""
    from scipy.ndimage import gaussian_filter1d

    if not np.isfinite(sole_z).all() or not np.isfinite(foot_xy).all():
        raise ValueError("nonfinite foot coordinates")
    if np.max(np.abs(sole_z)) > 0.005:
        raise ValueError("a sole leaves the 5 mm stance band")
    for down, height in zip(contacts.T, sole_z.T, strict=True):
        edges = np.diff(~down, prepend=False, append=False)
        for start, stop in np.flatnonzero(edges).reshape(-1, 2):
            if start == 0 or stop == len(down) or (stop - start) / fps > 0.12:
                raise ValueError("expected only brief gaps between planted contacts")
            if np.max(np.abs(height[start:stop])) > 0.001:
                raise ValueError("cannot restore contact more than 1 mm from the floor")
    # Remove motion common to both feet. Smooth the correction, not the relative
    # body motion, so velocities don't amplify small changes in the foot fit.
    center = foot_xy.mean(axis=1)
    shift = center[:1] - gaussian_filter1d(center, 0.05 * fps, axis=0, mode="nearest")
    planted = foot_xy + shift[:, None, :]
    if np.linalg.norm(shift, axis=1).max() > 0.04:
        raise ValueError("foot midpoint moves over 4 cm")
    if np.linalg.norm(planted - planted[:1], axis=2).max() > 0.01:
        raise ValueError("feet move independently by more than 1 cm")
    return shift


def main() -> None:
    import mujoco
    import torch

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("protomotions", type=Path)
    ap.add_argument("motions", type=Path)
    ap.add_argument(
        "--stationary", nargs="+", default=[], help="clips with both feet planted throughout"
    )
    args = ap.parse_args()
    paths = sorted(args.motions.glob("*.motion"))
    names = [
        p.stem.removeprefix("soma_").removeprefix("proto_").split("_keypoints")[0] for p in paths
    ]
    for clip in args.stationary:
        if names.count(clip) != 1 or "getup" in clip:
            ap.error(f"--stationary {clip!r} must identify one upright clip")

    m = mujoco.MjModel.from_xml_path(
        str(args.protomotions / "protomotions/data/assets/mjcf/marvin_bot_mini.xml")
    )
    # each body's box corners in its body frame; motion body index = MuJoCo body id - 1 (world)
    corners = {}
    for b in sorted(set(m.geom_bodyid)):
        pts = []
        for g in np.flatnonzero(m.geom_bodyid == b):
            rot = np.zeros(9)
            mujoco.mju_quat2Mat(rot, m.geom_quat[g])
            for s in product((-1, 1), repeat=3):
                pts.append(m.geom_pos[g] + rot.reshape(3, 3) @ (np.array(s) * m.geom_size[g]))
        corners[b - 1] = torch.tensor(np.array(pts), dtype=torch.float32)
    for path, name in zip(paths, names, strict=True):
        motion = torch.load(path, weights_only=False)
        pos, rot = motion["rigid_body_pos"], motion["rigid_body_rot"]  # rot is xyzw
        lowest, upright = {}, {}
        for i, pts in corners.items():
            x, y, z, w = rot[:, i].unbind(-1)
            # z row of each frame's rotation matrix; its z element is the foot's tilt cosine
            row = torch.stack(
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1
            )
            lowest[i] = (pos[:, i, 2:3] + row @ pts.T).min(-1).values
            upright[i] = row[:, 2]
        if "getup" in path.name:
            # lying, kneeling and standing: whatever is lowest is on the floor, frame by frame,
            # since the scaled-down hips lie lower than the robot's thicker trunk lets it
            lift = -torch.stack(list(lowest.values())).min(0).values
            motion["rigid_body_pos"] = pos + torch.nn.functional.pad(lift[:, None, None], (2, 0))
            vel = torch.from_numpy(np.gradient(lift.numpy(), 1 / motion["fps"]))
            motion["rigid_body_vel"][..., 2] += vel[:, None].to(pos.dtype)
            torch.save(motion, path)
            print(f"{path.name}: lifted {lift.min() * 100:+.1f} to {lift.max() * 100:+.1f} cm")
            continue
        else:
            left, right = (m.body(n).id - 1 for n in FEET)
            flat = torch.where(upright[left] >= upright[right], lowest[left], lowest[right])
        lift = -float(torch.quantile(flat, 0.05))
        motion["rigid_body_pos"] = pos + torch.tensor([0.0, 0.0, lift])
        if name in args.stationary:
            feet = [left, right]
            height = torch.stack([lowest[i] + lift for i in feet], dim=1)
            contacts = motion["rigid_body_contacts"][:, feet].bool()
            shift = stance_shift(
                pos[:, feet, :2].numpy(), height.numpy(), contacts.numpy(), motion["fps"]
            )
            velocity = np.gradient(shift, 1 / motion["fps"], axis=0)
            motion["rigid_body_pos"][..., :2] += torch.from_numpy(shift)[:, None, :]
            motion["rigid_body_vel"][..., :2] += torch.from_numpy(velocity)[:, None, :]
            motion["rigid_body_contacts"][:, feet] = True
            print(f"{name}: stabilized stance, restored {int((~contacts).sum())} contacts")
        torch.save(motion, path)
        print(f"{path.name}: lifted {lift * 100:+.1f} cm")


if __name__ == "__main__":
    main()
