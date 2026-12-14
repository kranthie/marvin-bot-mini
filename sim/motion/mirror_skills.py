"""Generate opposite-hand references from fitted PyRoki clips and their foot contacts.

From the ProtoMotions checkout (after retargeting, servo fitting and balance correction):
  python <repo>/sim/motion/mirror_skills.py WORK OUTPUT wave hand_over

OUTPUT receives retargeted/ and contacts/ in the usual converter format. The generated left-hand
references can be held out to measure generalization or included when training a new tracker.
"""

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF = Path("protomotions/data/assets/urdf/for_retargeting/marvin_bot_mini.urdf")


class JointMirror:
    """Map joint coordinates between sides using the declared axes in named joint order."""

    def __init__(self, names, axes):
        self.indices = []
        for i, name in enumerate(names):
            side, _, suffix = name.partition("_")
            other = {"left": "right", "right": "left"}.get(side)
            self.indices.append(names.index(other + "_" + suffix) if other else i)
        # Revolute axes are axial vectors. Reflection in local Y flips their X and Z signs.
        reflected = axes[self.indices] * [-1, 1, -1]
        self.signs = np.sign((axes * reflected).sum(axis=1))
        if not np.allclose(axes * self.signs[:, None], reflected):
            raise ValueError("Joint axes are incompatible with left/right reflection")

    def __call__(self, x):
        if x.shape[-1] != len(self.indices):
            raise ValueError("Joint vector must match the declared joint order")
        return (x[..., self.indices] * self.signs).astype(x.dtype)


class SagittalPlane:
    """World reflection through the clip's initial root, along its initial heading."""

    def __init__(self, origin, xyzw):
        self.origin = np.array(origin)
        x, y, z, w = xyzw
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.sin_yaw, self.cos_yaw = np.sin(yaw), np.cos(yaw)
        normal = np.array([-self.sin_yaw, self.cos_yaw, 0.0])
        self.matrix = np.eye(3) - 2 * np.outer(normal, normal)

    def position(self, p):
        return ((p - self.origin) @ self.matrix + self.origin).astype(p.dtype)

    def orientation(self, q):
        # Reflect both the local and world frames, then restore the initial heading.
        # In XYZW this is yaw(2*heading) times (-x, y, -z, w).
        x, y, z, w = np.moveaxis(q, -1, 0)
        s, c = self.sin_yaw, self.cos_yaw
        return np.stack(
            [-c * x - s * y, -s * x + c * y, -c * z + s * w, c * w + s * z], axis=-1
        ).astype(q.dtype)


def mirror_policy_inputs(inputs, semantic_keys, joints, plane):
    """Express a v8b policy's measured state and reference in its trained hand's frame."""
    transforms = {
        "current.anchor_pos": plane.position,
        "mimic.ref_anchor_pos": plane.position,
        "mimic.future_anchor_pos": plane.position,
        "current.anchor_rot": plane.orientation,
        "mimic.future_anchor_rot": plane.orientation,
        "current.dof_pos": joints,
        "current.dof_vel": joints,
        "historical.processed_actions": joints,
        "mimic.future_dof_pos": joints,
        "mimic.future_dof_vel": joints,
        "current.root_local_ang_vel": lambda v: v * np.array([-1, 1, -1], dtype=v.dtype),
    }
    return {name: transforms[semantic_keys[name]](value) for name, value in inputs.items()}


def mirror(data, joints):
    pos = data["base_frame_pos"]
    xyzw = data["base_frame_wxyz"][:, [1, 2, 3, 0]]
    plane = SagittalPlane(pos[0], xyzw[0])
    return {
        **data,
        "joint_angles": joints(data["joint_angles"]),
        "base_frame_pos": plane.position(pos),
        "base_frame_wxyz": plane.orientation(xyzw)[:, [3, 0, 1, 2]],
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("work", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("clips", nargs="+", help="right-hand source names, e.g. wave hand_over")
    ap.add_argument("--urdf", type=Path, default=URDF, help="PyRoki retargeting URDF")
    args = ap.parse_args()
    joints = [j for j in ET.parse(args.urdf).getroot().findall("joint") if j.get("type") != "fixed"]
    names = [j.attrib["name"] for j in joints]
    axes = np.array([np.fromstring(j.find("axis").attrib["xyz"], sep=" ") for j in joints])
    joint_map = JointMirror(names, axes)
    for name in args.clips:
        stem = f"soma_{name}_keypoints"
        with np.load(args.work / "retargeted" / f"{stem}_retargeted.npz") as source:
            target = mirror(dict(source), joint_map)
        with np.load(args.work / "contacts" / f"{stem}_contacts.npz") as source:
            contacts = dict(source)
        feet = contacts["foot_contacts"]
        if feet.shape != (len(target["joint_angles"]), 2) or not np.isclose(
            contacts["fps"], target["fps"]
        ):
            raise ValueError(f"{name}: foot labels must match each motion frame")
        contacts["foot_contacts"] = feet[:, ::-1]
        out = f"soma_left_{name}_keypoints"
        for folder, suffix, data in (
            ("retargeted", "retargeted", target),
            ("contacts", "contacts", contacts),
        ):
            directory = args.output / folder
            directory.mkdir(exist_ok=True, parents=True)
            np.savez(directory / f"{out}_{suffix}.npz", **data)
        print(f"left_{name}: {len(feet)} frames, {float(target['fps']):g} Hz")


if __name__ == "__main__":
    main()
