"""Compare the free block and stand against the hard prints at every recorded pose.

    python -m cad.check_pickup outputs/pickup/*/poses.npz

Soft contact pads intentionally touch the block. They are separate from the rigid
prints in all_parts(). Use the pickup force checks to verify the pad contacts.
The default regression limit reserves half of the nominal 1 mm pad thickness.
Print tolerances and material compliance still need physical verification.
"""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np

from cad.build import all_parts
from cad.check_rollout_clearance import Clearance, _scan
from cad.clip_clearance import ClipClearance
from cad.frame import PAD_MM
from cad.lib import box
from sim.motion.pickup import Trial, configure
from sim.mujoco.model import Robot

MIN_GAP_MM = PAD_MM[2] / 2


class PickupClearance(ClipClearance):
    def __init__(self):
        super().__init__()
        self.parts = all_parts()
        # Recreate the environmental shapes from the same scene definition.
        # Use the measured free object pose, including any tilt or slip.
        scene = Robot(covers=True, scene_setup=lambda spec: configure(spec, Trial()))
        self.props = {}
        for name in ("object", "top", "stand"):
            geom = scene.model.geom(name)
            self.props[name] = box(2000 * geom.size, 1000 * geom.pos)

    def scan(self, path, min_gap_mm=MIN_GAP_MM):
        if not np.isfinite(min_gap_mm) or min_gap_mm <= 0:
            raise ValueError("expected positive finite gap")
        q = self.angles(path)
        with np.load(path) as a:
            base = np.column_stack((a["base_frame_pos"], a["base_frame_wxyz"]))
            obj = a["block_pose"]
        if obj.dtype.kind not in "iuf" or obj.shape != (len(q), 7) or not np.isfinite(obj).all():
            raise ValueError("expected one finite free block pose per step")
        for poses in (base, obj):
            if not np.allclose(np.linalg.norm(poses[:, 3:], axis=1), 1, atol=1e-5):
                raise ValueError("expected unit quaternions")

        m, d = self.model, self.data
        rotations = np.empty((len(q), m.nbody, 3, 3))
        centers = np.empty((len(q), m.nbody, 3))
        block = np.empty((len(q), 9))
        for i, angles in enumerate(q):
            d.qpos[:7], d.qpos[self.qadr] = base[i], angles
            mj.mj_kinematics(m, d)
            rotations[i] = d.xmat.reshape(-1, 3, 3)
            centers[i] = d.xpos
            mj.mju_quat2Mat(block[i], obj[i, 3:])

        result = Clearance(min_gap_mm, max(min_gap_mm, 5), np.zeros(len(q), bool))
        for part in self.parts:
            j = m.body(part.link).id
            inv = rotations[:, j].transpose(0, 2, 1)
            for name, solid in self.props.items():
                rot = inv @ block.reshape(-1, 3, 3) if name == "object" else inv
                delta = obj[:, :3] - centers[:, j] if name == "object" else -centers[:, j]
                pos = np.einsum("ijk,ik->ij", inv, delta) * 1000
                _scan(result, (part.name, name), solid, part.solid, rot, pos)
        return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("paths", type=Path, nargs="+")
    ap.add_argument("--min-gap-mm", type=float, default=MIN_GAP_MM, help="default %(default)g mm")
    args = ap.parse_args()
    audit = PickupClearance()
    failed = False
    for path in args.paths:
        result = audit.scan(path, args.min_gap_mm)
        print(f"{path}: {result.summary()}", flush=True)
        failed |= bool(result.failed.any())
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
