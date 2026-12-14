"""Check the printed thighs against the covered torso through a retargeted motion.

Run with the cad and sim extras, in the same checkout used for retargeting:

    python -m cad.check_thigh_clearance /path/to/*_retargeted.npz

The NPZ's joint_angles are radians in the generated training MJCF's joint order. Root
motion does not affect this relative clearance. Intersect the printed solids on both
thigh links with the printed torso-link solids, including their covers. Report frame counts
and the worst part pair, and fail above cad.check's per-pair volume tolerance.
"""

import argparse
import sys
import zipfile
from pathlib import Path

import mujoco
import numpy as np

from cad.build import all_parts
from cad.check import MIN_CM3
from sim.motion.setup_protomotions import NAME, URDF, joint_specs, mjcf

TORSO = "torso_link"
THIGHS = ("left_thigh_link", "right_thigh_link")


class ThighClearance:
    def __init__(self):
        # retarget_mini.py verifies PyRoki's columns against this generated MJCF's joint order.
        xml, self.order = mjcf(joint_specs(), URDF.with_name(f"{NAME}_covers.urdf"))
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.qadr = [self.model.joint(name).qposadr[0] for name in self.order]
        self.solids = {link: [] for link in (TORSO, *THIGHS)}
        for part in all_parts():
            if part.link in self.solids:
                self.solids[part.link].append((part.name, part.solid))
        if not all(self.solids.values()):
            raise ValueError("missing thigh or torso parts in the CAD assembly")

    def posed(self, link):
        body = self.data.body(link)
        transform = np.column_stack((body.xmat.reshape(3, 3), body.xpos * 1000))
        for name, solid in self.solids[link]:
            world = solid.transform(transform)
            bounds = np.array(world.bounding_box())
            yield name, world, bounds[:3], bounds[3:]

    def peak(self, angles):
        """Maximum pairwise overlap in cm³ at one pose, and the two parts involved."""
        self.data.qpos[self.qadr] = angles
        mujoco.mj_kinematics(self.model, self.data)
        torso = list(self.posed(TORSO))
        peak, pair = 0.0, None
        for link in THIGHS:
            for name, thigh, lo, hi in self.posed(link):
                for other, body, lower, upper in torso:
                    if np.any(lo > upper) or np.any(lower > hi):
                        continue
                    volume = (thigh ^ body).volume() / 1000
                    if volume > peak:
                        peak, pair = volume, (name, other)
        return peak, pair

    def angles(self, path):
        with np.load(path, allow_pickle=False) as clip:
            q = clip["joint_angles"]
            if (
                q.dtype.kind not in "iuf"
                or q.ndim != 2
                or q.shape[1] != len(self.order)
                or not len(q)
                or not np.isfinite(q).all()
            ):
                raise ValueError(f"expected frames of {len(self.order)} finite joint angles")
            for key, width in (("base_frame_pos", 3), ("base_frame_wxyz", 4)):
                if key in clip and clip[key].shape != (len(q), width):
                    raise ValueError(f"{key} and joint_angles must describe the same frames")
        return q

    def check(self, path):
        try:
            q = self.angles(path)
        except (OSError, EOFError, KeyError, ValueError, TypeError, zipfile.BadZipFile) as exc:
            print(f"{path}: invalid retargeted NPZ ({exc})", file=sys.stderr)
            return 1
        overlaps, failures = 0, 0
        maximum, worst = 0.0, ""
        for frame, angles in enumerate(q):
            peak, pair = self.peak(angles)
            overlaps += int(peak > 0)
            failures += int(peak > MIN_CM3)
            if peak > maximum:
                maximum = peak
                worst = f" at frame {frame} ({' x '.join(pair)})"
        print(
            f"{path.name}: {overlaps}/{len(q)} frames overlap, {failures}/{len(q)} above "
            f"{MIN_CM3:g} cm³, peak {maximum:.6f} cm³{worst}"
        )
        return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clips", type=Path, nargs="+", help="retargeted motion NPZ files")
    args = parser.parse_args()
    clearance = ThighClearance()
    failures = sum(clearance.check(path) for path in args.clips)
    return int(failures > 0)


if __name__ == "__main__":
    raise SystemExit(main())
