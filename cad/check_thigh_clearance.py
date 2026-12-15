"""Check the printed thighs against the covered torso through a retargeted motion.

Run with the cad and sim extras, in the same checkout used for retargeting:

    python -m cad.check_thigh_clearance /path/to/*_retargeted.npz
    python -m cad.check_thigh_clearance --sweep --installed --min-gap-mm 2

The NPZ's joint_angles are radians in the generated training MJCF's joint order. Root
motion does not affect this relative clearance. Intersect the printed solids on both
thigh links with the printed torso-link solids, including their covers. Report frame counts
and the worst part pair, and fail above cad.check's per-pair volume tolerance.
Optionally check installed hardware and require a positive air gap. The neutral sweep
samples one-degree steps with the waist, hip roll and yaw at zero. Run the actual
motions too, since coupled rotations change the clearance.
"""

import argparse
import sys
import zipfile
from pathlib import Path

import mujoco
import numpy as np

from cad import check, frame
from cad.build import all_parts
from cad.drawing import to_link
from cad.lib import span
from sim.motion.setup_protomotions import NAME, URDF, joint_specs, mjcf

TORSO = "torso_link"
THIGHS = ("left_thigh_link", "right_thigh_link")


class ThighClearance:
    def __init__(self, installed=False):
        # retarget_mini.py verifies PyRoki's columns against this generated MJCF's joint order.
        xml, self.order = mjcf(joint_specs(), URDF.with_name(f"{NAME}_covers.urdf"))
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.qadr = [self.model.joint(name).qposadr[0] for name in self.order]
        self.solids = {link: [] for link in (TORSO, *THIGHS)}
        parts = all_parts()
        for part in parts:
            if part.link in self.solids:
                self.solids[part.link].append((part.name, part.solid))
        if not all(self.solids.values()):
            raise ValueError("missing thigh or torso parts in the CAD assembly")
        if installed:
            self._add_hardware(parts)

    def _add_hardware(self, parts):
        # Some fasteners move with the servo on the other side of a joint.
        for label, item in check.hardware_items(parts):
            if item.link in self.solids:
                self.solids[item.link].append((label, item.solid))
        # check.solids provides the central and left servo cases in link coordinates.
        # Mirror the left shoulder within the torso, and the leg on its own link.
        for name, link, solid in check.solids([]):
            if link not in self.solids:
                continue
            self.solids[link].append((name, solid))
            if name.startswith("left_"):
                right = link.replace("left_", "right_")
                self.solids[right].append(
                    (name.replace("left_", "right_"), solid.mirror([0, 1, 0]))
                )
        self.solids[TORSO].append(("computer envelope", to_link(span(*frame.COMPUTER), TORSO)))

    def _relative(self, link):
        """Thigh to torso in mm. The large torso mesh stays fixed for the whole clip."""
        base, body = self.data.body(TORSO), self.data.body(link)
        inverse = base.xmat.reshape(3, 3).T
        return np.column_stack(
            (inverse @ body.xmat.reshape(3, 3), inverse @ (body.xpos - base.xpos) * 1000)
        )

    def distances(self, angles, search_mm):
        """Yield pairs inside the search band, their overlap (cm³) and gap (mm)."""
        self.data.qpos[self.qadr] = angles
        mujoco.mj_kinematics(self.model, self.data)
        torso = self.solids[TORSO]
        bounds = np.array([part.bounding_box() for _, part in torso])
        floor = bounds[:, 2].min() - search_mm
        for link in THIGHS:
            transform = self._relative(link)
            # Transform just the top support point of each part's bounding box
            # before moving any vertices. Most frames have both legs below the torso.
            local = np.array([part.bounding_box() for _, part in self.solids[link]])
            z = transform[2, :3]
            highest = np.where(z > 0, local[:, 3:], local[:, :3]) @ z + transform[2, 3]
            for j in np.flatnonzero(highest >= floor):
                name, part = self.solids[link][j]
                thigh = part.transform(transform)
                box = np.array(thigh.bounding_box())
                apart = np.maximum(box[:3] - bounds[:, 3:], bounds[:, :3] - box[3:]).max(axis=1)
                for i in np.flatnonzero(apart <= search_mm):
                    other, body = torso[i]
                    volume = (thigh ^ body).volume() / 1000 if apart[i] <= 0 else 0.0
                    gap = thigh.min_gap(body, search_mm) if search_mm and volume <= 0 else 0.0
                    yield (name, other), volume, gap

    def peak(self, angles):
        """Maximum pairwise overlap in cm³ at one pose, and the two parts involved."""
        volume, worst = 0.0, None
        for pair, v, _ in self.distances(angles, 0):
            if v > volume:
                volume, worst = v, pair
        return volume, worst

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

    def sweep(self, min_gap_mm=0.0):
        """Flex both hips through the configured pitch range in one-degree steps."""
        lo, hi = check.RANGES["left_hip_pitch"]
        degrees = np.linspace(lo, hi, int(np.ceil(hi - lo)) + 1)
        q = np.zeros((len(degrees), len(self.order)))
        for side in ("left", "right"):
            q[:, self.order.index(f"{side}_hip_pitch")] = np.radians(degrees)
        return self._report(f"neutral pitch {lo:g}° to {hi:g}°", q, min_gap_mm)

    def check(self, path, min_gap_mm=0.0):
        try:
            q = self.angles(path)
        except (OSError, EOFError, KeyError, ValueError, TypeError, zipfile.BadZipFile) as exc:
            print(f"{path}: invalid retargeted NPZ ({exc})", file=sys.stderr)
            return 1
        return self._report(path.name, q, min_gap_mm)

    def _report(self, name, q, min_gap_mm):
        overlaps, failures, close = 0, 0, 0
        maximum, worst, nearest = 0.0, "", ""
        # min_gap caps the returned distance at the search radius. Mark a bounded
        # result explicitly if nothing ever enters the search band.
        closest = max(10.0, min_gap_mm) if min_gap_mm else 0.0
        for index, angles in enumerate(q):
            peak, gap = 0.0, max(closest, min_gap_mm)
            for pair, v, d in self.distances(angles, gap):
                peak = max(peak, v)
                gap = min(gap, d)
                if v > maximum:
                    maximum = v
                    worst = f" at frame {index} ({' x '.join(pair)})"
                if d < closest:
                    closest = d
                    nearest = f" at frame {index} ({' x '.join(pair)})"
            overlaps += int(peak > 0)
            failures += int(peak > check.MIN_CM3)
            close += int(gap < min_gap_mm)
        print(
            f"{name}: {overlaps}/{len(q)} frames overlap, {failures}/{len(q)} above "
            f"{check.MIN_CM3:g} cm³, peak {maximum:.6f} cm³{worst}"
        )
        if min_gap_mm:
            bound = "" if nearest else "at least "
            print(
                f"  {close}/{len(q)} below {min_gap_mm:g} mm, "
                f"minimum {bound}{closest:.3f} mm{nearest}"
            )
            return close
        return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clips", type=Path, nargs="*", help="retargeted motion NPZ files")
    parser.add_argument("--sweep", action="store_true", help="also check neutral hip flexion")
    parser.add_argument("--installed", action="store_true", help="include servos and hardware")
    parser.add_argument("--min-gap-mm", type=float, default=0.0, help="require this much clearance")
    args = parser.parse_args()
    if not args.clips and not args.sweep:
        parser.error("provide a motion or --sweep")
    if not np.isfinite(args.min_gap_mm) or args.min_gap_mm < 0:
        parser.error("--min-gap-mm must be finite and nonnegative")
    clearance = ThighClearance(installed=args.installed)
    failures = clearance.sweep(args.min_gap_mm) if args.sweep else 0
    failures += sum(clearance.check(path, args.min_gap_mm) for path in args.clips)
    return int(failures > 0)


if __name__ == "__main__":
    raise SystemExit(main())
