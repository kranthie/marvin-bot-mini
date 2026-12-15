"""Check 32 printed hand and forearm pairs through retargeted motions.

Run with the cad and sim extras:

    python -m cad.check_hand_clearance --min-gap-mm 1 /path/to/*_retargeted.npz

Each NPZ needs joint_angles in radians in training MJCF order, one row per frame.
Test each side against its own thigh cover, hip brackets and the pelvis. The scan
excludes hardware, leads and motion between samples. Frame indices start at zero.
Fail above 0.001 mm³ overlap per pair or below a requested positive gap. Distances
are bounded by a search radius of 3 mm or the requested gap, whichever is larger.
"""

import argparse
from pathlib import Path

import mujoco
import numpy as np

from cad.build import all_parts
from cad.clip_clearance import ClipClearance

MIN_MM3 = 0.001
PAIRS = tuple(
    (f"{side}_{arm}", other)
    for side in ("left", "right")
    for arm in ("hand_cover", "forearm_cover", "palm", "jaw")
    for other in (
        f"{side}_thigh_cover",
        f"{side}_hip_pitch_bracket",
        f"{side}_hip_roll_bracket",
        "pelvis",
    )
)


class HandClearance(ClipClearance):
    def __init__(self):
        super().__init__()
        parts = {p.name: p for p in all_parts()}
        names = sorted({name for pair in PAIRS for name in pair})
        missing = set(names) - parts.keys()
        if missing:
            raise ValueError(f"missing printed parts: {sorted(missing)}")
        self.solids = [parts[name].solid for name in names]
        self.links = np.array([self.model.body(parts[name].link).id for name in names])
        boxes = np.array([s.bounding_box() for s in self.solids]).reshape(-1, 2, 3)
        self.mid = boxes.mean(axis=1)
        self.half = (boxes[:, 1] - boxes[:, 0]) / 2
        self.arm, self.other = np.array([(names.index(a), names.index(b)) for a, b in PAIRS]).T

    def distances(self, angles, search_mm):
        """Yield candidate part pairs, minimum gaps in mm and overlaps in mm³."""
        self.data.qpos[self.qadr] = angles
        mujoco.mj_kinematics(self.model, self.data)
        rot = self.data.xmat[self.links].reshape(-1, 3, 3)
        pos = self.data.xpos[self.links] * 1000
        # Project each local box into the pelvis frame. The distance between the
        # projected boxes bounds the true distance from below, including near misses.
        mid = pos + np.einsum("ijk,ik->ij", rot, self.mid)
        half = np.einsum("ijk,ik->ij", np.abs(rot), self.half)
        a, b = self.arm, self.other
        apart = np.maximum(0, np.abs(mid[a] - mid[b]) - half[a] - half[b])
        for i in np.flatnonzero(np.linalg.norm(apart, axis=1) <= search_mm):
            # Keep the larger mesh fixed and move the smaller into its link frame.
            j, k = a[i], b[i]
            if self.solids[j].num_tri() > self.solids[k].num_tri():
                j, k = k, j
            inverse = rot[k].T
            transform = np.column_stack((inverse @ rot[j], inverse @ (pos[j] - pos[k])))
            moving, fixed = self.solids[j].transform(transform), self.solids[k]
            gap = moving.min_gap(fixed, search_mm)
            volume = (moving ^ fixed).volume() if gap < 1e-6 else 0.0
            yield PAIRS[i], gap, volume

    def _report(self, name, q, min_gap_mm):
        search = max(3.0, min_gap_mm)
        closest, peak = search, 0.0
        nearest = worst = ""
        failures = overlaps = 0
        for frame, angles in enumerate(q):
            close = overlap = False
            for pair, gap, volume in self.distances(angles, search):
                close |= gap < min_gap_mm
                overlap |= volume > MIN_MM3
                if gap < closest:
                    closest = gap
                    nearest = f" at frame {frame} ({' x '.join(pair)})"
                if volume > peak:
                    peak = volume
                    worst = f" at frame {frame} ({' x '.join(pair)})"
            failures += int(close or overlap)
            overlaps += int(overlap)
        bound = "" if nearest else "at least "
        print(
            f"{name}: {failures}/{len(q)} frames failed, {overlaps}/{len(q)} above "
            f"{MIN_MM3:g} mm³, peak {peak:.6f} mm³{worst}\n"
            f"  required {min_gap_mm:g} mm, minimum {bound}{closest:.3f} mm{nearest}",
            flush=True,
        )
        return failures


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("clips", type=Path, nargs="+", help="retargeted motion NPZ files")
    parser.add_argument("--min-gap-mm", type=float, default=0.0, help="require this much clearance")
    args = parser.parse_args()
    if not np.isfinite(args.min_gap_mm) or args.min_gap_mm < 0:
        parser.error("--min-gap-mm must be finite and nonnegative")
    clearance = HandClearance()
    return int(sum(clearance.check(path, args.min_gap_mm) for path in args.clips) > 0)


if __name__ == "__main__":
    raise SystemExit(main())
