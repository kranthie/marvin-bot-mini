"""Check the hands against the hips and the installed thighs against the torso.

    python -m cad.check_rollout_clearance --min-gap-mm 2 poses/*.npz

Use the cad and sim extras. Each NPZ contains joint_angles in radians in training MJCF
order, one row for each recorded physics step. Frame indices start at zero. Every row
is checked, without making assumptions about velocity or poses between samples.

Uses the same selected printed hand pairs as check_hand_clearance and the installed
thigh pairs of check_thigh_clearance. The positive gap requirement includes contacts.
The search radius is 10 mm or the required gap if larger. For overlap volumes,
use the individual checks.
"""

import argparse
import sys
import zipfile
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from cad.build import all_parts
from cad.check_hand_clearance import PAIRS
from cad.check_thigh_clearance import THIGHS, TORSO, ThighClearance


@dataclass
class Clearance:
    required: float
    closest: float
    failed: np.ndarray
    frame: int | None = None
    pair: tuple[str, str] | None = None

    def summary(self):
        where = f"at least {self.closest:.3f} mm"
        if self.pair:
            where = f"{self.closest:.3f} mm at frame {self.frame} ({' x '.join(self.pair)})"
        failures = np.flatnonzero(self.failed)
        first = f", first at frame {failures[0]}" if len(failures) else ""
        return (
            f"{len(failures)}/{len(self.failed)} below {self.required:g} mm{first}, minimum {where}"
        )


def _motion_bound(rotations, centers, radius):
    """Cumulative upper bound on displacement of any point in a moving solid."""
    travel = np.linalg.norm(np.diff(centers, axis=0), axis=1)
    # The difference of two rotations has two equal nonzero singular values
    # and one zero. Its operator norm is its Frobenius norm divided by sqrt(2).
    turn = np.linalg.norm(np.diff(rotations, axis=0), axis=(1, 2)) / np.sqrt(2)
    return np.r_[0, np.cumsum(travel + radius * turn)]


def _scan(result, pair, moving, fixed, rotation, translation):
    """Check one solid in the other's link frame for the entire clip."""
    lo, hi = np.array(moving.bounding_box()).reshape(2, 3)
    a, b = np.array(fixed.bounding_box()).reshape(2, 3)
    mid, half = (lo + hi) / 2, (hi - lo) / 2
    center = translation + rotation @ mid
    extent = np.abs(rotation) @ half
    limit = max(result.required, result.closest)
    apart = np.maximum(a - center, center - b) - extent
    # Disjoint boxes still matter when the user asks for a positive gap.
    indices = np.flatnonzero(np.linalg.norm(np.maximum(apart, 0), axis=1) <= limit)
    if not len(indices):
        return
    # Also project the fixed box onto the moving axes to reject skewed near misses.
    inverse = rotation[indices].transpose(0, 2, 1)
    offset = (a + b) / 2 - center[indices]
    relative = np.einsum("ijk,ik->ij", inverse, offset)
    apart = np.abs(relative) - half - np.abs(inverse) @ ((b - a) / 2)
    indices = indices[np.linalg.norm(np.maximum(apart, 0), axis=1) <= limit]
    if not len(indices):
        return
    bound = _motion_bound(rotation[indices], center[indices], np.linalg.norm(half))
    i = 0
    while i < len(indices):
        frame = indices[i]
        transform = np.column_stack((rotation[frame], translation[frame]))
        # Search beyond the reporting cap. Even a capped gap then proves some
        # neighbouring poses clear. No capped value can become a reported minimum.
        gap = moving.transform(transform).min_gap(fixed, limit + 2)
        if gap < result.closest or (
            gap == result.closest and result.frame is not None and frame < result.frame
        ):
            result.closest, result.frame, result.pair = gap, int(frame), pair
        # The distance to a fixed set changes by at most the maximum movement of
        # any point. Skip only if both the threshold verdict and minimum are proven.
        margin = abs(gap - result.required)
        if result.closest > 0 or frame < result.frame:
            # After finding contact, preserve the earliest frame for tied minima.
            margin = min(margin, gap - result.closest)
        stop = max(i + 1, np.searchsorted(bound, bound[i] + margin - 1e-8))
        if gap < result.required:
            result.failed[indices[i:stop]] = True
        i = stop


class RolloutClearance:
    def __init__(self):
        parts = all_parts()
        self.thigh = ThighClearance(installed=True, parts=parts)
        self.parts = {part.name: part for part in parts}
        self.torso = self.thigh.solids[TORSO]
        self.floor = min(s.bounding_box()[2] for _, s in self.torso)

    def scan(self, path, min_gap_mm=2.0):
        """Return hand and thigh results with a failure mask for each recorded pose."""
        if not np.isfinite(min_gap_mm) or min_gap_mm <= 0:
            raise ValueError("the required gap must be positive and finite")
        q = self.thigh.angles(path)
        model, data = self.thigh.model, self.thigh.data
        rot = np.empty((len(q), model.nbody, 9))
        pos = np.empty((len(q), model.nbody, 3))
        for i, angles in enumerate(q):
            data.qpos[self.thigh.qadr] = angles
            mujoco.mj_kinematics(model, data)
            rot[i], pos[i] = data.xmat, data.xpos
        rot = rot.reshape(len(q), model.nbody, 3, 3)

        def relative(moving, fixed):
            j, k = model.body(moving).id, model.body(fixed).id
            inv = rot[:, k].transpose(0, 2, 1)
            return inv @ rot[:, j], np.einsum("ijk,ik->ij", inv, pos[:, j] - pos[:, k]) * 1000

        hands = Clearance(min_gap_mm, max(10, min_gap_mm), np.zeros(len(q), bool))
        for pair in PAIRS:
            moving, fixed = (self.parts[name] for name in pair)
            if moving.solid.num_tri() > fixed.solid.num_tri():
                moving, fixed = fixed, moving
            r, t = relative(moving.link, fixed.link)
            _scan(hands, pair, moving.solid, fixed.solid, r, t)

        thighs = Clearance(min_gap_mm, max(10, min_gap_mm), np.zeros(len(q), bool))
        for link in THIGHS:
            r, t = relative(link, TORSO)
            for name, solid in self.thigh.solids[link]:
                # Reject the complete sweep of this part below the installed torso.
                lo, hi = np.array(solid.bounding_box()).reshape(2, 3)
                center = t + r @ ((lo + hi) / 2)
                extent = np.abs(r) @ ((hi - lo) / 2)
                limit = max(thighs.required, thighs.closest)
                upper = (center + extent).max(axis=0)
                if upper[2] < self.floor - limit:
                    continue
                lower = (center - extent).min(axis=0)
                for other, body in self.torso:
                    a, b = np.array(body.bounding_box()).reshape(2, 3)
                    if np.maximum(a - upper, lower - b).max() <= limit:
                        _scan(thighs, (name, other), solid, body, r, t)
        return hands, thighs


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("clips", type=Path, nargs="+")
    parser.add_argument("--min-gap-mm", type=float, default=2.0)
    args = parser.parse_args()
    if not np.isfinite(args.min_gap_mm) or args.min_gap_mm <= 0:
        parser.error("--min-gap-mm must be finite and positive")
    clearance = RolloutClearance()
    failed = False
    for path in args.clips:
        try:
            hands, thighs = clearance.scan(path, args.min_gap_mm)
        except (OSError, EOFError, KeyError, ValueError, TypeError, zipfile.BadZipFile) as exc:
            print(f"{path}: invalid motion NPZ ({exc})", file=sys.stderr)
            failed = True
            continue
        print(
            f"{path.name}: hands {hands.summary()}\n  installed thighs {thighs.summary()}",
            flush=True,
        )
        failed |= bool(hands.failed.any() or thighs.failed.any())
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
