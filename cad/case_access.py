"""Audit rigid servo entry through the host print before installing other hardware.

Run python -m cad.case_access. The continuous axial sweep includes the labels,
drive horn and the follower on joints using one. The independent trapping test
uses only an inscribed solid of the bare case, in any orientation. Units are mm.
"""

import argparse
from dataclasses import dataclass

import manifold3d as mf
import numpy as np

from . import layout, sts
from .build import all_parts
from .lib import Part, cyl, span, union
from .tool_access_audit import _fasteners, _origin


@dataclass(frozen=True)
class Sweep:
    """Volumes of plastic inside the seated servo and its entire approach, in mm³."""

    seated_mm3: float
    swept_mm3: float

    @property
    def extra_mm3(self):
        return max(0.0, self.swept_mm3 - self.seated_mm3)


def _local(host: Part, joint: str) -> mf.Manifold:
    """Place the actual print in the servo frame, with +z toward the drive horn."""
    if host.solid.status() != mf.Error.NoError or host.solid.is_empty():
        raise ValueError(f"{host.name} needs a valid host solid")
    source = layout.SERVOS[joint.replace("right_", "left_", 1)]
    if source.link != host.link.replace("right_", "left_", 1):
        raise ValueError(f"{joint} does not mount on {host.link}")
    solid = host.solid.translate(_origin(host.link))
    if joint.startswith("right_"):
        solid = solid.mirror([0, 1, 0])
    return solid.transform(np.linalg.inv(source.M)[:3])


def overlap_mm3(fixed, moving):
    """Reject invalid Boolean results instead of counting them as a clear path."""
    intersection = fixed ^ moving
    value = intersection.volume()
    if intersection.status() != mf.Error.NoError or not np.isfinite(value) or value < -1e-6:
        raise ValueError("invalid assembly path intersection")
    return max(0.0, value)


def drive_sweep(host: Part, joint: str, *, follower=False) -> Sweep:
    """Check straight drive-side entry, with bus plugs out and any loose cap off.

    Every section of the body normal to z is inside the full width and length
    of the low block. Below that block the raised portion and label already fill
    their vertical columns up to it. Only the rear flange needs an extra sweep
    up to the case. The centre screw is narrower and meets that flange.
    """
    fixed = _local(host, joint)
    horns = sts.horns()
    if not follower:
        horns, _ = horns.split_by_plane([0, 0, 1], -1)
    seated = union(sts.body(), horns)
    top = max(fixed.bounding_box()[5] + 1, sts.HORN_Z + 1)
    base = sts.LOW_Z[0]
    block = span((sts.X0, sts.X1), (-sts.W2, sts.W2), (base, top))
    rear = None
    if follower:
        rear = cyl(sts.HORN_D, base - sts.REAR_Z, "z", (0, 0, (base + sts.REAR_Z) / 2))
    path = union(seated, block, rear)

    return Sweep(overlap_mm3(fixed, seated), overlap_mm3(fixed, path))


# A ball inside the rectangular core, with 0.16 mm of width to spare per side.
_RADIUS = 12.2
# Its centre can move this far in *any* direction in the case's x-z plane.
_ARM = min(sts.X1 - sts.X0, -sts.LOW_Z[0]) / 2 - _RADIUS - 0.01


def passage_bound(host: Part, joint: str) -> float:
    """Upper-bound a possible segment of ball centres crossing the sleeve, in mm.

    Enclose the installed case centre in a box. To escape it must cross a face.
    At that instant some line in the rotating case's x-z plane is parallel to
    the face. Its segment of length 2 * _ARM, centred on the case centre,
    must fit all at once, with clearance for the ball at each point.

    A slice of plastic h from the face forbids centres within sqrt(r² - h²)
    in that plane. Subtracting just a few such slices overestimates free space.
    Pad the face by _ARM to include segments extending past an edge. A connected
    free region's bounding diagonal overestimates the length it can accommodate.
    """
    if _RADIUS >= sts.W2 or _ARM <= 0:
        raise ValueError("case dimensions do not enclose the test balls")
    solid = _local(host, joint)
    bounds = np.array(
        [
            [sts.X0 - 0.5, -sts.W2 - 0.5, sts.HIGH_Z[0] + 0.25],
            [sts.X1 + 0.5, sts.W2 + 0.5, sts.HIGH_Z[1] - 0.25],
        ]
    )
    longest = 0.0
    for axis in range(3):
        order = np.roll([0, 1, 2], 2 - axis)
        section = solid.transform(np.column_stack((np.eye(3)[order], np.zeros(3))))
        lo, hi = bounds[:, order[:2]]
        face = mf.CrossSection.square(hi - lo).translate(lo)
        padded = mf.CrossSection.square(hi - lo + 2 * _ARM).translate(lo - _ARM)
        for z in bounds[:, axis]:
            free = padded
            for h in (0, 1, -1, 2, -2):
                forbidden = section.slice(z + h).offset(
                    np.sqrt(_RADIUS**2 - h**2), circular_segments=96
                )
                free = free - forbidden
                if free.is_empty():
                    break
            for region in free.decompose():
                if not (region ^ face).is_empty():
                    a, b = np.array(region.bounds()).reshape(2, 2)
                    longest = max(longest, float(np.linalg.norm(b - a)))
    return longest


def trapped(host: Part, joint: str) -> bool:
    """True rules out rigid entry. False leaves the result undecided."""
    return passage_bound(host, joint) < 2 * _ARM


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--require-clear", action="store_true", help="fail on swept volume >0.001 mm³"
    )
    args = parser.parse_args()
    screws = list(_fasteners(all_parts()))
    mounts = {j: p for p, item, j in screws if item.name.endswith("(servo case)")}
    followers = {j for _, item, j in screws if item.name.endswith("(follower horn)")}
    blocked = caught = 0
    print(f"Required segment {2 * _ARM:.2f} mm. Intersections in mm³.")
    print(f"{'joint':24} {'host':27} {'seated':>8} {'swept':>9} {'extra':>9}  passage bound")
    for joint, host in mounts.items():
        result = drive_sweep(host, joint, follower=joint in followers)
        bound = passage_bound(host, joint)
        blocked += result.swept_mm3 > 0.001
        caught += bound < 2 * _ARM
        print(
            f"{joint:24} {host.name:27} {result.seated_mm3:8.4f} {result.swept_mm3:9.4f}"
            f" {result.extra_mm3:9.4f}  {bound:5.2f} mm"
            f"{' trapped' if bound < 2 * _ARM else ''}"
        )
    print(f"{len(mounts)} servos, {blocked} intersect on drive-side entry, {caught} trapped")
    return int(args.require_clear and (blocked or caught) > 0)


if __name__ == "__main__":
    raise SystemExit(main())
