"""Additional tool-path trials for the host hits in cad.tool_access_audit --staged.

All dimensions are mm. Two separate 2 mm L-key envelopes and a long cross-head
driver are measurement targets. Check actual tools before relying on the trials.
"""

import argparse
from dataclasses import dataclass

import manifold3d as mf
import numpy as np

from . import tool_access_audit as audit
from .build import all_parts
from .hardware import BUTTON
from .lib import cyl, hull, union


@dataclass(frozen=True)
class Key:
    short: float  # tip to long-arm centreline
    lift: float  # tip distance above seated head during lateral entry
    azimuth: float  # centre of the 60° arc
    arm: float = 60.0
    diameter: float = 2.5  # circumscribe a 2 mm across-flats hexagon
    bend: float = 3.0  # maximum centreline bend radius


def _fan(angle, length, radius, low, high):
    # The chord of each 5° step is tangent to the required arc. Round the
    # footprint out by the thickness of the key and bound the full axial range.
    theta = np.deg2rad(np.linspace(angle - 30, angle + 30, 13))
    rays = np.column_stack((np.cos(theta), np.sin(theta))) / np.cos(np.deg2rad(2.5))
    sector = mf.CrossSection([np.vstack(([0, 0], length * rays))])
    sector = sector.offset(radius, circular_segments=48)
    return sector.extrude(high - low + 2 * radius).translate([0, 0, low - radius])


def key_envelope(key: Key):
    """Return continuous bounds on turning, lateral tool entry and screw loading.

    The screw is offered separately through the same side opening. Seat by hand
    to the start of its thread before bringing in the key. The straight section
    of a bent key and the entire bend fit inside the second short fan.
    """
    head_d, head_h = BUTTON[3.0]
    radius = key.diameter / 2
    low, high = key.short - head_h, key.short + key.lift
    tip = cyl(key.diameter, high, "z", (0, 0, high / 2))
    turn = union(
        tip,
        _fan(key.azimuth, key.arm, radius, low, high),
        _fan(key.azimuth, key.bend, radius, low - key.bend, high),
    )
    theta = np.deg2rad(key.azimuth)
    along = np.array([np.cos(theta), np.sin(theta), 0])

    def slide(d, z0, z1, length):
        post = cyl(d, z1 - z0, "z", (0, 0, (z0 + z1) / 2))
        return hull(post, post.translate(along * length))

    entry = union(
        slide(key.diameter, key.lift, high + radius, 100),
        slide(key.diameter, high - key.bend - radius, high + radius, 100 + key.bend),
        slide(key.diameter, high - radius, high + radius, 100 + key.arm),
    )
    # M3 x 6. Above the installed head all intermediate positions of the
    # narrower shank are inside the swept envelope of the head.
    z = key.lift + 8
    screw = union(
        cyl(head_d, z, "z", (0, 0, z / 2)),
        slide(head_d, z - head_h, z, 100),
        slide(3, z - head_h - 6, z - head_h, 100),
    )
    return turn, entry, screw


def _world(trial, head, direction, right):
    # Shoulder: angle measured from up toward front. Foot: 270° points up.
    if direction.endswith("y"):
        axes = np.eye(3)[[2, 0, 1]].T
    elif direction == "-x":
        axes = np.eye(3)[[1, 2, 0]].T * [1, -1, -1]
    else:
        raise ValueError("unexpected driver axis")
    if right:
        axes[1] *= -1
    return trial.transform(np.column_stack((axes, head)))


def trials(parts):
    """Yield extra checks on staged obstructions, including nearby installed screws."""
    screws = list(audit._fasteners(parts))
    stages = {j: p.step for p, it, j in screws if it.name.endswith("(servo case)")}
    solids = {name: m for name, _, m in audit._obstacles(parts, stages)}
    groups = audit.assemblies(screws)
    order = {key: i for i, key in enumerate(groups)}
    for p, item, joint, head, direction, hits in audit.inspect(parts, 40, 3, 2.4, staged=True):
        if not hits:
            continue
        connection = audit._connection(item, joint)
        group = groups[connection]
        obstacles = [solids[name] for name in group]
        for host, other, into in screws:
            if host.name not in group or item is other:
                continue
            if order[audit._connection(other, into)] <= order[connection]:
                obstacles.append(other.solid.translate(audit._origin(other.link)))
        if item.name.endswith("(servo case)"):
            # A Ø3.6 trial is a candidate passage for the Ø3 shaft with 0.3
            # radial allowance. The handle starts 90 mm above the head.
            _, axis, sign, shaft = audit.shaft(item.solid, 3.6, 160)
            shaft = shaft.translate(audit._origin(item.link))
            handle = cyl(18, 100, "xyz"[axis], head + np.eye(3)[axis] * sign * 140)
            plastic = solids[p.name] ^ shaft
            extents = []
            for piece in plastic.decompose():
                if piece.volume() > 0.001:
                    bounds = np.array(piece.bounding_box()).reshape(2, 3)
                    extents.append(sorted(sign * (bounds[:, axis] - head[axis])))
            ranges = ", ".join(f"{a:.2f}–{b:.2f}" for a, b in sorted(extents))
            hit = any((obj ^ handle).volume() > 0.001 for obj in obstacles)
            other = any(
                (obj ^ shaft).volume() > 0.001 for obj in obstacles if obj is not solids[p.name]
            )
            yield (
                joint,
                head,
                f"M2 host spans {ranges} mm, other shaft hit {other}, handle hit {hit}",
            )
        elif item.name.startswith("M3 x 6 "):
            if joint.endswith("_ankle_roll"):
                key = Key(27, 7, 270)
            elif joint.endswith("_shoulder_pitch"):
                key = Key(19.5, 15, 75 if head[0] < -10 else 60)
            else:
                raise ValueError(f"no side-entry route for {joint}")
            gaps = []
            for tool in key_envelope(key):
                trial = _world(tool, head, direction, joint.startswith("right_"))
                gaps.append(min(s.min_gap(trial, 10) for s in obstacles))
            yield (
                joint,
                head,
                (
                    f"M3 {key.short:g} leg, {key.azimuth}° centre, "
                    f"turn / entry / screw gaps {' / '.join(f'{g:.3f}' for g in gaps)} mm"
                ),
            )
        else:
            raise ValueError(f"no trial for {joint} {item.name}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fit-kit", action="store_true", help="check the unpowered trial mounts")
    args = parser.parse_args()
    parts = all_parts()
    if args.fit_kit:
        parts = audit.assembled_kit(parts)
    for name, point, report in trials(parts):
        print(name, np.round(point, 2), report)
