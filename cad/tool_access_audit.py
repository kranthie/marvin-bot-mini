"""Screen straight driver access to case and horn screws, in the nominal zero pose.

Run python -m cad.tool_access_audit --details. Lengths are mm. An intersection
with the host print persists if this screw goes in first. Other hits suggest
trying a different joint pose or assembly order. A clear shaft is necessary
for this approach but doesn't test insertion, handles, wiring or other hardware.
"""

import argparse
import math
from collections import Counter
from dataclasses import dataclass

import manifold3d as mf
import numpy as np

from . import layout, servo
from .build import all_parts
from .lib import Part, cyl


@dataclass(frozen=True)
class Hit:
    obstacle: str
    distance: float  # axial distance outward from head top to first intersection


def shaft(screw: mf.Manifold, diameter: float, reach: float):
    """Model a straight tool from the larger end of an axis-aligned case or horn screw."""
    lo, hi = np.array(screw.bounding_box()).reshape(2, 3)
    axis = int(np.argmax(hi - lo))
    direction = np.eye(3)[axis]
    head = (lo + hi) / 2
    vertices = screw.to_mesh().vert_properties[:, :3]
    radii = np.linalg.norm((vertices - head) * (1 - direction), axis=1)
    ends = [radii[abs(vertices[:, axis] - x) < 1e-3] for x in (lo[axis], hi[axis])]
    if any(len(r) < 3 or np.ptp(r) > 1e-3 for r in ends) or abs(ends[0][0] - ends[1][0]) < 1e-3:
        raise ValueError("expected a straight screw with a distinct head")
    sign = 1 if ends[1][0] > ends[0][0] else -1
    head[axis] = hi[axis] if sign > 0 else lo[axis]
    tool = cyl(diameter, reach, "xyz"[axis], head + direction * sign * reach / 2)
    return head, axis, sign, tool


def _origin(link: str) -> np.ndarray:
    # layout stores the left and central links only.
    if link.startswith("right_"):
        return layout.ORIGIN["left_" + link[6:]] * [1, -1, 1]
    return layout.ORIGIN[link]


def _fasteners(parts: list[Part]):
    for part in parts:
        items = [it for it in part.extra.get("hardware", []) if it.access is not None]
        expected = {
            name: n
            for name, n in part.hardware.items()
            if name.endswith(("(servo case)", "(drive horn)", "(follower horn)"))
        }
        if Counter(it.name for it in items) != expected:
            raise ValueError(f"{part.name}: missing or unexpected driver access geometry")
        for item in items:
            # Mirrored hardware still names the source joint in Item.into.
            joint = item.into
            if part.name.startswith("right_"):
                joint = joint.replace("left_", "right_", 1)
            yield part, item, joint


def _obstacles(parts, stages):
    for part in parts:
        yield part.name, part.step, part.solid.translate(_origin(part.link))
    for s in layout.SERVOS.values():
        body = servo.body(s)
        yield s.name + " servo", stages[s.name], body
        if s.name.startswith("left_"):
            right = "right_" + s.name[5:]
            yield right + " servo", stages[right], body.mirror([0, 1, 0])


def inspect(parts: list[Part], reach: float, pan: float, hex_diameter: float):
    """Yield a head and all hits per screw, including every part in its own build step."""
    screws = list(_fasteners(parts))
    stages = {j: p.step for p, it, j in screws if it.name.endswith("(servo case)")}
    obstacles = list(_obstacles(parts, stages))
    bounds = np.array([solid.bounding_box() for _, _, solid in obstacles])
    for part, item, joint in screws:
        diameter = pan if item.name.endswith("(servo case)") else hex_diameter
        head, axis, sign, tool = shaft(item.solid, diameter, reach)
        head += _origin(item.link)
        tool = tool.translate(_origin(item.link))
        box = np.array(tool.bounding_box())
        nearby = np.all((bounds[:, 3:] > box[:3]) & (bounds[:, :3] < box[3:]), axis=1)
        hits = []
        for i in np.flatnonzero(nearby):
            name, step, solid = obstacles[i]
            if step > part.step:
                continue
            contact = tool ^ solid
            if contact.volume() > 0.001:
                near = contact.bounding_box()[axis if sign > 0 else axis + 3]
                hits.append(Hit(name, sign * (near - head[axis])))
        yield part, item, joint, head, ("+" if sign > 0 else "-") + "xyz"[axis], hits


def _positive(value: str) -> float:
    x = float(value)
    if not math.isfinite(x) or x <= 0:
        raise argparse.ArgumentTypeError("dimension must be finite and positive")
    return x


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reach-mm", type=_positive, default=40, help="shaft length from head top")
    parser.add_argument("--pan-mm", type=_positive, default=3, help="M2 driver outer diameter")
    parser.add_argument("--hex-mm", type=_positive, default=2.4, help="M3 driver outer diameter")
    parser.add_argument("--details", action="store_true", help="list obstructed heads in world mm")
    parser.add_argument("--require-clear", action="store_true", help="exit 1 on any obstruction")
    args = parser.parse_args()
    print(f"Straight shafts, mm: reach {args.reach_mm:g}, M2 Ø{args.pan_mm:g}, M3 Ø{args.hex_mm:g}")
    total = host = other = 0
    counts = Counter()
    for part, item, joint, head, direction, hits in inspect(
        all_parts(), args.reach_mm, args.pan_mm, args.hex_mm
    ):
        total += 1
        if not hits:
            continue
        if any(hit.obstacle == part.name for hit in hits):
            host += 1
        else:
            other += 1
        counts[part.name] += 1
        if args.details:
            blockers = ", ".join(f"{h.obstacle} at {h.distance:.2f}" for h in hits)
            print(
                f"step {part.step} {part.name} {item.name} into {joint} "
                f"at {np.round(head, 2)} {direction}: {blockers}"
            )
    print(
        f"{total} screws: {host} hit own print, {other} hit only other prints or servo bodies, "
        f"{total - host - other} clear in this screen"
    )
    print("Obstructed screws by host:", ", ".join(f"{k} {v}" for k, v in counts.items()) or "none")
    return int(args.require_clear and host + other > 0)


if __name__ == "__main__":
    raise SystemExit(main())
