"""Check the two opposing approaches to the left knee in the unpowered kit.

Use the zero pose, without wires, plugs or the rest of the leg. Fasten the
ankle on the follower side only. Close the long cheek after mating the shin
to the knee. All dimensions are in mm.
"""

import math

import manifold3d as mf

from . import layout, sts
from .case_access import overlap_mm3
from .lib import transform, union
from .tool_access_audit import _fasteners, _origin, shaft

END_MM = 0.001


def _check(solid):
    if solid.status() != mf.Error.NoError or solid.is_empty() or not solid.volume() > 0:
        raise ValueError("invalid knee assembly solid")
    return solid


def approach(fixed, moving, side):
    """Bound translation along Y by the current gap until the last micron.

    Distance can shrink by at most the translation of the moving object.
    Begin outside the fixed bounding box, take smaller steps near the seats
    and check the final contact separately. No rotations or deflection.
    """
    if side not in (-1, 1):
        raise ValueError("expected a signed approach along Y")
    a, b = _check(fixed).bounding_box(), _check(moving).bounding_box()
    start = max(0.0, a[4] - b[1] if side == 1 else b[4] - a[1]) + 1.0
    distance = start
    for _ in range(500):
        gap = fixed.min_gap(moving.translate((0, side * distance, 0)), 12.0)
        if not math.isfinite(gap) or gap <= 1e-6:
            raise ValueError(f"knee approach blocked at {distance:.5f} mm")
        distance -= gap * 0.95
        if distance <= END_MM:
            break
    else:
        raise ValueError("could not resolve knee approach")
    v = overlap_mm3(fixed, moving)
    if v > 0.001:
        raise ValueError("knee seating interference")
    return dict(travel_mm=start, seated_mm3=v, endpoint_tolerance_mm=END_MM)


def _servo(name, follower=True):
    horns = sts.horns()
    if not follower:
        horns, _ = horns.split_by_plane([0, 0, 1], -1)
    return transform(union(sts.body(), horns), layout.SERVOS[name].M)


def trial(thigh, shin, prints):
    """Use actual printed solids and seated case screws on the open side."""
    upper = [
        prints[k].translate(_origin(thigh.link))
        for k in ("left_thigh", "left_knee_plus", "left_knee_minus")
    ]
    upper.extend([_servo("left_hip_yaw", False), _servo("left_knee")])
    lower = [prints["left_shin"].translate(_origin(shin.link)), _servo("left_ankle_pitch")]
    cheek = prints["left_ankle_pitch_cheek"].translate(_origin(shin.link))
    tools, final_screws = [], []
    for host, item, joint in _fasteners([thigh, shin]):
        origin = _origin(item.link)
        case = item.name.endswith("(servo case)")
        if host is thigh:
            if case:
                upper.append(item.solid.translate(origin))
            continue
        _, axis, sign, tool = shaft(item.solid, 3.0 if case else 2.4, 40.0)
        if axis != 1 or joint != ("left_ankle_pitch" if case else "left_knee"):
            raise ValueError("unexpected shin hardware")
        if case and sign == -1:
            lower.append(item.solid.translate(origin))
        else:
            tools.append(tool.translate(origin))
            final_screws.append(item.solid.translate(origin))
    if (len(upper), len(lower), len(tools)) != (17, 6, 12):
        raise ValueError("incomplete knee fastener set")

    upper, lower = union(*upper), union(*lower)
    base_path = approach(upper, lower, -1)
    joined = union(upper, lower)
    cheek_path = approach(joined, cheek, 1)
    assembled = _check(union(joined, cheek, *final_screws))
    if any(overlap_mm3(assembled, tool) > 0.001 for tool in tools):
        raise ValueError("blocked driver after closing the shin")
    return dict(
        open_shin=base_path,
        drive_cheek=cheek_path,
        final_driver_paths=len(tools),
        closed_shin_overlap_at_6mm_mm3=overlap_mm3(
            upper, union(lower, cheek).translate((0, 0, -6))
        ),
    )
