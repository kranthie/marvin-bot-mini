"""Pre-fit the inaccessible rear pair on each torso servo, unpowered only.

All dimensions are in mm. The case carries two small seats through the
opening. Each rests on a fixed ledge in the frame. The two rear screws
farther from the shaft still attach directly to unbroken fixed tabs.
"""

from dataclasses import replace

import numpy as np

from . import servo, sts
from .case_access import drive_sweep, overlap_mm3
from .hardware import PAN
from .lib import cyl, hull, span, transform, union
from .tool_access_audit import _fasteners, shaft

JOINTS = ("left_shoulder_pitch", "right_shoulder_pitch", "neck_yaw")
REAR = sts.HIGH_Z[0]
FACE = REAR - servo.TAB_T
LEDGE = FACE - servo.WALL
PLAY = 0.2


def seat_names(joint):
    return (f"seat_{joint}_minus", f"seat_{joint}_plus")


def rear_seats(solid, joint, matrix):
    """Cut only the first pair of rear tabs and back them with fixed ledges.

    The short end follows the horn clearance of the stock tabs. A long tail
    alongside the bus plugs bears against the frame beyond the screw head.
    Only the case screws secure the loose pieces, before insertion.
    """
    local = transform(solid, np.linalg.inv(matrix))
    parts = {}
    wall = sts.W2 + servo.FIT
    outer = wall + servo.WALL
    for name, (x, y) in zip(seat_names(joint), sts.BOTTOM_HOLES[:2], strict=True):
        sign = np.sign(y)

        def block(xs, ys, zs, sign=sign):
            return span(xs, tuple(sign * v for v in ys), zs)

        # Fit inside the case width. The remaining step permits 0.2 mm
        # lateral play in the sleeve and 0.2 mm at the end of the tail.
        pocket = block((5.7, 16 + PLAY), (7.8, wall), (FACE, REAR))
        lip = union(
            block((6, 10.7), (8.05, sts.W2), (FACE, REAR)),
            block((6, 16), (servo.LIP_Y, sts.W2), (FACE, REAR)),
        )
        seat = lip - cyl(servo.M2["clear"], 100, "z", (x, y, 0)) - cyl(2 * servo.TAB_CLEAR_R, 100)
        # Extend the root up into the existing wall. The 4.6 mm passage
        # receives a 4 mm pan head and keeps it clear of the fixed shoulder.
        ledge = union(
            block((5, 10.8), (8.05, outer), (LEDGE, FACE)),
            block((5, 17.8), (servo.LIP_Y, outer), (LEDGE, FACE)),
            block((5, 17.8), (wall, outer), (LEDGE, REAR + 1)),
        )
        ledge -= cyl(servo.PAN_HEAD + 0.6, 100, "z", (x, y, 0))
        ledge -= cyl(2 * servo.HUB_R, 100)
        local = union(local - pocket, ledge)
        parts[name] = transform(seat, matrix)
    return transform(local, matrix), parts


def _screws(host, matrices):
    """Classify actual M2 heads in the local frame, including the mirrored case."""
    for _, item, joint in _fasteners([host]):
        if not item.name.endswith("(servo case)"):
            continue
        if item.link != host.link or joint not in JOINTS:
            raise ValueError("unexpected torso fastener")
        head, axis, sign, _ = shaft(item.solid, 3, 40)
        x, y, z, _ = np.linalg.inv(matrices[joint]) @ np.r_[head, 1]
        if z > 0:
            role = "outward"
        elif np.isclose(x, sts.BOTTOM_HOLES[0][0]):
            role = "bench"
        elif np.isclose(x, sts.BOTTOM_HOLES[-1][0]):
            role = "inside"
        else:
            raise ValueError("unknown torso rear hole")
        yield item, joint, role, head, axis, sign


def bench_heads(host, parts, matrices):
    """Pairs of head coordinates and bench-only prints for the staged shaft audit."""
    result = []
    for _, joint, role, head, _, _ in _screws(host, matrices):
        if role == "bench":
            result.append((head, union(*(parts[k] for k in seat_names(joint)))))
    if len(result) != 6:
        raise ValueError("expected six pre-fitted torso screws")
    return result


def driver_path(head, axis, sign, inside, *, grip=10):
    """Bound screw and driver from outside to seated in the torso link frame.

    On the inner side, present the screw 16 mm above its final position.
    Shoulders come through the front window and drop 9 mm. Reach the neck
    from the back below the switch and lift 42 mm. Include the full sweep
    of each rigid segment and the complete axial stroke. The seated
    screw already fills the shank path under its head.
    """
    diameter, height = PAN[2]
    offset = np.eye(3)[axis] * sign
    start = 16 if inside else 80
    end = 28  # overall tool length, 9 mm bare shaft followed by 19 mm of grip

    def rod(d, z0, z1):
        return cyl(d, z1 - z0, "xyz"[axis], head + offset * ((z0 + z1) / 2))

    axial = union(rod(diameter, -height, start + 9), rod(grip, 9, start + end))
    if not inside:
        return axial, None
    if axis == 1:
        bend, entry = np.array([0, 0, 9]), np.array([100, 0, 0])
    elif axis == 2 and sign == -1:
        bend, entry = np.array([0, 0, -42]), np.array([-60, 0, 0])
    else:
        raise ValueError("unexpected torso driver axis")
    loaded = (
        rod(2, start - height - 5, start - height),
        rod(diameter, start - height, start),
        rod(3, start, start + 9),
        rod(grip, start + 9, start + end),
    )
    sweeps = []
    for part in loaded:
        at_bend = part.translate(bend)
        sweeps.extend((hull(part, at_bend), hull(at_bend, at_bend.translate(entry))))
    return axial, union(*sweeps)


def trial(host, parts, matrices):
    """Check each complete pre-assembly against the other two installed cases."""
    screws = list(_screws(host, matrices))
    motors = {j: transform(sts.servo(), matrices[j]) for j in JOINTS}
    fixtures = union(*parts.values(), *motors.values())
    results = {}
    for joint in JOINTS:
        own = [(it, role) for it, j, role, *_ in screws if j == joint]
        seats = [parts[k] for k in seat_names(joint)]
        held = [it.solid for it, role in own if role == "bench"]
        if len(held) != 2:
            raise ValueError("missing bench screws")
        fixed = union(
            *(
                p
                for k, p in parts.items()
                if k not in seat_names(joint) and not k.startswith(joint)
            ),
            *(motor for j, motor in motors.items() if j != joint),
            *(it.solid for it, j, *_ in screws if j != joint),
        )
        entry = drive_sweep(replace(host, solid=fixed), joint)
        inv = np.linalg.inv(matrices[joint])
        local = transform(fixed, inv)
        volume = entry.swept_mm3
        # Extrude each silhouette from its lowest point. This is conservative
        # for stepped screw heads and exact for the constant-thickness seats.
        for part in seats + held:
            item = transform(part, inv)
            z = item.bounding_box()[2]
            path = item.project().extrude(local.bounding_box()[5] + 1 - z).translate((0, 0, z))
            volume += overlap_mm3(local, path)
        if volume > 0.001:
            raise ValueError(f"{joint}: obstructed pre-assembled case")
        results[joint] = dict(prefit_sweep_mm3=volume)

    for item, joint, role, head, axis, sign in screws:
        if role == "bench":
            fixed = [motors[joint], *(parts[k] for k in seat_names(joint))]
            fixed.extend(
                it.solid for it, j, r, *_ in screws if j == joint and r == role and it is not item
            )
        else:
            fixed = [fixtures, *(it.solid for it, *_ in screws if it is not item)]
        axial, transfer = driver_path(head, axis, sign, role == "inside")
        if any(overlap_mm3(obj, axial) > 0.001 for obj in fixed):
            raise ValueError(f"{joint}: blocked {role} M2 driver at {head}")
        row = results[joint]
        row[role] = row.get(role, 0) + 1
        if transfer is not None:
            gap = min(obj.min_gap(transfer, 10) for obj in fixed)
            if not np.isfinite(gap) or gap < 0.5:
                raise ValueError(f"{joint}: inadequate side-entry clearance at {head}")
            row["transfer_gap_mm"] = min(gap, row.get("transfer_gap_mm", gap))
    return results
