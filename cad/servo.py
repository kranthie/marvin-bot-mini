"""Servo mounting features, drawn in a servo's frame (cad/layout.py) and placed by its matrix.

Every joint is built from the same three features, round the servo as built (cad/sts.py), so
the whole robot shares one language:

- `sleeve`: on the link carrying the case, a printed band round its sides and ends, open at both
  faces for the horns and the bus plugs, with tabs over the case's tapped holes: four pan head
  M2 screws into the top face (the drive horn's) and four into the bottom face. A joint whose
  link turns close over the top face (a yaw joint's floor with a skirt) leaves the top tabs off.
- `drive`: on the link the joint drives, a plate on the drive horn: four M3 button heads in
  counterbores into the horn, a hole over the horn's centre screw.
- `follower`: the same link's plate on the far side, on the follower horn, the servo's own
  second bearing (the horn turns on a boss of the case), with four M3 button heads into it.

Both plates stand off their horns on a hub just over the horn's size, so a plate clears the tabs'
screw heads and the label covers as it turns over the case; the follower plate by default stands
far enough off to clear the plugs and their leads too. A joint with both plates is a yoke,
carried on both sides; one with only the drive plate hangs off the servo's own bearings.

The figures are Feetech's drawings' and an open model's (cad/sts.py); the horns' screw holes are
to be checked against a servo before printing (docs/assembly.md).
"""

from __future__ import annotations

import manifold3d as mf

from . import sts
from .layout import Servo
from .lib import box, cyl, plate, rect2, rounded, span, transform, union

WALL = 2.4  # sleeve side walls
END = 4.0  # sleeve end walls: the case levers on them under torque (python -m cad.fea)
END_LIGHT = 3.0  # the STS3215s' (arms, waist, neck), at 60% of the STS3250's stall torque
FIT = 0.2  # clearance between a case and its sleeve
T = 3.0  # drive and follower plates
TAB_T = 2.2  # the sleeve's lips under a case screw's head
LIP_THICK = 3.2  # a thicker lip where a stall torque needs it, the heads in counterbores
LIP_Y = 9.3  # the lips' inner edge: clear of the plugs (8.9) and the bottom label cover (9.0)
TAB_CLEAR_R = 11.3  # the tabs stay this far from the shaft: the plates' hubs turn inside it
HUB_R = 10.7  # the plates' hubs: just over the horns' 19.95 mm
DRIVE_Z = 6.6  # the drive plate's underside, 1 mm over the top tabs' screw heads
FOLLOW_Z = -36.8  # the follower plate's face, 1 mm past the plugs' leads
FOLLOW_Z_NEAR = -35.1  # where the plate never turns over the plugs: 1 mm past the tabs' heads
UNDER_M3 = 1.2  # plate left under a horn screw's head, at least
HEAD_SINK = 1.8  # an M3 button head's counterbore: its 1.65 mm head, 0.15 below the face
PAN_HEAD = 4.0  # an M2 pan head's diameter
WALL_TOP_LOW = -1.5  # a sleeve's walls without top tabs: under the case's top face

M2 = dict(clear=2.4, head=4.2, head_h=1.8)
M3 = dict(clear=3.4, head=6.0, head_h=2.2)


def case(clear: float = 0.0) -> mf.Manifold:
    """The servo itself (with `clear` added all round): case, horns and plugs."""
    return sts.servo(clear)


def sleeve(
    end: float = END,
    top: bool = True,
    bottom: bool = True,
    near: float | None = None,
    lip: float = TAB_T,
    lips: bool = True,
) -> tuple[mf.Manifold, dict]:
    """The sleeve round a case (servo frame) and the hardware it takes: a pan head screw into
    each of the case's tapped holes, through tabs off the side walls, on the top face, the
    bottom face or both. `near`: the end wall beside the shaft, if thinner than the far one; `lip`:
    the bottom lip's thickness (over TAB_T, its heads sit in counterbores); without `lips`, the tabs
    alone."""
    w, f = WALL, FIT
    z0, z1 = sts.HIGH_Z
    n = end if near is None else near
    # without top tabs, the walls stop under the case's top face, as low as the link turning
    # over it may need (a skirt, a shell)
    zt = z1 if top else WALL_TOP_LOW
    outer = span((sts.X0 - f - n, sts.X1 + f + end), (-sts.W2 - f - w, sts.W2 + f + w), (z0, zt))
    m = outer - span((sts.X0 - f, sts.X1 + f), (-sts.W2 - f, sts.W2 + f), (-100, 100))
    win = rounded(rect2(sts.HIGH_X + 4, sts.X1 - 6, z0 + 5, zt - 5), 3.0)
    m = m - plate(win, "y", -50, 100)
    tabs = []
    for x, y, za in _holes(top, bottom):
        s = 1 if y > 0 else -1
        yi = abs(y) - 2.2
        zt = _lip_z(za == z1, lip)
        tabs.append(span((x - 2.3, x + 2.3), (s * yi, s * (sts.W2 + f + w)), zt))
        # and down (up) into the side wall it stands off
        zw = (zt[0] - 1.0, zt[1]) if za == z1 else (zt[0], zt[1] + 1.0)
        tabs.append(span((x - 2.3, x + 2.3), (s * (sts.W2 + f), s * (sts.W2 + f + w)), zw))
    # each face's tabs joined in a lip along both side walls, outside the plugs and the label
    # covers, from the raised part to the far end wall (python -m cad.fea: the tabs alone bent
    # at their roots under a stall torque)
    for face in ("top", "bottom"):
        if lips and ((face == "top" and top) or (face == "bottom" and bottom)):
            for s in (-1, 1):
                ys = (s * LIP_Y, s * (sts.W2 + f + w))
                zt = _lip_z(face == "top", lip)
                tabs.append(span((sts.HIGH_X, sts.X1 + f + end), ys, zt))
                zw = (zt[0] - 1.0, zt[1]) if face == "top" else (zt[0], zt[1] + 1.0)
                tabs.append(span((sts.HIGH_X, sts.X1 + f + end), (s * (sts.W2 + f), ys[1]), zw))
    if tabs:
        m = union(m, union(*tabs) - cyl(2 * TAB_CLEAR_R, 200, "z"))
    for x, y, za in _holes(top, bottom):
        m = m - cyl(M2["clear"], 200, "z", (x, y, 0))
        # each head in a counterbore, TAB_T of lip left under it
        seat = za + TAB_T if za == z1 else za
        if lip > TAB_T and za != z1:
            out = 1 if za == z1 else -1
            m = m - cyl(PAN_HEAD + 0.6, 2.0 * lip, "z", (x, y, seat + out * lip))
    return m, {"M2 x 5 pan head screw (servo case)": len(_holes(top, bottom))}


def _lip_z(top: bool, lip: float) -> tuple[float, float]:
    """A top or bottom lip's (and tab's) extent, out from the case's face: the top TAB_T, the
    bottom `lip`."""
    z0, z1 = sts.HIGH_Z
    return (z1, z1 + TAB_T) if top else (z0 - lip, z0)


def _holes(top: bool, bottom: bool) -> list[tuple[float, float, float]]:
    """The case holes a sleeve screws into: (x, y, the tab's underside)."""
    z0, z1 = sts.HIGH_Z
    out = [(x, y, z1) for x, y in sts.TOP_HOLES] if top else []
    return out + ([(x, y, z0 - TAB_T) for x, y in sts.BOTTOM_HOLES] if bottom else [])


def drive_plate(
    outline: mf.CrossSection, t: float = T, ts: float | None = None
) -> tuple[mf.Manifold, dict]:
    """A plate on the drive horn (servo frame): its hub on the horn's face, the plate over it,
    four M3 button heads in counterbores into the horn and a hole over its centre screw. The
    heads sit flush with the face of a plate `ts` thick (by default t): a thinner first piece
    of a plate a thicker piece covers leaves them to that one's counterbores."""
    ts = t if ts is None else ts
    p = union(
        cyl(2 * HUB_R, DRIVE_Z - sts.HORN_Z, "z", (0, 0, (sts.HORN_Z + DRIVE_Z) / 2)),
        plate(outline, "z", DRIVE_Z, t),
    )
    p = p - cyl(6.0, 100, "z")
    seat = drive_seat(ts)
    for x, y in sts.HORN_HOLES:
        p = p - cyl(M3["clear"], 100, "z", (x, y, 0))
        p = p - cyl(M3["head"] + 0.4, 100, "z", (x, y, seat + 50))
    return p, {drive_name(ts): 4}


def drive_seat(ts: float) -> float:
    """A drive screw's head seat in a plate ts thick: the button head flush with its face, at
    least UNDER_M3 of plate under it."""
    return DRIVE_Z + max(UNDER_M3, ts - HEAD_SINK)


def drive_screw(ts: float) -> float:
    """The drive screws' length: the longest stock length that stops 0.5 mm above the case's
    face under the horn."""
    return max(n for n in (6.0, 8.0, 10.0, 12.0) if drive_seat(ts) - n >= 0.5)


def drive_name(ts: float) -> str:
    return f"M3 x {drive_screw(ts):.0f} button head screw (drive horn)"


def follower_plate(
    outline: mf.CrossSection, t: float = T, z: float = FOLLOW_Z
) -> tuple[mf.Manifold, dict]:
    """A plate on the follower horn (servo frame): its hub on the horn's face, recessed over the
    horn's centre screw head, the plate beyond it from z, four M3 button heads into the horn."""
    hub = cyl(2 * HUB_R, sts.REAR_Z - z, "z", (0, 0, (sts.REAR_Z + z) / 2))
    p = union(hub, plate(outline, "z", z - t, t))
    p = p - cyl(sts.REAR_HEAD["d"] + 1.0, 2 * (sts.REAR_HEAD["h"] + 0.55), "z", (0, 0, sts.REAR_Z))
    for x, y in sts.HORN_HOLES:
        p = p - cyl(M3["clear"], 100, "z", (x, y, 0))
        p = p - cyl(M3["head"] + 0.4, 2 * (t - UNDER_M3), "z", (x, y, z - t))
    return p, {f"M3 x {follower_screw(z):.0f} button head screw (follower horn)": 4}


def follower_screw(z: float) -> float:
    """The follower horn's screws' length for a plate from z: the longest stock length through
    UNDER_M3 of plate and the hub that stops 0.5 mm short of the case."""
    seat = z - UNDER_M3
    return max(n for n in (5.0, 6.0, 8.0, 10.0) if seat + n <= sts.LOW_Z[0] - 0.5)


# The drawn hardware of each feature (servo frame): (name, solid, grown, stays, access), where
# `access` is the room a screwdriver needs, cut from the part. Drawn with the same cylinders as
# the holes they extend, so the cuts meet them face to face, not in slivers.
ACCESS = 8.0


def sleeve_items(top: bool = True, bottom: bool = True) -> list:
    """The pan heads through the sleeve's tabs into the case's faces."""
    from . import hardware as h  # noqa: PLC0415

    out = []
    z1 = sts.HIGH_Z[1]
    for x, y, za in _holes(top, bottom):
        up = za == z1  # a top tab: the head on it, the screw down into the case
        z, n = (za + TAB_T, (0, 0, -1)) if up else (za, (0, 0, 1))
        p = (x, y, z)
        room = union(
            cyl(M2["clear"], 2 * TAB_T + 2, "z", (x, y, z)),
            cyl(PAN_HEAD + 0.6, 2 * ACCESS, "z", (x, y, z - n[2] * ACCESS)),
        )
        name = "M2 x 5 pan head screw (servo case)"
        screws = h.screw(2.0, 5.0, p, n, pan=True), h.screw(2.0, 5.0, p, n, 0.1, pan=True)
        out.append((name, *screws, False, room))
    return out


def _horn_screws(name: str, z: float, n, length: float) -> list:
    from . import hardware as h  # noqa: PLC0415

    out = []
    for x, y in sts.HORN_HOLES:
        p = (x, y, z)
        room = union(
            cyl(M3["clear"], 40, "z", (x, y, z)),
            cyl(M3["head"] + 0.4, 2 * ACCESS, "z", (x, y, z - n[2] * ACCESS)),
        )
        screws = (
            h.screw(3.0, length, p, n, button=True),
            h.screw(3.0, length, p, n, 0.1, button=True),
        )
        out.append((name, *screws, False, room))
    return out


def drive_items(ts: float = T) -> list:
    """A drive plate's four M3 button heads into the horn, seated in their counterbores."""
    return _horn_screws(drive_name(ts), drive_seat(ts), (0, 0, -1), drive_screw(ts))


def follower_items(z: float = FOLLOW_Z) -> list:
    """The follower plate's four M3 button heads into the follower horn."""
    n = follower_screw(z)
    name = f"M3 x {n:.0f} button head screw (follower horn)"
    return _horn_screws(name, z - UNDER_M3, (0, 0, 1), n)


def place(s: Servo, m: mf.Manifold) -> mf.Manifold:
    return transform(m, s.M)


def body(s: Servo, clear: float = 0.0) -> mf.Manifold:
    """Servo s as drawn (case, horns and plugs), in world coordinates."""
    return place(s, case(clear))


def keepout(s: Servo, clear: float = 0.6) -> mf.Manifold:
    """The servo's room in world coordinates: a part of another link must stay out of it."""
    return body(s, clear)


def notch_box(s: Servo, x, y, z) -> mf.Manifold:
    return place(s, span(x, y, z))


__all__ = [
    "box",
    "sleeve",
    "drive_plate",
    "follower_plate",
    "sleeve_items",
    "drive_items",
    "follower_items",
    "case",
    "place",
    "body",
    "keepout",
    "rect2",
]
