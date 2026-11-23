"""Servo mounting features, drawn in a servo's frame (cad/layout.py) and placed by its matrix.

Every joint is built from the same three features, so the whole robot shares one language:

- `cradle`: on the link carrying the case, a printed cup round it: two side walls, two end
  walls and (optionally) a floor, open on the horn side. Two M2 screws through each end wall go
  into the case's mounting holes; the far end wall is notched for the case's two bus
  connectors. Lightening windows in the side walls. With `idler`, a boss on the floor's outside,
  on the shaft axis, takes an M3 heat-set insert: the pin the far side of the joint turns on.
- `horn_plate`: on the link the joint drives, a plate on the horn's face: four M2 screws in
  counterbores into the horn, and a hole over the horn's centre screw.
- `idler_plate`: the same link's plate on the far side, with a 683 bearing (3 x 7 x 3) pressed
  in from the cradle's side onto a lip, 0.5 mm below the plate's face, turning on an M3 x 6
  button head screw into the cradle's insert. The screw clamps only the bearing's inner race,
  between 3 x 5 x 0.5 mm shim washers (one in that recess against the boss, two under the
  head, which sits in a counterbore below the lip), so neither the head nor the boss touches
  the outer race or the plate turning round it. A joint with both plates is a yoke, carried on
  both sides; one with only the horn plate hangs off the servo's own bearing.

The horn hole pattern and the case's mounting holes are taken from the datasheet outline and
are to be checked against a servo before printing (docs/assembly.md).
"""

from __future__ import annotations

import math

import manifold3d as mf

from .layout import CASE_D, CASE_W, CASE_X, HORN_Z, Servo
from .lib import box, circle2, cyl, hull2, plate, rect2, rounded, span, transform, union

WALL = 2.4  # cradle side walls and floor
END = 4.0  # cradle end walls: the case levers on them under torque (python -m cad.fea)
END_LIGHT = 3.0  # the STS3215s' (arms, waist, neck), at 60% of the STS3250's stall torque
FIT = 0.2  # clearance between a case and its cradle
T = 3.0  # horn and idler plates
UNDER_HEAD = 3.2  # mm of plate under a horn screw's head at most (an M2 x 6 into the horn)
CASE_UNDER_HEAD = 3.0  # and of end wall under a case screw's head (an M2 x 6 into the case)
GAP = 1.0  # between a cradle's floor and the idler plate (the insert boss's height)
SHIM = 0.5  # a 3 x 5 x 0.5 mm shim washer: the bearing sits this far below the plate's face
LIP, LIP_D = 0.8, 5.4  # the lip under the bearing's outer race (its land is about 6 mm across)
HEAD_ROOM = 6.6  # the counterbore under the lip that the pin's head turns clear in
HORN_D = 20.0  # the round horn's diameter
HEAD_H = 2.0  # an M2 socket head's height
HORN_PCD, HORN_SCREWS = 14.0, 4  # its screw circle (to check against the horn)
EAR_Y, EAR_Z = 7.0, -15.0  # the case's mounting holes in its end faces (to check)
CONN_W, CONN_H = 14.0, 9.0  # the notch for the bus connectors in the far end wall (round-cornered)

X0, X1 = CASE_X
W2 = CASE_W / 2
IDLER_Z = -CASE_D - WALL - GAP  # the idler plate's top face

M2 = dict(clear=2.4, head=4.2, head_h=1.8, insert_d=3.2, insert_l=3.0)
M3 = dict(clear=3.4, head=6.0, head_h=2.2, insert_d=4.0, insert_l=3.0)
BEARING = dict(od=7.0, id=3.0, w=3.0)


def case(clear: float = 0.0) -> mf.Manifold:
    """The servo itself (with `clear` added all round): case, spline and horn."""
    c = clear
    body = span((X0 - c, X1 + c), (-W2 - c, W2 + c), (-CASE_D - c, c))
    horn = cyl(HORN_D + 2 * c, HORN_Z, "z", (0, 0, HORN_Z / 2))
    return union(body, horn)


def cradle(
    floor: bool = True, idler: bool = False, top: float = -1.5, end: float = END
) -> tuple[mf.Manifold, dict]:
    """The cup round a case (servo frame) and the hardware it takes."""
    w = WALL
    z0 = -CASE_D - (w if floor else 0)
    e = end
    outer = span((X0 - FIT - e, X1 + FIT + e), (-W2 - FIT - w, W2 + FIT + w), (z0, top))
    cup = outer - span((X0 - FIT, X1 + FIT), (-W2 - FIT, W2 + FIT), (-CASE_D - FIT, 50))
    # lightening windows in the side walls, between the end walls
    win = rounded(rect2(X0 + 8, X1 - 8, -CASE_D + 6, top - 5), 3.0)
    cup = cup - plate(win, "y", -50, 100)
    # the connectors' notch in the far end wall, from the floor up
    notch = rounded(rect2(-CONN_W / 2, CONN_W / 2, z0 - 8, -CASE_D + CONN_H), 3.0)
    cup = cup - plate(notch, "x", X1 - 1, e + 6)
    hw = {"M2 x 6 screw (servo case)": 4}
    # two screws at each end; at the far end above the connectors' notch
    # counterbored where the wall is thicker than CASE_UNDER_HEAD, so the screw reaches as far
    # into the case and its head stands less proud of the wall
    cb = max(0.0, e - CASE_UNDER_HEAD)
    for xe, z, s in ((X0 - FIT - e / 2, EAR_Z, -1), (X1 + FIT + e / 2, -CASE_D + CONN_H + 4, 1)):
        for y in (-EAR_Y, EAR_Y):
            cup = cup - cyl(M2["clear"], e + 4, "x", (xe, y, z))
            if cb:
                cup = cup - cyl(M2["head"], 2 * cb, "x", (xe + s * e / 2, y, z))
    if idler:
        boss = cyl(7.0, GAP, "z", (0, 0, z0 - GAP / 2))
        cup = union(cup, boss) - cyl(M3["insert_d"], 2 * (w + GAP), "z", (0, 0, z0))
        hw["M3 x 3 heat-set insert"] = 1
    return cup, hw


def arm_outline(r: float, reach: list[tuple[float, float, float]]) -> mf.CrossSection:
    """A plate's outline round the shaft axis: a disc of radius r, hulled with each
    (u, v, half-width) point it must reach (servo-frame x, y)."""
    pieces = [circle2(2 * r)]
    for u, v, hw in reach:
        pieces.append(circle2(2 * hw, (u, v)))
    return hull2(*pieces)


def horn_counterbore(t: float) -> float:
    """A horn screw's counterbore in a plate t thick: deep enough that an M2 x 6 still reaches
    the horn through a thick plate, the head flush where the plate leaves 2 mm under it, and
    1.2 mm of plate under the head at least."""
    return min(t - 1.2, max(HEAD_H, t - UNDER_HEAD))


def horn_plate(outline: mf.CrossSection, t: float = T) -> tuple[mf.Manifold, dict]:
    """A plate on the horn's face (servo frame), with its screw holes."""
    p = plate(outline, "z", HORN_Z, t)
    p = p - cyl(6.0, 3 * t, "z", (0, 0, HORN_Z))  # over the horn's centre screw

    for k in range(HORN_SCREWS):
        a = math.radians(45 + 360 * k / HORN_SCREWS)
        x, y = HORN_PCD / 2 * math.cos(a), HORN_PCD / 2 * math.sin(a)
        p = p - cyl(M2["clear"], 3 * t, "z", (x, y, HORN_Z))
        cb = horn_counterbore(t)
        p = p - cyl(M2["head"], 2 * cb, "z", (x, y, HORN_Z + t))
    return p, {"M2 x 6 screw (horn)": HORN_SCREWS}


def idler_plate(outline: mf.CrossSection, t: float = T) -> tuple[mf.Manifold, dict]:
    """The far-side plate (servo frame): a 683 bearing pressed into it on the shaft axis, SHIM
    below its top face, on a lip; under the lip, room for the pin's head and shims."""
    w = BEARING["w"]
    top = IDLER_Z - SHIM  # the bearing's top face
    floor = top - w - LIP  # the lip's underside
    p = plate(outline, "z", IDLER_Z - t, t)
    if floor < IDLER_Z - t:  # a thin plate: the lip hangs below it
        p = union(p, plate(circle2(BEARING["od"] + 2), "z", floor, IDLER_Z - t - floor + 0.5))
    p = p - cyl(BEARING["od"] + 0.05, 2 * (IDLER_Z - top + w) + 2, "z", (0, 0, IDLER_Z + 1))
    p = p - cyl(LIP_D, 4 * t, "z", (0, 0, IDLER_Z))
    if floor > IDLER_Z - t:
        p = p - cyl(HEAD_ROOM, 2 * (floor - IDLER_Z + t), "z", (0, 0, IDLER_Z - t))
    hw = {"683ZZ bearing (3 x 7 x 3)": 1, "M3 x 6 button head screw (idler pin)": 1}
    hw["3 x 5 x 0.5 mm shim washer"] = 3
    return p, hw


# The drawn hardware of each feature (servo frame): (name, solid, grown, stays[, access]), where
# `stays` marks an item that stays with the cradle's link (an idler's pin, shims and inner race)
# and `access` is the room a screwdriver needs, cut from the part.


def cradle_items(idler: bool = False, end: float = END) -> list:
    """The screws through a cradle's end walls into the case, and the idler pin's insert."""
    from . import hardware as h  # noqa: PLC0415

    out = []
    cb = max(0.0, end - CASE_UNDER_HEAD)
    for x, n, z in (
        (X0 - FIT - end + cb, (1, 0, 0), EAR_Z),
        (X1 + FIT + end - cb, (-1, 0, 0), -CASE_D + CONN_H + 4),
    ):
        for y in (-EAR_Y, EAR_Y):
            p = (x, y, z)
            out.append(
                (
                    "M2 x 6 screw (servo case)",
                    h.screw(2.0, 6.0, p, n),
                    h.screw(2.0, 6.0, p, n, 0.1),
                    False,
                    case_access(x, n, y, z, end),
                )
            )
    if idler:
        z = -CASE_D - WALL - GAP  # the boss's face: the insert goes in from there
        ins = h.insert(3.0, 3.0, (0, 0, z), (0, 0, 1))
        out.append(("M3 x 3 heat-set insert", ins, None, False))
    return out


# A screw's access: its clearance hole and, from its head's seat out, its counterbore carried on
# ACCESS mm, room for the head and a ball-end hex key's tip, cut from its own part through any
# feature over it (a feature further out, such as the computer's standoff under the shoulder
# pitch cradles, leaves room for the key at an angle). Drawn with the same cylinders as the holes
# they extend, so the cuts meet them face to face, not in slivers.
ACCESS = 8.0


def case_access(x: float, n, y: float, z: float, end: float) -> mf.Manifold:
    """For a case screw whose head's seat is at x on its end wall, the shank running along n."""
    out = -n[0]  # the way out of the wall
    xc = x + n[0] * (end / 2 - max(0.0, end - CASE_UNDER_HEAD))  # the wall's middle
    hole = cyl(M2["clear"], end + 4, "x", (xc, y, z))
    return union(hole, cyl(M2["head"], ACCESS, "x", (x + out * ACCESS / 2, y, z)))


def horn_access(p, t: float) -> mf.Manifold:
    """For a horn screw whose head's seat is at p, in a plate t thick."""
    x, y, seat = p
    hole = cyl(M2["clear"], 3 * t, "z", (x, y, HORN_Z))
    return union(hole, cyl(M2["head"], ACCESS, "z", (x, y, seat + ACCESS / 2)))


def horn_items(t: float = T) -> list:
    """The screws through a horn plate t thick into the horn, seated in their counterbores."""
    from . import hardware as h  # noqa: PLC0415

    out = []
    cb = horn_counterbore(t)
    for k in range(HORN_SCREWS):
        a = math.radians(45 + 360 * k / HORN_SCREWS)
        p = (HORN_PCD / 2 * math.cos(a), HORN_PCD / 2 * math.sin(a), HORN_Z + t - cb)
        n = (0, 0, -1)
        screws = h.screw(2.0, 6.0, p, n), h.screw(2.0, 6.0, p, n, 0.1)
        out.append(("M2 x 6 screw (horn)", *screws, False, horn_access(p, t)))
    return out


def idler_items(t: float = T) -> list:
    """An idler plate's 683 on its lip, the M3 x 6 pin up through it into the cradle's insert,
    and the shims either side of the inner race: one on the boss, two under the head."""
    from . import hardware as h  # noqa: PLC0415

    w = BEARING["w"]
    z = IDLER_Z - SHIM - w  # the bearing's underside
    up = (0, 0, 1)
    inner, outer = h.bearing_683((0, 0, z), up)
    g_inner, g_outer = h.bearing_683((0, 0, z), up, 0.1)
    # the plate's room round them (a feature added over the plate, such as a gusset, must not
    # fill it): the bearing's seat, the lip's hole and the head's counterbore under the lip
    room = union(
        cyl(BEARING["od"] + 0.05, w + SHIM, "z", (0, 0, IDLER_Z - (w + SHIM) / 2)),
        cyl(LIP_D, 2 * LIP + 1, "z", (0, 0, z)),
        cyl(HEAD_ROOM, 12.0, "z", (0, 0, z - LIP - 6.0)),
    )
    out = [
        ("683ZZ bearing (3 x 7 x 3)", outer, g_outer, False, room),
        ("683ZZ bearing (3 x 7 x 3), inner race", inner, g_inner, True),
    ]
    for z0 in (IDLER_Z - SHIM, z - SHIM, z - 2 * SHIM):
        out.append(
            (
                "3 x 5 x 0.5 mm shim washer",
                h.shim((0, 0, z0), up),
                h.shim((0, 0, z0), up, 0.1),
                True,
            )
        )
    pin = (0, 0, z - 2 * SHIM)
    out.append(
        (
            "M3 x 6 button head screw (idler pin)",
            h.screw(3.0, 6.0, pin, up, button=True),
            h.screw(3.0, 6.0, pin, up, 0.1, button=True),
            True,
        )
    )
    return out


def place(s: Servo, m: mf.Manifold) -> mf.Manifold:
    return transform(m, s.M)


def keepout(s: Servo, clear: float = 0.6) -> mf.Manifold:
    """The servo's room in world coordinates: a part of another link must stay out of it."""
    return place(s, case(clear))


def notch_box(s: Servo, x, y, z) -> mf.Manifold:
    return place(s, span(x, y, z))


__all__ = [
    "box",
    "cradle",
    "horn_plate",
    "idler_plate",
    "cradle_items",
    "horn_items",
    "idler_items",
    "arm_outline",
    "case",
    "place",
    "keepout",
    "rect2",
]
