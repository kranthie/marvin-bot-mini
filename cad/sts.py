"""The Feetech STS servo as built, in its servo frame (cad/layout.py), for the joints that mount it
by its faces (cad/servo.py's sleeve, drive and follower plates).

Both models share the case: the STS3250 (aluminium, C001) and STS3215 drawings in Feetech's
product specifications (STS3250 A/0 2024-01-16, STS3215 A/0 2020-04-10) give the outline, and
the heights the drawings leave out (the raised end, the label covers, the horns' faces) are
measured off the SO-ARM100 project's STS3215 model (Apache-2.0), which agrees with the drawings
within 0.2 mm where they overlap. Nothing of that model is copied; these are boxes and discs.

The frame: origin on the shaft axis at the case's top face beside the shaft, z out of the drive
horn, x along the case's length (the shaft is 12.5 mm from the case's centre, 10.1 mm from its
end), y = z x x. The case is two blocks: beside the shaft 29 mm deep (z -29..0); from 6 mm
past the shaft on, outside 11 mm round it, 32 mm (z -30.3..1.75), with label covers standing
higher still on both faces. Its eight mounting holes are tapped M2 (the STS3250) or take PA2.0
self-tappers (the STS3215): four in each face, 20.5 mm apart across it. Its two bus sockets
(5264-type, three pins) face out of the bottom face side by side, 11.5-16.5 mm from the shaft;
the plugs stand 4.7 mm proud of it (PLUG).

The drive horn (25 teeth) carries four M3 tapped holes on a 14 mm circle, its face 4.86 mm above
the top face. On the bottom face the follower horn turns freely on a 6 mm boss on the shaft
axis, held by an M3 screw into the boss whose head stands 0.45 mm proud of the horn's face; its
face 3.55 mm below the bottom face, with four M3 holes on a 14 mm circle as well. The horn
holes are drawn on the case's axes: a 25-tooth spline lets a horn go on within 7.2° of that,
and the servo's zero offset takes up the rest (docs/assembly.md).
"""

from __future__ import annotations

import manifold3d as mf

from .layout import CASE_D, CASE_W, CASE_X, HORN_Z
from .lib import circle2, cyl, plate, rect2, span, union

# the outline, the depth beside the shaft and the drive horn's face: actuators.yaml's shape
X0, X1 = CASE_X
W2 = CASE_W / 2
LOW_Z = (-CASE_D, 0.0)  # the case beside the shaft
HIGH_Z = (-30.3, 1.75)  # the rest of it
HIGH_X, HIGH_R = 6.0, 11.0  # the raised part: past x 6, outside 11 mm round the shaft
TOP_LABEL = dict(x=(10.5, 34.5), y=6.8, z=2.9)  # the label covers' footprints and heights
BOTTOM_LABEL = dict(x=(19.0, 30.5), y=9.0, z=-32.1)

HORN_D = 19.95
HORN_T = 2.5  # its flange (an 11 mm hub under it to the case)
REAR_Z = -32.55  # the follower horn's face
REAR_T = 2.1
REAR_HEAD = dict(d=5.5, h=0.45)  # the follower's centre screw head, proud of its face
HORN_PCD = 14.0
HORN_HOLES = [(7.0, 0.0), (0.0, 7.0), (-7.0, 0.0), (0.0, -7.0)]

HOLE_Y = 10.25
TOP_HOLES = [(x, s * HOLE_Y) for x in (8.3, 28.9) for s in (-1, 1)]
BOTTOM_HOLES = [(x, s * HOLE_Y) for x in (8.4, 32.9) for s in (-1, 1)]

PLUG = dict(x=(11.5, 16.5), y=8.9, z=(-34.0, -27.3))  # the two plugs, side by side
LEAD = dict(w=4.2, t=1.8)  # a lead's three wires side by side, as they leave a plug


def _raised(c: float = 0.0) -> mf.CrossSection:
    return rect2(HIGH_X - c, X1 + c, -W2 - c, W2 + c) - circle2(2 * (HIGH_R - c))


def body(c: float = 0.0) -> mf.Manifold:
    """The case (with `c` added all round), label covers included."""
    low = span((X0 - c, X1 + c), (-W2 - c, W2 + c), (LOW_Z[0] - c, LOW_Z[1] + c))
    high = plate(_raised(c), "z", HIGH_Z[0] - c, HIGH_Z[1] - HIGH_Z[0] + 2 * c)
    t, b = TOP_LABEL, BOTTOM_LABEL
    labels = union(
        span((t["x"][0] - c, t["x"][1] + c), (-t["y"] - c, t["y"] + c), (0.0, t["z"] + c)),
        span((b["x"][0] - c, b["x"][1] + c), (-b["y"] - c, b["y"] + c), (b["z"] - c, 0.0)),
    )
    return union(low, high, labels)


def horns(c: float = 0.0) -> mf.Manifold:
    """Both horns and the follower's screw head (with `c` added all round)."""
    d = HORN_D + 2 * c
    drive = union(
        cyl(d, HORN_T + 2 * c, "z", (0, 0, HORN_Z - HORN_T / 2)),
        cyl(11.0 + 2 * c, HORN_Z, "z", (0, 0, HORN_Z / 2)),
    )
    rear = union(
        cyl(d, REAR_T + 2 * c, "z", (0, 0, REAR_Z + REAR_T / 2)),
        cyl(9.6 + 2 * c, LOW_Z[0] - REAR_Z, "z", (0, 0, (LOW_Z[0] + REAR_Z) / 2)),
        cyl(
            REAR_HEAD["d"] + 2 * c, REAR_HEAD["h"] + 2 * c, "z", (0, 0, REAR_Z - REAR_HEAD["h"] / 2)
        ),
    )
    return union(drive, rear)


def plugs(c: float = 0.0) -> mf.Manifold:
    """The two bus plugs in their sockets (with `c` added all round)."""
    p = PLUG
    return span(
        (p["x"][0] - c, p["x"][1] + c), (-p["y"] - c, p["y"] + c), (p["z"][0] - c, p["z"][1])
    )


def servo(c: float = 0.0) -> mf.Manifold:
    """Everything that is the servo's: case, horns and plugs (a keepout with c > 0)."""
    return union(body(c), horns(c), plugs(c))
