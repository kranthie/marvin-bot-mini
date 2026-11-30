"""The printed frame: one part per link, built from the servo features in cad/servo.py.

Drawn in the world frame at the zero pose (mm, left side and centre; cad/layout.py), moved into
each link's frame at the end. Every joint is a sleeve on one side and a drive plate (and, where
the joint is carried on both sides, a follower plate) on the other, so the robot shares one set
of details: 3 mm plates with 4 mm rounded corners on hubs over the horns, 2.4 mm sleeve walls,
lightening windows with 3 mm corners, M2 pan heads into the servos' cases, M3 button heads into
their horns.

Load-carrying leg and hip parts are nylon-carbon; the arms, torso and head PETG.

Wiring: each servo's plugs stand out of its sleeve's open bottom face, beside the shaft. Each
lead is routed along the frame and held in printed clips, with slots where it passes a wall
(cad/wiring.py, description/harness_routes.yaml; parts(wiring=False) leaves them off); some parts
also carry pairs of cable-tie slots either side of a joint. cad/harness.py gives the lengths.
"""

from __future__ import annotations

from dataclasses import replace

import manifold3d as mf
import numpy as np

from . import hardware, sts
from . import servo as sv
from .hardware import Hw, Item
from .layout import JOINTS, ORIGIN, RANGES, SERVOS, to_link
from .lib import (
    BIG,
    Part,
    box,
    circle2,
    cyl,
    half,
    hull,
    hull2,
    plate,
    poly,
    rbox,
    rect2,
    rounded,
    span,
    transform,
    union,
    windowed,
)

T = sv.T
HUB_R = 26.0  # mm, the torso's thick hub round the waist horn
SKIRT_R = 10.0  # mm, the inside of a drive plate's skirt: it merges with the plate's hub
T_LEG = 4.0  # the legs' horn and idler plates: they carry the landing and the servos' stall torque


def S(j: str):
    return SERVOS[j]


def local_uv(s, p_world) -> tuple[float, float]:
    """A world point's (x, y) in a servo's frame: where a plate on that servo must reach."""
    q = np.linalg.solve(s.M, np.r_[np.asarray(p_world, float), 1.0])
    return float(q[0]), float(q[1])


def outline(s, r: float, reach: list, round_r: float = 4.0):
    """A plate outline round servo s's shaft: a disc of radius r hulled with circles of given
    radius at world points [(point, radius)]."""
    pieces = [circle2(2 * r)]
    for p, rr in reach:
        pieces.append(circle2(2 * rr, local_uv(s, p)))
    return rounded(hull2(*pieces), round_r)


def tie_slots(at, normal: str, along: str, gap: float = 7.0):
    """A pair of 2.2 x 4.2 cable-tie slots through a plate (normal along `normal`), `gap` apart
    along `along`, centred at world point `at`: where a service loop is tied."""
    cuts = []
    for s in (-1, 1):
        c = np.array(at, float)
        c["xyz".index(along)] += s * gap / 2
        size = [4.2, 4.2, 4.2]
        size["xyz".index(along)] = 2.2
        size["xyz".index(normal)] = 20
        cuts.append(box(size, c))
    return union(*cuts)


def add_hw(*ds) -> dict:
    return Hw.merged(*ds)


# The contact patches of the part being built (world, zero pose): where it meets each servo, for
# the stress check (cad/fea.py). Each part function starts with begin() and ends with ifaces().
_IF: list = []
# and the hardware it takes, drawn: {(feature, joint): [Item, world]}, a later plate on the same
# horn (a thicker piece) replacing the earlier one's screws, as its counterbores seat them
_HW: dict = {}
# and the plates' parts round their own horns, which finish() adds back after the keepouts' cut
_HUBS: list = []


def begin():
    _IF.clear()
    _HW.clear()
    _HUBS.clear()


def _items(key, j, entries, into: str = ""):
    s = S(j)
    out = []
    for name, m, g, stays, *a in entries:
        grown = None if g is None else sv.place(s, g)
        room = sv.place(s, a[0]) if a else None
        out.append(Item(name, sv.place(s, m), grown, into, s.link if stays else "", room))
    _HW[key] = out


def _patch(j, kind, role, s, centre_s, axis, r0=0.0, r1=0.0, span=(-1.0, 1.0)):
    _IF.append(
        dict(
            joint=j,
            kind=kind,
            role=role,
            centre=[float(v) for v in s.at(centre_s)],
            axis=[float(v) for v in axis],
            r0=r0,
            r1=r1,
            span=list(span),
        )
    )


def mirror_items(feature: str, j: str):
    """The right side's copy of a left feature's hardware on a centre part."""
    r = j.replace("left_", "right_", 1)
    _HW[(feature, r)] = [
        replace(it.moved(lambda m: m.mirror([0, 1, 0])), into=r) for it in _HW[(feature, j)]
    ]


def ifaces(link: str) -> dict:
    """The patches recorded since begin(), in the link's frame."""
    from .layout import ORIGIN

    o = ORIGIN[link]
    items = [it for v in _HW.values() for it in v]
    return {
        "ifaces": [
            dict(i, centre=[c - oo for c, oo in zip(i["centre"], o, strict=True)]) for i in _IF
        ],
        "hardware": [_to_link(it, it.link or link) for it in items],
    }


def _to_link(it: Item, link: str) -> Item:
    """A drawn item (world, zero pose) in its link's frame."""
    out = it.moved(lambda m: to_link(m, link))
    out.link = link
    return out


def sleeve(j, top=True, bottom=True, record=True, near=None, lip=sv.TAB_T):
    """Servo j's sleeve and its hardware (servo.sleeve's tabs on its top face, bottom face or
    both); `record=False` for a copy used only to cut by (its patches and hardware not recorded
    on the part being built)."""
    s = S(j)
    end = sv.END if s.model == "STS3250" else sv.END_LIGHT
    # the tabs joined in lips on the STS3250s; the STS3215s' tabs alone (60% of the torque)
    c, hw = sv.sleeve(
        end=end, top=top, bottom=bottom, near=near, lip=lip, lips=s.model == "STS3250"
    )
    if not record:
        return sv.place(s, c), hw
    _items(("sleeve", j), j, sv.sleeve_items(top, bottom), into=j)
    # the case is held by the screws through the tabs into its faces
    for x, y, za in sv._holes(top, bottom):
        zc = za + sv.TAB_T / 2
        h = sv.TAB_T / 2
        _patch(j, "cyl", "case", s, (x, y, zc), s.axis_w, r1=sv.M2["clear"] / 2, span=(-h, h))
    # and bears on the sleeve's walls: their inner faces (the case is far stiffer than a print)
    zc = (sts.HIGH_Z[0] + sts.HIGH_Z[1]) / 2
    for ys in (-1, 1):
        _patch(
            j,
            "face",
            "case",
            s,
            ((sts.X0 + sts.X1) / 2, ys * (sts.W2 + sv.FIT), zc),
            s.M[:3, 1],
            r1=12.0,
        )
    for xe in (sts.X0 - sv.FIT, sts.X1 + sv.FIT):
        _patch(j, "face", "case", s, (xe, 0, zc), s.M[:3, 0], r1=12.0)
    return sv.place(s, c), hw


def drive(j, r, reach, t=T, record=True, ts=None):
    """A plate on servo j's drive horn; `record=False` for a second, thicker piece of the same
    plate. The screws seat flush in a plate `ts` thick (by default t): give both pieces the
    thicker one's."""
    s = S(j)
    p, hw = sv.drive_plate(outline(s, r, reach), t, ts)
    if record:
        _HUBS.append(sv.place(s, p ^ cyl(2 * sv.HUB_R + 2.0, 200.0, "z")))
        _patch(j, "face", "horn", s, (0, 0, sts.HORN_Z), s.axis_w, r0=3.0, r1=sts.HORN_D / 2)
        _items(("drive", j), j, sv.drive_items(t if ts is None else ts), into=j)
    return sv.place(s, p), hw


def skirt(j, r, reach, gap=1.0):
    """A skirt under a drive plate (same outline), down from the plate to `gap` above the case's
    label cover, merging with the plate's hub: the plate's depth where a moment across it bends
    it round the horn. Only over a sleeve without top tabs."""
    s = S(j)
    cs = outline(s, r, reach) - circle2(2 * SKIRT_R)
    z = sts.TOP_LABEL["z"] + gap
    return sv.place(s, plate(cs, "z", z, sv.DRIVE_Z - z + 0.5))


def follower(j, r, reach, t=T, z=sv.FOLLOW_Z):
    """A plate on servo j's follower horn, its face at z (servo frame): FOLLOW_Z clears the
    plugs and leads, FOLLOW_Z_NEAR only the tabs' screw heads."""
    s = S(j)
    p, hw = sv.follower_plate(outline(s, r, reach), t, z)
    _HUBS.append(sv.place(s, p ^ cyl(2 * sv.HUB_R + 2.0, 200.0, "z")))
    _items(("follower", j), j, sv.follower_items(z), into=j)
    # the follower horn turns on the case's boss: it takes no torque about its axis
    _patch(j, "face", "bearing", s, (0, 0, sts.REAR_Z), s.axis_w, r0=4.0, r1=sts.HORN_D / 2)
    return sv.place(s, p), hw


def swept(m, joint: str, clear: float = 1.0, step: float = 3.0, child: bool = False):
    """Where a part on a joint's parent link goes in its child link's frame (world axes, the
    joint at its zero pose) as the joint turns through its range, grown by about `clear`; with
    `child`, where a part on the child link goes in the parent's frame."""
    j = JOINTS[joint]
    lo, hi = RANGES[joint] if child else [-q for q in reversed(RANGES[joint])]
    pivot = ORIGIN[j["child"]]
    axis = np.asarray(j["axis"], float)
    grown = union(*[m.translate(list(clear * d)) for d in np.vstack([np.eye(3), -np.eye(3)])])
    out = []
    for q in np.arange(lo, hi + step / 2, step):
        R = np.eye(4)
        c, s = np.cos(np.radians(q)), np.sin(np.radians(q))
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        R[:3, :3] = np.eye(3) + s * k + (1 - c) * k @ k
        R[:3, 3] = pivot - R[:3, :3] @ pivot
        out.append(transform(grown, R))
    return union(*out)


def finish(m, keepouts, keep=()):
    """The part clear of the servos near it, then its own sleeves added back whole (the
    keepouts' clearance would otherwise thin their walls round their own servos), and its
    plates' hubs, which bear on their horns' faces."""
    for k in keepouts:
        m = m - k
    keep = [*keep, *_HUBS]
    m = union(m, *keep) if keep else m
    # less any sliver a keepout cut off on its own (a plate's edge past another servo)
    return union(*[q for q in m.decompose() if q.volume() > 50.0])


# ------------------------------------------------------------------------------- pelvis


def pelvis() -> Part:
    # the hip roll bracket's swing, which the gussets below the pelvis keep clear of
    hrb = hip_roll_bracket()
    leg = swept(hrb.solid.translate(list(ORIGIN[hrb.link])), "left_hip_roll", child=True)
    begin()
    w, hip = S("waist_yaw"), S("left_hip_roll")
    c_w, hw_w = sleeve("waist_yaw", top=False)
    c_l, hw_l = sleeve("left_hip_roll")
    c_r = c_l.mirror([0, 1, 0])
    mirror_items("sleeve", "left_hip_roll")
    # the deck joins the three sleeves at their tops; open round the waist horn
    deck_cs = rounded(rect2(-56.0, 14.0, -60.0, 60.0), 6.0)
    # 6 mm, so it overlaps the hip roll sleeves' top end walls all through
    deck = plate(windowed(deck_cs, 14.0, 4.0), "z", 31.7, 6.0)
    deck = union(deck, plate(rounded(rect2(-40.0, 14.0, -18.0, 18.0), 4.0), "z", 31.7, 6.0))
    # a front plate for the IMU and the leg bus adapters, between the legs' swing
    front = plate(windowed(rounded(rect2(-14.0, 14.0, -4.0, 31.0), 4.0), 6.0), "x", 13.7, 2.6)
    rib = span((-34.0, 14.0), (-1.5, 1.5), (16.0, 34.7))
    # front and back walls across the hips, above the hip roll horns and idlers: with the deck,
    # a box that carries a landing's moments from one hip to the other and to the waist
    # (python -m cad.fea; the sleeves hanging from the deck alone bent at their tops)
    walls = union(
        span((-26.2, -21.2), (-60.0, 60.0), (12.5, 37.7)),
        span((-26.2, -21.2), (-30.0, 30.0), (3.0, 12.5)),
        # below, between the waist sleeve and the hip roll sleeves, the hip loads' way to the
        # waist: a channel (two walls and a floor), not one wall
        span((-37.0, -19.2), (-31.0, 31.0), (3.0, 6.0)),
        span((-37.0, -33.0), (-31.0, 31.0), (3.0, 12.5)),
        span((-28.2, -19.2), (-31.0, 31.0), (3.0, 12.5)),
        span((-53.0, -48.0), (-60.0, 60.0), (12.5, 37.7)),
    )
    # gussets under the channel, down the hip roll sleeves' inner walls
    gusset = plate(poly([(13.0, 3.0), (31.0, -15.0), (31.0, 3.0)]), "x", -37.0, 17.8)
    # and the waist sleeve's sides thickened, with fillets where the channel's front wall meets
    # them: the sides carry the hips' loads to the waist servo's screws in the sleeve's ends
    fillet = plate(poly([(-19.5, 14.0), (-3.0, 14.0), (-19.5, 20.0)]), "z", 3.8, 18.0)
    pad = span((-37.35, 14.35), (14.0, 17.4), (3.8, 32.0))  # up into the deck
    # and a rib in front of the front wall along each hip roll sleeve's inner wall, which ends
    # flush with the wall's face (python -m cad.fea: a landing peaked in that corner)
    rib_f = span((-21.7, -18.9), (25.0, 30.2), (12.5, 37.7))
    gusset = union(gusset, fillet, pad, rib_f) - leg
    gusset = union(gusset, gusset.mirror([0, 1, 0]))
    m = union(c_w, c_l, c_r, deck, front, rib, walls, gusset)
    m = finish(
        m, [sv.keepout(w), sv.keepout(hip), sv.keepout(hip).mirror([0, 1, 0])], keep=[c_w, c_l, c_r]
    )
    # the deck clear above the waist servo's case, under its horn: the torso's screws' tips
    m = m - sv.place(w, cyl(23.0, 6.0, "z", (0, 0, 3.0)))
    m = m - tie_slots((-10, 0, 33.2), "z", "x") - tie_slots((-30, 22, 33.2), "z", "x")
    m = m - tie_slots((-30, -22, 33.2), "z", "x")
    hw = add_hw(hw_w, hw_l, hw_l)
    return Part("pelvis", "pelvis", "pa_cf", to_link(m, "pelvis"), "leg_frame", hardware=hw, step=1)


# --------------------------------------------------------------------------------- legs


def hip_roll_bracket() -> Part:
    begin()
    h, p = S("left_hip_roll"), S("left_hip_pitch")
    below = (-30.0, 45.0, -23.0)
    hp_c, hw1 = sleeve("left_hip_pitch")
    hn, hw2 = drive(
        "left_hip_roll",
        12.0,
        [((-14.6, 45, -22.6), 12.0), ((-14.6, 31, -14.0), 2.0), ((-14.6, 59, -14.0), 2.0)]
        + [((-14.6, 31, 14.0), 2.0), ((-14.6, 59, 14.0), 2.0)],
        5.0,  # it carries the leg: as thick as the room to the hip pitch servo allows
    )
    idl, hw3 = follower("left_hip_roll", 11.0, [((-58.8, 45, -22.6), 12.0)], T_LEG)
    bridge = span((-60.3, -12.1), (33.0, 57.0), (-25.1, -22.1))
    bridge = bridge - span((-50, -20), (37.0, 53.0), (-30, -20))  # lightening slot
    m = union(hp_c, hn, idl, bridge)
    m = finish(m, [sv.keepout(h), sv.keepout(p)], keep=[hp_c])
    # its far end wall rounded off 38 mm from the hip pitch axis: the hip pitch bracket's floor
    # swings past it (it met the corners from 60 to 120 degrees of hip flexion)
    x0 = sts.X1 + sv.FIT
    end = sv.place(p, span((x0, x0 + 10), (-50, 50), (-50, 10)))
    m = m - (end - sv.place(p, cyl(76.0, 200.0, "z")))
    m = m - tie_slots(below, "z", "y", 8.0)
    return Part(
        "left_hip_roll_bracket",
        "left_hip_roll_link",
        "pa_cf",
        to_link(m, "left_hip_roll_link"),
        "leg_frame",
        hardware=add_hw(hw1, hw2, hw3),
        step=2,
    )


def hip_pitch_bracket() -> Part:
    begin()
    p, y = S("left_hip_pitch"), S("left_hip_yaw")
    reach = [((0, 45, -37.0), 8.0), ((-14, 45, -43), 2.0), ((14, 45, -43), 2.0)]
    hn, hw1 = drive("left_hip_pitch", 12.0, reach, T_LEG)
    idl, hw2 = follower("left_hip_pitch", 14.0, reach, T_LEG + 1.0)  # the hip yaw's stall torque
    # the floor reaches the arms across its width (narrow necks there broke under a landing),
    # and is 6 mm where the hip pitch sleeve leaves room for it as the hip turns (at 4 mm it bent
    # round the hip yaw horn under a landing)
    pts = [((x, y, -42.5), 3.0) for x in (-12.0, 12.0) for y in (26.0, 67.0)]
    floor, hw3 = drive("left_hip_yaw", 14.0, pts, T_LEG)
    thick, _ = drive("left_hip_yaw", 14.0, pts, 6.0, record=False, ts=T_LEG)
    pitch_sleeve = sleeve("left_hip_pitch", record=False)[0]
    floor = union(floor, thick - swept(pitch_sleeve, "left_hip_pitch"))
    # and a skirt below it round the horn: the depth a landing's fore-aft moment bends the
    # floor across
    m = union(hn, idl, floor, skirt("left_hip_yaw", 14.0, pts))
    m = finish(m, [sv.keepout(p), sv.keepout(y)])
    return Part(
        "left_hip_pitch_bracket",
        "left_hip_pitch_link",
        "pa_cf",
        to_link(m, "left_hip_pitch_link"),
        "leg_frame",
        hardware=add_hw(hw1, hw2, hw3),
        step=3,
    )


def thigh() -> Part:
    begin()
    y, k = S("left_hip_yaw"), S("left_knee")
    c_y, hw1 = sleeve("left_hip_yaw", top=False)
    c_k, hw2 = sleeve("left_knee")
    web = span((-15.0, 13.7), (29.0, 58.5), (-84.0, -81.0))
    # a back spine carrying the leg bus down to the knee, with its tie slots
    spine = plate(rounded(rect2(30.0, 58.5, -132.0, -52.0), 3.0), "x", -16.5, 2.4)
    m = union(c_y, c_k, web, spine)
    m = finish(m, [sv.keepout(y), sv.keepout(k)], keep=[c_y, c_k])
    m = m - tie_slots((-15.3, 44, -60), "x", "y") - tie_slots((-15.3, 44, -100), "x", "y")
    return Part(
        "left_thigh",
        "left_thigh_link",
        "pa_cf",
        to_link(m, "left_thigh_link"),
        "leg_frame",
        hardware=add_hw(hw1, hw2),
        step=4,
    )


def shin() -> Part:
    begin()
    k, a = S("left_knee"), S("left_ankle_pitch")
    reach = [((0, 45, -212.0), 13.0)]
    hn, hw1 = drive("left_knee", 12.0, reach, T_LEG)
    idl, hw2 = follower("left_knee", 12.0, reach, T_LEG)
    # (a thin end wall beside the shaft: the foot's follower plate passes under it)
    c_a, hw3 = sleeve("left_ankle_pitch", near=1.6)
    webs = union(
        span((10.0, 14.9), (19.2, 68.8), (-216.0, -204.0)),
        span((-16.9, -10.0), (19.2, 68.8), (-216.0, -204.0)),  # the ankle's stall torque
    )
    # the shin's front face: a plate between the two arms, below the knee's swing
    face = plate(windowed(rounded(rect2(26.0, 66.0, -205.0, -150.0), 4.0), 7.0), "x", 11.0, 2.4)
    m = union(hn, idl, c_a, webs, face)
    m = finish(m, [sv.keepout(k), sv.keepout(a)], keep=[c_a])
    m = m - tie_slots((12.2, 46, -160), "x", "y")
    return Part(
        "left_shin",
        "left_shin_link",
        "pa_cf",
        to_link(m, "left_shin_link"),
        "leg_frame",
        hardware=add_hw(hw1, hw2, hw3),
        step=5,
    )


def ankle_bracket() -> Part:
    begin()
    a, r = S("left_ankle_pitch"), S("left_ankle_roll")
    reach = [((32.0, 45, -262.0), 13.5)]  # its lower edge clear of the foot rolling
    hn, hw1 = drive("left_ankle_pitch", 12.0, reach, T_LEG)
    idl, hw2 = follower("left_ankle_pitch", 12.0, reach, T_LEG)
    # a thick bottom lip: the roll's stall torque bent a 2.2 mm one at the far end (cad.fea)
    c_r, hw3 = sleeve("left_ankle_roll", lip=sv.LIP_THICK)
    web = span((18.0, 40.0), (19.6, 33.0), (-275.4, -248.0))
    m = union(hn, idl, c_r, web)
    m = finish(m, [sv.keepout(a), sv.keepout(r)], keep=[c_r])
    return Part(
        "left_ankle_bracket",
        "left_ankle_link",
        "pa_cf",
        to_link(m, "left_ankle_link"),
        "leg_frame",
        hardware=add_hw(hw1, hw2, hw3),
        step=6,
    )


SOLE_Z = -290.0  # the sole, below the ankle pitch axis by robot.yaml's ankle_height


def foot() -> Part:
    begin()
    r = S("left_ankle_roll")
    z0 = SOLE_Z + 2.0  # on the 2 mm TPU sole
    cs = rounded(rect2(-38.0, 62.0, 17.5, 72.5), 8.0)
    # a 6 mm plate with ribs under the lugs and along the foot: a landing's three body weights go
    # from the sole into the two lugs (python -m cad.fea; the first 4 mm plate broke there)
    base = plate(windowed(cs, 11.0, 5.0), "z", z0, 6.0)
    # (the side ribs stop short of the stretch under the roll servo, which they'd meet rolling)
    ribs = union(
        plate(rect2(-38.0, 62.0, 43.5, 46.5), "z", z0, 8.0),
        plate(rounded(rect2(-30.0, 14.0, 43.5, 46.5), 1.4), "z", z0, 12.0),  # deeper behind the lug
        *[plate(rect2(-38.0, 12.0, y - 1.5, y + 1.5), "z", z0, 8.0) for y in (31.0, 59.0)],
        plate(rect2(12.0, 18.0, 17.5, 72.5), "z", z0, 8.0),
        plate(rect2(56.0, 61.0, 30.0, 60.0), "z", z0, 8.0),
    )
    reach = [((0, 45, z0 + 6.0), 1.0), ((0, 30.0, z0 + 6.0), 5.0), ((0, 64.0, z0 + 6.0), 5.0)]
    hn, hw1 = drive("left_ankle_roll", 12.0, reach, T_LEG)
    # (its plate never turns over the plugs: it stands off only past the tabs' heads)
    idl, hw2 = follower("left_ankle_roll", 10.0, reach, T_LEG, sv.FOLLOW_Z_NEAR)
    # gussets from the ribs up the idler lug's back, where a landing bent it off the plate; the
    # deep middle one in two, either side of the idler pin's way in
    gussets = union(
        *[
            plate(poly([(-2.0, z0 + 8.0), (15.0, z0 + 8.0), (15.0, z0 + 22.0)]), "y", y - 1.5, 3.0)
            for y in (31.0, 59.0)
        ],
        *[
            plate(poly([(-30.0, z0 + 6.0), (15.0, z0 + 6.0), (15.0, z0 + 27.0)]), "y", y - 1.5, 3.0)
            for y in (40.0, 50.0)
        ],
    )
    m = union(base, ribs, gussets, hn, idl)
    # bevel the plate's outer top edge under the roll servo, so it clears the case as the foot
    # rolls (robot.yaml: ankle roll +-15°)
    cut = hull(
        span((15.0, 57.0), (59.0, 59.1), (z0 + 6.0, z0 + 8.1)),
        span((15.0, 57.0), (72.4, 72.5), (z0 + 2.2, z0 + 8.1)),
        span((15.0, 57.0), (72.4, 80.0), (z0 + 8.0, z0 + 10.0)),
    )
    m = m - cut
    # and the cross rib's outer top corner, under the roll servo sleeve's thick lip
    m = m - span((16.8, 18.5), (50.0, 73.0), (z0 + 6.6, z0 + 8.1))
    m = finish(m, [sv.keepout(r)])
    return Part(
        "left_foot",
        "left_foot_link",
        "pa_cf",
        to_link(m, "left_foot_link"),
        "leg_frame",
        hardware=add_hw(hw1, hw2),
        step=7,
    )


def foot_sole() -> Part:
    cs = rounded(rect2(-38.0, 62.0, 17.5, 72.5), 8.0)
    m = plate(cs, "z", SOLE_Z, 2.0)
    return Part(
        "left_foot_sole",
        "left_foot_link",
        "tpu",
        to_link(m, "left_foot_link"),
        "leg_frame",
        notes="glued to the foot",
        step=7,
    )


# -------------------------------------------------------------------------------- torso

TORSO_SIDE_Y = 51.0  # inner face of the side frames at the chest, round the shoulder pitch servos
WAIST_SIDE_Y = 41.5  # inner face of the side frames below the chest: the computer stands on end
FLARE_Z = (140.0, 166.0)  # the side frames step out from the waist to the chest between these
MID_X = -11.6  # the middle plate's back face (2 mm thick): the battery's bay behind it
BACK_X = -46.6  # the back plate's outer face: 12.6 mm further back than before, so the e-stop fits
# flush with the back shell (decisions 2026-11-30)
COMPUTER = ((-7.0, 30.0), (-40.5, 40.5), (49.0, 150.0))  # on end: 79 across, 100 tall
# The carrier board's four mounting holes (y, z): 86 x 58 mm apart, 4.1 mm in from the camera
# connectors' edge (up, towards the head) and the edge opposite the ports (the ports' edge on the
# left, +y, 16.9 mm from the holes). Scaled off NVIDIA's carrier board specification
# (SP-11324-001, figure 4-1), which does not dimension them: measure them on the board.
COMPUTER_HOLES = ((-36.4, 21.6), (59.4, 145.4))
PORT_RIM = 3.0  # the rim on the left side frame's strip in front of the ports' cut-out, outside
BATTERY = ((-31.5, -11.6), (-30.0, 30.0), (66.0, 136.0))  # behind the middle plate, 4 mm under
# the e-stop's contact block
STRAP_W = 14.0  # the battery straps' slots: for 1/2 in (12.7 mm) hook-and-loop ties
# The e-stop: a 22 mm mushroom switch (latching, twist to release) out of the back, its panel
# flush with the back shell. Behind its panel it takes 42 mm: a 40 mm square base, then a 30 x
# 29 mm contact block. The block runs in over the battery, under the neck servo (39 mm between
# them); the base sits in a shallow pod on the back plate, behind the neck servo.
ESTOP_Z = 154.0  # its axis (world z, at y = 0)
ESTOP_FACE = -54.0  # the pod's face, the switch's 3 mm panel (it takes up to 6), in the shell
ESTOP_HEAD = 30.5  # the head stands this far out of the panel
ESTOP_BASE = 41.5  # the pod's cavity round the base, open into the torso: the base goes in
# from inside, then the contact block clips onto it
POD = (23.25, 23.25)  # the pod's half width and half height: 2.5 mm walls
BEZEL = 50.0  # the pod's face: a round bezel through the back shell, flush with it
SHELL_T = 1.4  # the back shell, the bezel's depth (cad/shells.py SKIN)
# The carry handle (back_handle): a grip across the back above the e-stop, on two posts bolted
# to the back plate's edges from inside. It stands far enough out that the robot lying on its
# back rests on the grip and its hips, the e-stop's head clear of the floor (decisions
# 2026-11-30); the grip is round, 16 mm across, with 43 mm behind it for the fingers.
HANDLE_Z = 196.0  # the grip's and posts' centre line
HANDLE_Y = 46.0  # the posts' centre lines
HANDLE_X = -105.0  # the grip's centre line
HANDLE_SEC = (8.0, 8.0)  # the grip's and posts' half thickness (x or y) and half height (z)
HANDLE_PAD = ((38.0, 54.0), (183.0, 211.0), 4.5)  # each pad's y and z, and its thickness
HANDLE_SCREWS = ((48.5, 189.0), (48.5, 205.0))  # (y, z), into inserts in the pads
# The power board (fuses, relay, terminal strip, the upper bus adapter) on a plate in the chest,
# above the computer and in front of the shoulder servos, between the side frames
POWER_PLATE_X = 16.5  # the plate's back face, 2.5 mm thick
POWER_BOARD = ((19.0, 40.0), (-30.0, 30.0), (152.0, 186.0))  # what it carries, in front of it


def torso() -> Part:
    begin()
    w, n, sp = S("waist_yaw"), S("neck_yaw"), S("left_shoulder_pitch")
    # an 8 mm hub round the waist horn, with a skirt over the pelvis's deck: an arm's stall
    # torque reaches the waist horn through the floor (at 3 mm it bent round the horn)
    reach = [((x, y, 43), 4.0) for x in (24.0, -30.0) for y in (40.0, -40.0)]
    floor, hw1 = drive("waist_yaw", 14.0, reach, ts=8.0)
    hub, _ = drive("waist_yaw", HUB_R, [], 8.0, record=False)
    floor = union(
        floor,
        hub,
        skirt("waist_yaw", HUB_R, [], 0.6),
        plate(
            rounded(rect2(BACK_X, 28.0, -WAIST_SIDE_Y - 3, WAIST_SIDE_Y + 3), 6.0), "z", 42.0, 3.0
        ),
    )
    floor = floor - plate(rounded(rect2(-26.0, -12.0, -40.0, 40.0), 4.0), "z", 40.0, 10.0)
    # the front edge slants back above the chest, inside the shell's bevelled front corners
    side_cs = rounded(
        poly([(BACK_X, 42.0), (28.0, 42.0), (28.0, 150.0), (8.0, 212.0), (BACK_X, 212.0)]), 6.0
    )
    side_cs = side_cs - rounded(
        rect2(-24.0, 12.0, 56.0, 132.0), 4.0
    )  # wide edges: the waist is narrow
    # narrow at the waist, round the computer; out at the chest, round the shoulder servos;
    # a flare between
    z0, z1 = FLARE_Z
    low = side_cs ^ rect2(-BIG, BIG, -BIG, z0)
    high = side_cs ^ rect2(-BIG, BIG, z1, BIG)
    side = union(
        plate(low, "y", WAIST_SIDE_Y, 3.0),
        plate(high, "y", TORSO_SIDE_Y, 3.0),
        hull(
            plate(side_cs ^ rect2(-BIG, BIG, z0 - 1.0, z0), "y", WAIST_SIDE_Y, 3.0),
            plate(side_cs ^ rect2(-BIG, BIG, z1, z1 + 1.0), "y", TORSO_SIDE_Y, 3.0),
        ),
    )
    # the computer's ports face the left side frame (+y): a cut-out the plugs go through, from
    # the DC jack at the top to the USB-C at the bottom, past the stacked USB ports' plugs; in
    # front of the middle plate, whose joints to the side frame carry an arm's torque
    # (its front corner at the bottom cut back 10 mm: only the USB-C plug, close to the board,
    # passes there, and the strip's stress peaked in the corner)
    ports_cs = poly([(-7.0, 50.0), (8.5, 50.0), (18.5, 60.0), (18.5, 150.0), (-7.0, 150.0)])
    ports = plate(rounded(ports_cs, 4.0), "y", WAIST_SIDE_Y - 1.0, 16.0)
    # the 9.5 mm strip in front of the cut-out carries an arm's torque down to the floor: a rim
    # outside thickens it to 6 mm (at 3 mm it read SF 1.3, with the rim 2.1; 7.5 mm or the rim
    # carried on under the cut-out did no better), short of the chamfered corner
    rim = span((18.5, 25.0), (WAIST_SIDE_Y + 3.0, WAIST_SIDE_Y + 3.0 + PORT_RIM), (42.0, 150.0))
    sides = union(union(side, rim) - ports, side.mirror([0, 1, 0]))
    top_cs = poly(
        [(BACK_X, -54.0), (8.0, -54.0), (28.0, -34.0), (28.0, 34.0), (8.0, 54.0), (BACK_X, 54.0)]
    )
    top = plate(windowed(rounded(top_cs, 6.0), 9.0), "z", 209.0, 2.5)
    wo, to = WAIST_SIDE_Y + 3, TORSO_SIDE_Y + 3
    back_out = poly(
        [
            (-wo, 42.0),
            (wo, 42.0),
            (wo, z0),
            (to, z1),
            (to, 212.0),
            (-to, 212.0),
            (-to, z1),
            (-wo, z0),
        ]
    )
    back_out = rounded(back_out, 6.0)
    back = plate(windowed(back_out, 9.0), "x", BACK_X, 2.5)
    # the e-stop's pod on a band across the back plate's window
    ez, (pw, ph) = ESTOP_Z, POD
    band = back_out ^ rect2(-BIG, BIG, ez - ph, ez + ph)
    back = union(back, plate(band, "x", BACK_X, 2.5))
    # the pod behind the shell, its face a round bezel through it
    fx = ESTOP_FACE + SHELL_T + 0.1
    pod = rbox((BACK_X + 1.0 - fx, 2 * pw, 2 * ph), ((fx + BACK_X + 1.0) / 2, 0, ez), 3.0, "x")
    pod = union(pod, cyl(BEZEL, fx + 0.5 - ESTOP_FACE, "x", ((ESTOP_FACE + fx + 0.5) / 2, 0, ez)))
    # the power board's plate, its ends in the side frames where they flare out to the chest
    fy = WAIST_SIDE_Y + (151.0 - z0) / (z1 - z0) * (TORSO_SIDE_Y - WAIST_SIDE_Y) + 1.0
    ty = TORSO_SIDE_Y + 1.0
    power_cs = poly([(-fy, 151.0), (fy, 151.0), (ty, z1), (ty, 176.0), (-ty, 176.0), (-ty, z1)])
    for yy in np.arange(-30.0, 31.0, 10.0):  # holes on a 10 mm grid: perfboard, ties, blocks
        for zz in (157.0, 167.0):
            power_cs = power_cs - circle2(3.2, (yy, zz))
    power = plate(power_cs, "x", POWER_PLATE_X, 2.5)
    # the middle plate: the computer stands on end on four standoffs in front of it, the
    # battery is strapped behind it; set back clear of the shoulder pitch sleeves' lower screws'
    # heads
    mid_cs = rounded(rect2(-WAIST_SIDE_Y, WAIST_SIDE_Y, 45.0, 150.0), 4.0)
    mid = plate(mid_cs - rounded(rect2(-26.0, 26.0, 64.0, 134.0), 6.0), "x", MID_X, 2.0)
    so = (MID_X + 2.0 - 2.5) / 2, -2.5 - MID_X - 2.0  # the standoffs' centre and length
    standoffs = union(
        *[
            cyl(6.0, so[1], "x", (so[0], yy, zz)) - cyl(2.2, so[1] + 1.5, "x", (so[0], yy, zz))
            for yy in COMPUTER_HOLES[0]
            for zz in COMPUTER_HOLES[1]
        ]
    )
    c_n, hw2 = sleeve("neck_yaw", top=False)
    c_sl, hw3 = sleeve("left_shoulder_pitch")
    c_sr = c_sl.mirror([0, 1, 0])
    mirror_items("sleeve", "left_shoulder_pitch")
    # the floor under the computer as deep as the room under it allows, side frame to side frame:
    # with the back plate and the middle plate it carries an arm's stall torque from the side
    # frames to the waist hub, bending front to back (python -m cad.fea; ribs left inside corners)
    deep = span((-7.0, 28.0), (-WAIST_SIDE_Y - 1.0, WAIST_SIDE_Y + 1.0), (42.0, 48.5))
    m = union(floor, deep, sides, top, back, mid, standoffs, c_n, c_sl, c_sr, pod, power)
    # the pod's cavity round the switch's base, and its panel's 22.3 mm hole with the key notch
    b = ESTOP_BASE / 2
    m = m - span((ESTOP_FACE + 3.0, BACK_X + 3.0), (-b, b), (ez - b, ez + b))
    m = m - cyl(22.3, 10.0, "x", (ESTOP_FACE + 2.0, 0, ez))
    m = m - span((ESTOP_FACE - 1.0, ESTOP_FACE + 5.0), (-1.6, 1.6), (ez, ez + 12.1))
    # the handle's screws through the back plate's edges, into its pads
    for sy in (1, -1):
        for yy, zz in HANDLE_SCREWS:
            m = m - cyl(2.4, 6.0, "x", (BACK_X + 1.25, sy * yy, zz))
    # the waist's outer corners chamfered 3 mm, inside the belly shell's cut corners
    wo = WAIST_SIDE_Y + 3.0
    for sy in (1, -1):
        for x0, sx in ((28.0, 1), (BACK_X, -1)):
            tri = [(x0 - sx * 3.0, wo + 0.1), (x0 + sx * 0.1, wo + 0.1), (x0 + sx * 0.1, wo - 3.0)]
            pts = [(x, sy * y, z) for x, y in tri for z in (30.0, z0)]
            m = m - mf.Manifold.hull_points(np.array(pts))
    m = finish(
        m,
        [
            sv.keepout(w),
            sv.keepout(n),
            sv.keepout(sp),
            sv.keepout(sp).mirror([0, 1, 0]),
            span(*COMPUTER),
        ],
        keep=[c_n, c_sl, c_sr],
    )
    # strap slots for the battery, inserts for the shell's screws
    for zz in (76.0, 120.0):
        dz = STRAP_W / 2
        m = m - span((MID_X - 1.5, MID_X + 3.5), (-36.0, -30.0), (zz - dz, zz + dz))
        m = m - span((MID_X - 1.5, MID_X + 3.5), (30.0, 36.0), (zz - dz, zz + dz))
    m = m - tie_slots((-20, 0, 210.5), "z", "y") - tie_slots((-20, 0, 43.5), "z", "y")
    hw = add_hw(
        hw1,
        hw2,
        hw3,
        hw3,
        {"M2.5 x 6 screw (computer)": 4, "hook-and-loop strap, 12.7 x 200 mm (battery)": 2},
    )
    return Part(
        "torso", "torso_link", "petg", to_link(m, "torso_link"), "torso_frame", hardware=hw, step=8
    )


# --------------------------------------------------------------------------------- arms


def shoulder_bracket() -> Part:
    begin()
    sp, sr = S("left_shoulder_pitch"), S("left_shoulder_roll")
    hn, hw1 = drive("left_shoulder_pitch", 13.0, [((-2, 70, 212.0), 12.0), ((-2, 70, 180.0), 12.0)])
    # (screwed by its bottom face only: the shoulder's cap covers its top, inside the yoke)
    c_r, hw2 = sleeve("left_shoulder_roll", top=False)
    web = span((-17.0, 12.0), (68.0, 81.0), (178.0, 214.0))
    web = web - span((-10, 5), (60, 90), (186, 206))
    m = union(hn, c_r, web)
    m = finish(m, [sv.keepout(sp), sv.keepout(sr)], keep=[c_r])
    return Part(
        "left_shoulder_bracket",
        "left_shoulder_pitch_link",
        "petg",
        to_link(m, "left_shoulder_pitch_link"),
        "arm_frame",
        hardware=add_hw(hw1, hw2),
        step=9,
    )


def shoulder_yoke() -> Part:
    begin()
    sr, sy = S("left_shoulder_roll"), S("left_shoulder_yaw")
    reach = [((0, 95, 165.0), 8.0), ((0, 81.5, 157.0), 1.0), ((0, 108.5, 157.0), 1.0)]
    hn, hw1 = drive("left_shoulder_roll", 12.0, reach)
    idl, hw2 = follower("left_shoulder_roll", 12.0, reach)
    # 5.5 mm: a hand catch with the arm out bent it round the shoulder yaw horn at 3 mm, and at
    # 5 mm read SF 2.1 once the robot reached 4.06 kg
    bottom, hw3 = drive(
        "left_shoulder_yaw", 13.0, [((17.0, 95, 157), 11.0), ((-20.0, 95, 157), 13.0)], 5.5
    )
    m = union(hn, idl, bottom)
    m = finish(m, [sv.keepout(sr), sv.keepout(sy)])
    return Part(
        "left_shoulder_yoke",
        "left_shoulder_roll_link",
        "petg",
        to_link(m, "left_shoulder_roll_link"),
        "arm_frame",
        hardware=add_hw(hw1, hw2, hw3),
        step=10,
    )


def upper_arm() -> Part:
    begin()
    y, e = S("left_shoulder_yaw"), S("left_elbow")
    c_y, hw1 = sleeve("left_shoulder_yaw")
    c_e, hw2 = sleeve("left_elbow")
    walls = union(
        plate(rounded(rect2(82.0, 108.0, 103.0, 120.0), 2.0), "x", 11.2, 2.5),
        plate(rounded(rect2(82.0, 108.0, 103.0, 120.0), 2.0), "x", -36.7, 2.5),
    )
    m = union(c_y, c_e, walls)
    m = finish(m, [sv.keepout(y), sv.keepout(e)], keep=[c_y, c_e])
    return Part(
        "left_upper_arm",
        "left_upper_arm_link",
        "petg",
        to_link(m, "left_upper_arm_link"),
        "arm_frame",
        hardware=add_hw(hw1, hw2),
        step=11,
    )


def forearm() -> Part:
    begin()
    e, wy = S("left_elbow"), S("left_wrist_yaw")
    reach = [((-2.0, 95, 47.0), 14.0)]
    hn, hw1 = drive("left_elbow", 12.0, reach)
    idl, hw2 = follower("left_elbow", 12.0, reach)
    c_w, hw3 = sleeve("left_wrist_yaw")
    webs = union(
        span((-12.0, 10.0), (108.0, 117.4), (40.0, 50.0)),
        span((-12.0, 10.0), (70.6, 82.0), (40.0, 50.0)),
    )
    m = union(hn, idl, c_w, webs)
    m = finish(m, [sv.keepout(e), sv.keepout(wy)], keep=[c_w])
    return Part(
        "left_forearm",
        "left_forearm_link",
        "petg",
        to_link(m, "left_forearm_link"),
        "arm_frame",
        hardware=add_hw(hw1, hw2, hw3),
        step=12,
    )


FINGER_Y = (87.0, 103.0)  # the fingers' width
TIP_Z = 10.0 - 80.0  # fingertips: robot.yaml's hand below the wrist's output face
JAW_Z = -57.0  # the moving jaw's bridge, clear of the gripper's sleeve as the jaw opens


def palm() -> Part:
    begin()
    wy, g = S("left_wrist_yaw"), S("left_gripper")
    top, hw1 = drive("left_wrist_yaw", 13.0, [((0, 80.5, 8.0), 13.0), ((0, 109.0, 8.0), 13.0)])
    c_g, hw2 = sleeve("left_gripper")
    pad = span((-14.0, 14.0), (78.0, 109.0), (5.5, 7.5))
    # the fixed jaw: from the sleeve's lower end down to the fingertip, its gripping face at x -1
    jaw = hull(
        rounded_box((-9.0, -1.0), FINGER_Y, (-46.0, -44.0)),
        rounded_box((-6.0, -1.0), (FINGER_Y[0] + 2, FINGER_Y[1] - 2), (TIP_Z, TIP_Z + 2)),
    )
    stem = span((-14.0, -1.0), (79.0, 108.0), (-47.0, -42.0))
    m = union(top, c_g, pad, jaw, stem)
    m = finish(m, [sv.keepout(wy), sv.keepout(g)], keep=[c_g])
    return Part(
        "left_palm",
        "left_palm_link",
        "petg_black",
        to_link(m, "left_palm_link"),
        "arm_frame",
        hardware=add_hw(hw1, hw2, {"TPU finger pad (glued)": 1}),
        step=13,
    )


def jaw() -> Part:
    begin()
    g = S("left_gripper")
    arm, hw1 = drive("left_gripper", 11.0, [((8.0, 110.0, JAW_Z + 3), 6.0)])
    bridge = span((1.0, 13.0), (FINGER_Y[0], 119.0), (JAW_Z, JAW_Z + 6))
    finger = hull(
        rounded_box((1.0, 9.0), FINGER_Y, (JAW_Z, JAW_Z + 2)),
        rounded_box((1.0, 6.0), (FINGER_Y[0] + 2, FINGER_Y[1] - 2), (TIP_Z, TIP_Z + 2)),
    )
    m = union(arm, bridge, finger)
    m = finish(m, [sv.keepout(g)])
    return Part(
        "left_jaw",
        "left_jaw_link",
        "petg_black",
        to_link(m, "left_jaw_link"),
        "arm_frame",
        hardware=add_hw(hw1, {"TPU finger pad (glued)": 1}),
        step=13,
    )


def rounded_box(x, y, z):
    return span(x, y, z)


# --------------------------------------------------------------------------------- head


def back_handle() -> Part:
    """The carry handle: two posts from pads on the back plate's edges, through the back shell,
    and the grip across between them, above the e-stop. A round section swept along a path with
    rounded corners, the posts flaring into their pads; each pad takes two M2 x 3 inserts, the
    screws driven from inside the torso through the back plate. Its stress check (cad/fea.py)
    holds the pads' faces and loads the grip's middle."""
    begin()
    (py0, py1), (pz0, pz1), pt = HANDLE_PAD
    a, c = HANDLE_SEC
    r = 12.0  # the corners' radius
    path = []  # (x, y, scale): the left post out from its pad, its corner, then half the grip
    xs = BACK_X - 0.1 - 1.35 * a  # the flared end just short of the back plate
    for t in np.linspace(0.0, 1.0, 12):
        x = xs + t * (HANDLE_X + r - xs)
        path.append((x, HANDLE_Y, 1.0 + 0.35 * max(0.0, 1.0 - t / 0.35) ** 2))
    for ang in np.linspace(0.0, np.pi / 2, 10)[1:]:
        path.append((HANDLE_X + r - r * np.sin(ang), HANDLE_Y - r + r * np.cos(ang), 1.0))
    y_end = HANDLE_Y - r
    for t in np.linspace(0.0, 1.0, 10)[1:]:
        y = y_end * (1.0 - t)
        path.append((HANDLE_X, y, 1.0))
    path += [(x, -y, k) for x, y, k in reversed(path[:-1])]
    blob = mf.Manifold.sphere(1.0, 32)
    beads = [blob.scale([a * k, a * k, c * k]).translate([x, y, HANDLE_Z]) for x, y, k in path]
    grip = union(*[hull(b0, b1) for b0, b1 in zip(beads[:-1], beads[1:], strict=True)])
    items, pads = [], []
    for sy in (1, -1):
        pads.append(
            rbox(
                (pt, py1 - py0, pz1 - pz0),
                (BACK_X - pt / 2, sy * (py0 + py1) / 2, (pz0 + pz1) / 2),
                3.0,
                "x",
            )
        )
    m = union(grip, *pads)
    for sy in (1, -1):
        for yy, zz in HANDLE_SCREWS:
            p = np.array([BACK_X, sy * yy, zz])
            m = m - cyl(hardware.INSERT_OD[2.0], 4.0, "x", (BACK_X - 2.0, sy * yy, zz))
            head = p + [2.5, 0.0, 0.0]
            items += [
                Item("M2 x 3 heat-set insert", hardware.insert(2.0, 3.0, p, (-1, 0, 0))),
                Item(
                    "M2 x 6 screw (handle)",
                    hardware.screw(2.0, 6.0, head, (-1, 0, 0)),
                    hardware.screw(2.0, 6.0, head, (-1, 0, 0), 0.1),
                ),
            ]
    _HW[("handle", "")] = items
    for sy in (1, -1):  # the stress check's patches: the pads' faces held, the grip loaded
        _IF.append(
            dict(
                joint="handle_pads",
                kind="face",
                role="case",
                centre=[BACK_X, sy * (py0 + py1) / 2, (pz0 + pz1) / 2],
                axis=[1.0, 0.0, 0.0],
                r0=0.0,
                r1=7.0,
                span=[-1.0, 1.0],
            )
        )
    _IF.append(
        dict(
            joint="handle_grip",
            kind="cyl",
            role="ground",
            centre=[HANDLE_X, 0.0, HANDLE_Z],
            axis=[0.0, 1.0, 0.0],
            r0=0.0,
            r1=a,
            span=[-20.0, 20.0],
        )
    )
    hw = {"M2 x 3 heat-set insert": 4, "M2 x 6 screw (handle)": 4}
    return Part(
        "back_handle",
        "torso_link",
        "petg",
        to_link(m, "torso_link"),
        "torso_frame",
        hardware=hw,
        notes="printed lying on its back (the pads' faces down), with supports under the grip",
        step=8,
    )


def neck_yoke() -> Part:
    begin()
    ny, npi = S("neck_yaw"), S("neck_pitch")
    base_reach = [((0, -22.0, 221), 12.0), ((0, 19.0, 221), 12.0)]
    base, hw1 = drive("neck_yaw", 13.0, base_reach)
    # the neck pitch's stall torque bends the base round the neck yaw horn: behind the horn
    # (the face's shell comes down in front of it as the head nods), a skirt under it and 6 mm
    # where the head's servo leaves room
    behind = half("x", -1, 2.0)
    thick, _ = drive("neck_yaw", 13.0, base_reach, 6.0, record=False)
    thick = (thick - swept(sv.keepout(npi, 1.0), "neck_pitch", child=True)) ^ behind
    reach = [((0, 0, 228.0), 8.0), ((-10, 0, 221.0), 1.0), ((10, 0, 221.0), 1.0)]
    hn, hw2 = drive("neck_pitch", 12.0, reach)
    # (its plates hang below the axis: they never turn over the plugs, behind it)
    idl, hw3 = follower("neck_pitch", 12.0, reach, z=sv.FOLLOW_Z_NEAR)
    m = union(base, thick, skirt("neck_yaw", 13.0, base_reach) ^ behind, hn, idl)
    m = finish(m, [sv.keepout(ny), sv.keepout(npi)])
    return Part(
        "neck_yoke",
        "neck_link",
        "petg",
        to_link(m, "neck_link"),
        "head_frame",
        hardware=add_hw(hw1, hw2, hw3),
        step=14,
    )


def head_frame() -> Part:
    begin()
    npi = S("neck_pitch")
    zp = ORIGIN["head_link"][2]  # the neck pitch axis
    c, hw = sleeve("neck_pitch")
    # a spine up the sleeve's back to the head shell's top, and the camera's mount at the front
    spine = plate(rounded(rect2(-15.0, 15.0, zp - 10.0, zp + 32.0), 3.0), "x", -39.2, 2.5)
    roof = plate(windowed(rounded(rect2(-39.0, 30.0, -30.0, 30.0), 4.0), 7.0), "z", zp + 29.5, 2.5)
    cam = plate(rounded(rect2(-15.0, 15.0, zp + 12.0, zp + 32.0), 3.0), "x", 30.0, 2.0)
    cam = (
        cam
        - cyl(8.0, 6, "x", (31, 0, zp + 20.0))
        - cyl(2.2, 6, "x", (31, -10.5, zp + 20.0))
        - cyl(2.2, 6, "x", (31, 10.5, zp + 20.0))
    )
    m = union(c, spine, roof, cam)
    m = finish(m, [sv.keepout(npi)], keep=[c])
    return Part(
        "head_frame",
        "head_link",
        "petg",
        to_link(m, "head_link"),
        "head_frame",
        hardware=add_hw(hw, {"M2 x 6 screw (camera)": 2}),
        step=15,
    )


def parts(wiring: bool = True) -> list[Part]:
    """Every frame part; with `wiring`, the harness's clips and slots (cad/wiring.py) added."""
    from . import wiring as wr

    out = []
    for f in (
        pelvis,
        hip_roll_bracket,
        hip_pitch_bracket,
        thigh,
        shin,
        ankle_bracket,
        foot,
        foot_sole,
        torso,
        back_handle,
        shoulder_bracket,
        shoulder_yoke,
        upper_arm,
        forearm,
        palm,
        jaw,
        neck_yoke,
        head_frame,
    ):
        p = f()
        if wiring:
            add, cut = wr.features(p.name, ORIGIN[p.link])
            if add or cut:
                p.solid = union(p.solid, *add) - union(*cut) if cut else union(p.solid, *add)
                # (a clip a feature cuts through can leave a loose sliver)
                p.solid = union(*[q for q in p.solid.decompose() if q.volume() > 20.0])
        if f is not foot_sole:
            p.extra.update(ifaces(p.link))  # the patches this part's builder recorded
            # room to drive each of its screws: a head no other feature of the part covers
            rooms = [it.access for it in p.extra["hardware"] if it.access is not None]
            if rooms:  # (dropping the zero-volume slivers a cut along a face can leave)
                cut = (p.solid - union(*rooms)).decompose()
                p.solid = union(*[q for q in cut if q.volume() > 20.0])
        if f is foot:  # the ground under the sole, for the landing case
            p.extra["ifaces"].append(
                dict(
                    joint="ground",
                    kind="face",
                    role="ground",
                    rigid=False,
                    centre=[12.0, 0.0, SOLE_Z + 2.0 - ORIGIN_FOOT_Z],
                    axis=[0.0, 0.0, 1.0],
                    r0=0.0,
                    r1=60.0,
                    span=[-1.0, 1.0],
                )
            )
        out.append(p)
    return out


ORIGIN_FOOT_Z = -262.0  # the foot frame's height at the zero pose (world)
