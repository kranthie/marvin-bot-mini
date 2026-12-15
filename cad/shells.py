"""Clip-on shells and how they attach.

The robot works without them. The chest shields the battery and its board. Below it, two
open arches give the rising thighs room beside a central fastening tab. The cooling openings are
grouped on the rear waist panel. Smooth limb guards and a recessed visor share rounded profiles.
White and black PETG, nominally 1.4 mm skins with a 2 mm gap over the frame.

Each shell is a loft of designed sections, sized from what it covers (the frame parts, servos
and equipment on its link) and kept clear of the neighbouring links' parts through every
joint's range (python -m cad.check). Shells stop short of the joints: the gaps are where the
harness's service loops run.

Fastening. Every shell has two kinds of `Mount` on its link's frame:
- "screw": a boss grows out of the frame part to the shell's inner face, with an M2 heat-set
  insert at its end; an M2 x 6 screw goes through the shell into it;
- "snap": a slot through a frame plate, and a hook on the shell's inside (a 1.4 mm beam with a
  0.9 mm barb) that springs through it and catches behind the plate.
So each shell hooks on at one end and is screwed at the other, and comes off with one tool.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import manifold3d as mf
import numpy as np

from . import electronics, frame, hardware
from . import servo as sv
from .drawing import ORIGIN, SERVOS, UPPER_OFFSET, to_link
from .hardware import Hw, Item
from .layout import JOINTS, RANGES
from .lib import BIG, Part, box, cyl, half, hull, span, union

SKIN, GAP = 1.4, 2.0  # mm: the shells carry no load (1.4 mm is three 0.45 mm lines)


# ------------------------------------------------------------------ sections and lofts


def superellipse(w, d, n=4.0, k=48):
    pts = []
    for i in range(k):
        t = 2 * math.pi * i / k
        ct, st = math.cos(t), math.sin(t)
        pts.append(
            (
                d / 2 * math.copysign(abs(ct) ** (2 / n), ct),
                w / 2 * math.copysign(abs(st) ** (2 / n), st),
            )
        )
    return pts


def loft(sections, shape) -> mf.Manifold:
    """Hull between neighbouring sections (z, cx, cy, w, d): w across (y), d front to back (x)."""
    segs = []
    for a, b in zip(sections, sections[1:], strict=False):
        pts = []
        for z, cx, cy, w, d in (a, b):
            pts += [[p[0] + cx, p[1] + cy, z] for p in shape(w, d)]
        segs.append(mf.Manifold.hull_points(np.array(pts)))
    return union(*segs)


def grown(sections, by: float, ends: float = 0.0):
    """Sections grown by `by` across and through, and the end ones moved out by `ends`."""
    out = [(z, cx, cy, w + 2 * by, d + 2 * by) for z, cx, cy, w, d in sections]
    if ends:
        s = 1 if out[-1][0] > out[0][0] else -1
        out[0] = (out[0][0] - s * ends,) + out[0][1:]
        out[-1] = (out[-1][0] + s * ends,) + out[-1][1:]
    return out


# ------------------------------------------------------------------ mounts


@dataclass
class Mount:
    part: str  # the frame part it is on
    at: tuple  # a point on that part's surface (world, zero pose)
    n: tuple  # the outward direction, towards the shell
    kind: str  # "screw" or "snap"
    along: str = "z"  # a snap slot's long side
    t: float = 3.0  # the frame plate's thickness under a snap


def _cyl_along(d, p0, p1):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    v = p1 - p0
    L = float(np.linalg.norm(v))
    m = mf.Manifold.cylinder(L, d / 2, d / 2, 32)
    z = np.array([0, 0, 1.0])
    a = v / L
    ax = np.cross(z, a)
    if np.linalg.norm(ax) < 1e-9:
        R = np.eye(3) if a[2] > 0 else np.diag([1, -1, -1])
    else:
        ax /= np.linalg.norm(ax)
        ang = math.acos(max(-1, min(1, float(z @ a))))
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        R = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
    M = np.eye(4)[:3]
    M[:3, :3] = R
    M[:3, 3] = p0
    return m.transform(M.tolist())


def _bar(n, along, p, lo, hi, wa, wt, off=0.0):
    """A bar along n from p+n*lo to p+n*hi, wa wide along `along`, wt thick across both,
    shifted `off` across."""
    n = np.asarray(n, float)
    i_n = int(np.argmax(np.abs(n)))
    i_a = "xyz".index(along)
    i_t = 3 - i_n - i_a
    lo_, hi_ = sorted((lo * n[i_n], hi * n[i_n]))
    size = [0.0, 0.0, 0.0]
    c = np.array(p, float)
    size[i_n] = hi_ - lo_
    c[i_n] = p[i_n] + (lo_ + hi_) / 2
    size[i_a] = wa
    size[i_t] = wt
    c[i_t] += off
    return box(size, c)


def _reach(p, n, inner) -> float:
    """How far the shell's inner face is from p along n (a 1 mm probe)."""
    probe = _cyl_along(1.0, p - n, p + n * 80) ^ inner
    if probe.is_empty():
        return np.inf
    v = np.asarray(probe.to_mesh().vert_properties)[:, :3]
    return float(np.max((v - p) @ n))


def _across(n) -> list:
    """Four unit vectors square to n, at right angles to each other."""
    a = np.eye(3)[int(np.argmin(np.abs(n)))]
    u = np.cross(n, a)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    return [u, -u, v, -v]


def attach(mounts: list[Mount], shell: mf.Manifold, inner: mf.Manifold, frames: dict) -> tuple:
    """Grow each mount's boss or cut its slot in its frame part, and cut its hole in or add its
    hook to the shell. frames: {part name: world solid}, changed in place. Returns the shell
    and the hardware it takes."""
    hw = Hw()
    for mt in mounts:
        n = np.asarray(mt.n, float)
        p = np.asarray(mt.at, float)
        # how far the shell's inner face is along n
        probe = _cyl_along(1.0, p - n, p + n * 80) ^ inner
        if probe.is_empty():
            raise ValueError(f"mount on {mt.part} at {mt.at} does not reach its shell")
        g = probe.to_mesh()
        v = np.asarray(g.vert_properties)[:, :3]
        L = float(np.max((v - p) @ n))
        # a mount must sit on solid frame, not over one of its lightening windows
        seat = _cyl_along(3.0, p - n * 0.8, p + n * 0.2) ^ frames[mt.part]
        if seat.volume() < 1.0:
            raise ValueError(f"mount on {mt.part} at {mt.at} is not on solid frame")
        if mt.kind == "screw":
            # the boss stops short of the shell's inner face all round its rim (a faceted
            # shell's face slants), the insert flush with its face; the screw's head sits on a
            # spot face cut flat in the shell's outside, and its hole runs on into the frame
            # past the screw's tip
            ls = min([L] + [_reach(p + 3.25 * u, n, inner) for u in _across(n)])
            boss = _cyl_along(6.5, p - n * 0.5, p + n * (ls - 0.2))
            frames[mt.part] = union(frames[mt.part], boss)
            bottom = min(L + SKIN - 6.6, ls - 3.7)
            frames[mt.part] = frames[mt.part] - _cyl_along(3.2, p + n * bottom, p + n * (ls + 1))
            head = p + n * (L + SKIN)
            shell = shell - _cyl_along(2.4, p + n * (ls - 1), head + n * 2)
            shell = shell - _cyl_along(4.4, head, head + n * 15)
            for k, c in (("M2 x 3 heat-set insert", 1), ("M2 x 6 screw (shell)", 1)):
                hw[k] = hw.get(k, 0) + c
            hw.drawn += [
                Item("M2 x 3 heat-set insert", hardware.insert(2.0, 3.0, p + n * (ls - 0.2), -n)),
                Item(
                    "M2 x 6 screw (shell)",
                    hardware.screw(2.0, 6.0, head, -n),
                    hardware.screw(2.0, 6.0, head, -n, 0.1),
                ),
            ]
        else:
            frames[mt.part] = frames[mt.part] - _bar(n, mt.along, p, -mt.t - 2, 1.0, 6.4, 2.6)
            # 1 mm into the 1.4 mm skin, so the beam always fuses with it
            beam = _bar(n, mt.along, p, -mt.t - 1.6, L + 1.0, 5.6, 1.4) ^ union(inner, shell)
            barb = _bar(n, mt.along, p, -mt.t - 1.6, -mt.t - 0.2, 5.6, 0.9, off=1.1)
            shell = union(shell, beam, barb)
    pieces = shell.decompose()
    if len(pieces) > 1:  # drop the zero-volume slivers left where hooks meet the skin
        shell = union(*[c for c in pieces if c.volume() > 0.5])
    return shell, hw


# ------------------------------------------------------------------ the shells


def slab_bounds(solids, z0, z1, ylim=(-BIG, BIG), xlim=(-BIG, BIG)):
    """(x0, x1, y0, y1) of the solids between heights z0 and z1, within the limits."""
    cut = span(xlim, ylim, (z0, z1))
    bb = None
    for s in solids:
        b = (s ^ cut).bounding_box()
        if b[3] < b[0]:
            continue
        bb = (
            b
            if bb is None
            else (
                min(bb[0], b[0]),
                min(bb[1], b[1]),
                bb[2],
                max(bb[3], b[3]),
                max(bb[4], b[4]),
                bb[5],
            )
        )
    return bb


def servo_case(j):
    return sv.body(SERVOS[j])


def torso_contents(frames):
    """What the torso shell is fitted round: the frame (inside the side walls), the computer,
    the pack and the neck servo. The e-stop's bezel goes through the back; the pack sits in the
    room the chest's bulge leaves (torso_shells checks it)."""
    tor = frames["torso"] ^ span((-BIG, BIG), (-55.0, 55.0), (-BIG, BIG))
    tor = tor - span((-BIG, frame.BACK_X), (-BIG, BIG), _pod_z(0.0))
    # the pack's lips and ledge in front of the chest plate are left out: the chest is shaped
    # round the frame, and the pack and its lips fit in its bulge (torso_shells checks it)
    tor = tor - span((frame.CHEST_PLATE_X + 2.6, BIG), (-39.0, 39.0), (150.0, 208.0))
    # and so are the strap loops on its faces: the cables they hold run under the shells
    from . import wiring

    loops = [
        wiring.strap_solid(st["at"] - UPPER_OFFSET, st["n"], st["t"]).minkowski_sum(
            mf.Manifold.sphere(0.3, 8)
        )
        for st in wiring.load().get("straps", [])
        if st["part"] == "torso"
    ]
    if loops:
        tor = tor - union(*loops)
    return [
        tor,
        span(*[(lo + 0.5, hi - 0.5) for lo, hi in frame.COMPUTER]),  # the computer, on end
        servo_case("neck_yaw"),
    ]


def _pod_z(gap):
    h = max(frame.POD[1], frame.BEZEL / 2) + gap
    return (frame.ESTOP_Z - h, frame.ESTOP_Z + h)


def soft(core, r):
    """A convex core grown by r all round: its edges rounded r."""
    return core.minkowski_sum(mf.Manifold.sphere(r, 16))


def plane_keep(p, n):
    """The half-space behind the plane through p with outward normal n."""
    n = np.asarray(n, float) / np.linalg.norm(n)
    a = np.cross(n, [0, 0, 1] if abs(n[2]) < 0.9 else [1, 0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(n, a)
    pts = [
        np.asarray(p) + 900 * (s * a + t * b) - k * 900 * n
        for s in (-1, 1)
        for t in (-1, 1)
        for k in (0, 1)
    ]
    return mf.Manifold.hull_points(np.array(pts))


def u_edge(c, k, d, y0=0.0, w=57.0, axis="y"):
    """The region above z = c + k (y - y0)^2 / w, moved up by d: a plate's curved lower edge."""
    i = "xyz".index(axis)
    pts = []
    for t in np.linspace(-120.0, 120.0, 49):
        for o in (-BIG, BIG):
            q = [o, o, c + k * t * t / w + d]
            q[i] = y0 + t
            pts.append(q)
            q = [o, o, BIG]
            q[i] = y0 + t
            pts.append(q)
    return mf.Manifold.hull_points(np.array(pts))


def _belly_plan(x0, x1, w, cf, cb, d):
    """x0..x1 by +-w, the front corners chamfered cf and the back ones cb, moved in by d."""
    p = [
        (x1, -w + cf),
        (x1, w - cf),
        (x1 - cf, w),
        (x0 + cb, w),
        (x0, w - cb),
        (x0, -w + cb),
        (x0 + cb, -w),
        (x1 - cf, -w),
    ]
    cs = mf.CrossSection([p])
    if d:
        cs = cs.offset(-d, mf.JoinType.Miter)
    return [q for poly in cs.to_polygons() for q in poly]


def _belly_slab(lo, hi, z0, z1, d):
    pts = [[x, y, z0 + d] for x, y in _belly_plan(*lo, d)]
    pts += [[x, y, z1 - d] for x, y in _belly_plan(*hi, d)]
    return mf.Manifold.hull_points(np.array(pts))


# The white cowl follows the battery at the front and the pack switch at the back.
# Each row sets z, back, front, half-width, bow exponent and fraction of the wall
# to offset vertically toward the inner surface. Dimensions in the torso drawing, mm.
_COWL = (
    (95, -52.4, 37.8, 55, 5.4, 0),
    (120, -53.5, 44.5, 57.0, 4.2, 0),
    (142, -54, 51.0, 60.3, 3.1, 0),
    (159, -54, 54.5, 63.4, 2.65, 0),
    (171, -54, 55.4, 65.3, 2.50, 0),
    (184, -54, 55.4, 66.5, 2.50, 0),
    (196, -54, 54.2, 66.8, 2.56, 0),
    (205, -54, 52.0, 66.8, 2.68, 0.35),
    (211, -54, 51, 66.6, 2.74, 0.52),
    (215, -53.4, 49.8, 65.6, 2.9, 0.67),
    (218.5, -51.6, 43.0, 63.8, 3, 0.80),
    (221.1, -48.6, 39.0, 60.5, 3, 0.92),
    (222.6, -44.5, 36.9, 55, 3, 1),
    (233, -44, 36, 40, 2, 1),
)
BELLY_R, BELLY_TOP = 7.5, 116.0


def _cowl(inset):
    """Convex circular shoulders rising into a collar, with a soft rectangular back.

    A flatter profile behind the arms leaves room for the two tether eyes. The
    lower edge rises toward the front like the angled waist on Max V2.
    """
    points = []
    for z, rear, front, w, bow, rise in _COWL:
        # Centre the circular collar over the neck opening.
        cx = -4 if bow == 2 else -8
        for angle in np.linspace(0, 2 * math.pi, 112, endpoint=False):
            c, s = math.cos(angle), math.sin(angle)
            n = bow if c >= 0 or bow == 2 else 6.8
            radius = (abs(c) ** n + abs(s) ** n) ** (-1 / n)
            reach = front - cx if c >= 0 else cx - rear
            points.append(
                (
                    cx + (reach - inset) * radius * c,
                    (w - inset) * radius * s,
                    z - rise * inset,
                )
            )
    above = plane_keep((0, 0, 110 + inset), (0.14, 0, -1))
    return mf.Manifold.hull_points(np.array(points)) ^ above


def _belly(contents, o):
    """One continuous shell and an inset lip where it meets the chest."""
    b = slab_bounds(contents, 40.0, 132.0)
    g = GAP + SKIN
    w, fr, bk = max(abs(b[1]), abs(b[4])) + g + 2.5, b[3] + g + 2.0, b[0] - g - 1.0
    d = BELLY_R - o
    sec = (bk, fr, w, 6.0, 4.0)
    body = soft(_belly_slab(sec, sec, 43.2, BELLY_TOP - 1.2, d), BELLY_R)
    sec = (bk + 1.5, fr - 1.5, w - 1.5, 6.0, 4.0)
    return body, soft(_belly_slab(sec, sec, 42.0, BELLY_TOP + 6.0, d), BELLY_R)


def _thigh_arch():
    """Relieve each front corner in the plane of hip flexion.

    Leave a tapered tongue around the lower screw and a full rail behind each side hook.
    At the front face, x = 34.9 mm, the cut rises to 61.5 mm. At the hook, x = 24.5 mm,
    the bottom edge stays at 49 mm. Dimensions are in the torso's design frame.
    """
    ramp = plane_keep((24.5, 0, 49), (-1.2, 0, 1))
    tongue = plane_keep((0, 9, 45), (0, -1, 0.4))
    arch = span((18, 50), (0, 70), (40, 68)) ^ ramp ^ tongue
    return union(arch, arch.mirror([0, 1, 0]))


def _rear_grille():
    """Single bank of openings in the rear computer cover, below the chest seam.

    Rounded ends and a central spine keep the unsupported lengths under 42 mm.
    The sides and front of the abdomen stay continuous.
    """
    from .lib import rbox

    return union(
        *[
            rbox((15, 41, 5.4), (-51, sy * 22, z), 2.65, "x")
            for sy in (-1, 1)
            for z in (54, 62, 70, 78, 86, 94)
        ]
    )


def chest_badge(width=44, height=9):
    """Horizontal capsule on the front cowl, in torso drawing coordinates."""
    return hull(
        *(cyl(height, 16, "x", (54, side * (width - height) / 2, 168), 48) for side in (-1, 1))
    )


def torso_shells(frames):
    """A smooth white cowl and a ventilated dark abdomen, each split front and back."""
    contents = torso_contents(frames)
    co, ci = _cowl(0), _cowl(SKIN)
    bo, core_o = _belly(contents, 0.0)
    bi, core_i = _belly(contents, -SKIN)
    inner = union(ci, core_i, bi, core_i.translate([0, 0, -10.0]) ^ half("z", -1, 48.0))
    # The badge follows the skin. Keep the full wall under it, including
    # on the single-colour print. There is no hole into the pack bay.
    badge = (co.translate((0.65, 0, 0)) ^ chest_badge()) - ci
    white = union(co, badge) - inner
    white = white - cyl(76.0, 46.0, "z", (-4.0, 0, 225.0), n=96)  # neck clearance
    for sy in (1, -1):  # round the shoulder pitch servos' ends and their horns
        # A 5 mm inside radius clears the lower corners of the shoulder sleeve.
        white = white - rbox_y((34.0, 30.0, 58.0), (0.0, sy * 60.0, 177.5), 5.0)
    # the e-stop's round bezel through the back, 0.6 mm clear all round
    assert frame.SHELL_T == SKIN, "the bezel is as deep as the shell"
    white = white - cyl(frame.BEZEL + 1.2, 20.0, "x", (frame.ESTOP_FACE + 2.0, 0, frame.ESTOP_Z))
    # and the eye bolts' shanks through it, 1 mm clear
    for sy in (1, -1):
        at = (frame.BACK_X - 10.0, sy * frame.EYE_Y, frame.EYE_Z)
        white = white - cyl(frame.EYE_D + 2.0, 30.0, "x", at)
    white = white ^ half("z", 1, 41.0)
    # the e-stop's pod trimmed 0.3 mm clear of the shell where the shell curves in under it
    near = span((-BIG, frame.BACK_X), (-BIG, BIG), _pod_z(2.0))
    frames["torso"] = frames["torso"] - (white ^ near).minkowski_sum(mf.Manifold.sphere(0.3, 8))
    pack = union(span(*electronics.PACK), span(*electronics.BMS))
    assert (pack ^ white).volume() < 1e-3 and (pack - inner).volume() < 1e-3, "pack"
    dark = (union(bo, core_o) - inner - co - _thigh_arch() - _rear_grille()) ^ half("z", 1, 41.0)
    # A flat pad carries the screw head right down to the toe of the tongue. Without
    # it the rounded lip runs out at the lower rim of the counterbore.
    from .lib import rbox

    dark = union(dark, rbox((2.5, 11, 8), (33.25, 0, 46), 2.0, "x"))
    ws = frame.WAIST_SIDE_Y + 3.0
    rim = ws + frame.PORT_RIM, 3.0 + frame.PORT_RIM  # the left front snaps go through the rim
    m_chest_f = [
        Mount("torso", (28.0, 20.0, 210.5), (1, 0, 0), "screw"),
        Mount("torso", (28.0, -20.0, 210.5), (1, 0, 0), "screw"),
        Mount("torso", (22.0, rim[0], 128.0), (0, 1, 0), "snap", "z", rim[1]),
        Mount("torso", (24.5, -ws, 128.0), (0, -1, 0), "snap", "z"),
    ]
    m_chest_b = [
        Mount("torso", (frame.BACK_X, 30.0, 207.0), (-1, 0, 0), "screw"),
        Mount("torso", (frame.BACK_X, -30.0, 207.0), (-1, 0, 0), "screw"),
        Mount("torso", (frame.BACK_X + 3.5, ws, 128.0), (0, 1, 0), "snap", "z"),
        Mount("torso", (frame.BACK_X + 3.5, -ws, 128.0), (0, -1, 0), "snap", "z"),
    ]
    m_belly_f = [
        Mount("torso", (26.0, 0.0, 45.5), (1, 0, 0), "screw"),
        Mount("torso", (22.0, rim[0], 60.0), (0, 1, 0), "snap", "z", rim[1]),
        Mount("torso", (24.5, -ws, 60.0), (0, -1, 0), "snap", "z"),
    ]
    m_belly_b = [
        Mount("torso", (frame.BACK_X + 3.5, ws, 60.0), (0, 1, 0), "snap", "z"),
        Mount("torso", (frame.BACK_X + 3.5, -ws, 60.0), (0, -1, 0), "snap", "z"),
    ]
    out = []
    for name, mat, sh, mounts in (
        ("torso_cover_front", "petg", white ^ half("x", 1, -8.0), m_chest_f),
        ("torso_cover_back", "petg", white ^ half("x", -1, -8.0), m_chest_b),
        ("torso_belly_front", "petg_black", dark ^ half("x", 1, -8.0), m_belly_f),
        ("torso_belly_back", "petg_black", dark ^ half("x", -1, -8.0), m_belly_b),
    ):
        sh, hw = attach(mounts, sh, inner, frames)
        out.append(
            Part(name, "torso_link", mat, to_link(sh, "torso_link"), "shells", "cover", hw, step=17)
        )
    return out


def girdle(frames):
    """Single curved belt and apron, fastened to the original pelvic crosspiece."""
    from .lib import plate, poly, rounded

    # The lip above the transverse beam stays below the rotating waist.
    # Drop a narrow tongue between the two inner pitch cheeks. The hook
    # shares the original rail and the screw still enters along x.
    edge = [
        (0, -10),
        (4, -8),
        (8, 1),
        (13.6, 7),
        (13.6, 13),
        (10, 22),
        (11, 28),
        (12, 33),
        (17, 40),
        (30, 46),
        (43, 46),
        (44, 48),
        (42, 51),
    ]
    outline = edge + [(-y, z) for y, z in reversed(edge[1:])]
    front = plate(rounded(poly(outline), 2.1), "x", -20, 60)
    # The crown turns back at the waist and wraps round the outer
    # corners. Keep the screw landing on the straight section.
    profiles = [
        (-19, 17.5, 8),
        (-7, 18.4, 11),
        (6, 19.4, 13.5),
        (17, 21.5, 16),
        (31, 22.4, 19),
        (38, 20.5, 23),
        (45, 18.5, 22),
        (54, 17, 19),
    ]

    def bow(inset):
        stations = []
        for z, x, radius in profiles:
            stations.append((z, x - radius, 0, 121 - 2 * inset, 2 * (radius - inset)))
        return loft(stations, lambda w, d: superellipse(w, d, 2.35, 96))

    inner = bow(SKIN)
    sh = (bow(0) - inner) ^ front ^ half("x", 1, 7)
    mounts = [
        Mount("pelvis", (16.3, 0.0, 27.5), (1, 0, 0), "screw"),
        Mount("pelvis", (16.3, 11.0, 10.0), (1, 0, 0), "snap", "z", 2.6),
    ]
    sh, hw = attach(mounts, sh, inner, frames)
    return [
        Part(
            "pelvis_cover",
            "pelvis",
            "petg_black",
            to_link(sh, "pelvis"),
            "shells",
            "cover",
            hw,
            step=16,
        )
    ]


def _carve(shell, other, joint, child):
    """The largest piece of `shell` left clear of `other` swept over `joint`'s range (other on
    the joint's child link when `child`, else on its parent)."""
    j = JOINTS[joint]
    lo, hi = RANGES[joint] if child else [-q for q in reversed(RANGES[joint])]
    pivot, axis = ORIGIN[j["child"]], np.asarray(j["axis"], float)
    k = int(np.argmax(np.abs(axis)))  # the leg's joints turn about x, y or z
    sw = []
    for q in np.arange(lo - 4.0, hi + 4.5, 4.0):  # 4° past each end: the shells' 2 mm gap
        r = [0.0, 0.0, 0.0]
        r[k] = float(q * np.sign(axis[k]))
        sw.append(other.translate(list(-pivot)).rotate(r).translate(list(pivot)))
    # Clip each pose to the thin shell first. Uniting full leg solids at dozens
    # of angles builds a large intermediate mesh, mostly far from the cut.
    sh = shell - union(*(shell ^ m for m in sw))
    return max(sh.decompose(), key=lambda q: q.volume())


_DIRS = np.vstack([np.eye(3), -np.eye(3)])


def _leg_part(name, link, sh, inner, mounts, frames):
    sh, hw = attach(mounts, sh, inner, frames)
    return Part(name, link, "petg", to_link(sh, link), "shells", "cover", hw, step=16)


def _catch(frames, name, at, direction, along):
    """Bridge the snap slot *outside* an end wall backed directly by a servo.

    The 1.6 mm barb engages behind the 2 mm bridge in a 2.2 mm air gap.
    Keep the end wall uncut and the hook tip outside the case.
    """
    p, n = np.array(at, float), np.array(direction, float)
    bridge = _bar(n, along, p, 2.2, 4.2, 10.4, 7.0)
    feet = _bar(n, along, p, -0.4, 2.3, 10.4, 7.0) - _bar(n, along, p, -1, 3, 6.5, 9.0)
    frames[name] = union(frames[name], bridge, feet)
    return Mount(name, tuple(p + n * 4.2), direction, "snap", along, 2.0)


def _thigh_sleeve(sections, half_flat):
    """Open-ended sleeve with matching inner and outer sections at both rims."""

    def profile(w, d):
        quadrant = 12
        ring = superellipse(w, d, 2.8, k=4 * quadrant)
        # The front quadrants meet a flat strip over the 30 mm yaw frame.
        nose = superellipse(w - 2 * half_flat, d, 2.5, k=4 * quadrant)
        return (
            [(x, y + half_flat) for x, y in nose[:quadrant]]
            + ring[quadrant : 3 * quadrant + 1]
            + [(x, y - half_flat) for x, y in nose[3 * quadrant + 1 :] + nose[:1]]
        )

    outer = loft(sections, profile)
    inner = loft(grown(sections, -SKIN), profile)
    return outer - inner, inner


def _calf_shield(stations):
    """Hull the whole calf at once for long flat planes between the rounded corners.

    Each station gives height, centre x and y, width, depth and corner radius.
    The inner and outer radii share their centres to keep a full wall on the bends.
    """

    def body(inset):
        pts = []
        for z, cx, cy, w, d, r in stations:
            for i in range(48):
                a = math.tau * (i + 0.5) / 48
                u, v = math.cos(a), math.sin(a)
                x = cx + math.copysign(d / 2 - r, u) + (r - inset) * u
                y = cy + math.copysign(w / 2 - r, v) + (r - inset) * v
                pts.append((x, y, z))
        return mf.Manifold.hull_points(np.array(pts))

    inner = body(SKIN)
    return body(0) - inner, inner


def _shoe_cap(sections):
    """Lower the inner arch too, keeping thickness where the roof flattens."""

    def arch(q):
        return loft(q, lambda w, d: superellipse(w, d, 3))

    inner = arch(grown(sections, -SKIN)).translate([0, 0, -SKIN])
    return arch(sections) - inner, inner


def hip_guard(frames):
    """One white cheek per pitch bracket, with a curved return over the lower yoke."""
    # Follow the pitch sleeve's swing on the front. The outer face keeps the
    # pitch-axis colour disc within the existing hand clearance.
    sections = [
        (-41, 0, 45, 60, 39.5),
        (-37, 0, 45, 61, 41.5),
        (-33, 0, 45, 61.5, 46.5),
        (-30, 0, 45, 62, 54.5),
        (-25, 0, 45, 62.5, 64.3),
        (-20, 0, 45, 62.8, 71.3),
        (-15, 0, 45, 63, 76.1),
        (-10, 0, 45, 63.1, 79.5),
        (-5, 0, 45, 63.3, 81.4),
        (0, 0, 45, 63.4, 82),
        (9, 0, 45, 62, 77),
        (16, 0, 45, 57, 72),
        (21, 0, 45, 49, 60),
    ]

    def profile(w, d):
        return superellipse(w, d, 6.7, 64)

    pod_in = loft(grown(sections, -SKIN), profile)
    pod = loft(sections, profile) - pod_in
    # Sweep the front lip inboard towards the bottom, leaving the waist
    # cover room as the thigh rises. Round the outline towards the hip disc.
    pod = pod ^ plane_keep((0, 49, -9), (0, -1, 0.44))
    cheek = hull(
        cyl(37, 120, "y", (0, 45, 0), 80),
        cyl(24, 120, "y", (1, 45, -30), 64),
        cyl(40, 120, "y", (31, 45, -16), 64),
    )
    pod = pod ^ cheek
    # Leave the rotating sleeve and its lead exit clear.
    pod = pod - span((-100, 100), (-100, 62), (-4, 100))
    pod = pod ^ plane_keep((21, 0, 6), (0.46, 0, 1))
    pod = pod - span((-100, 100), (-100, 64), (-100, -35.0))
    # The inboard corner of the hand passes the cheek when the shoulder
    # rolls in during a forward swing. Keep the lower return continuous.
    pod = pod - cyl(58, 60, "y", (42, 96, -5), 120)
    pod = max(pod.decompose(), key=lambda a: a.volume())
    y = frames["left_hip_pitch_bracket"].bounding_box()[4]
    mounts = [Mount("left_hip_pitch_bracket", (0.0, y, -13.0), (0, 1, 0), "screw")]
    return attach(mounts, pod, pod_in, frames)


def leg_shells(frames):
    """Split thigh and calf shells, a domed hip pod and two curved shoe caps.

    The front and back shells fit around the assembled leg. Their open ends
    leave space for wiring and motion at the knee and ankle.
    """
    out = []
    knee_hook = _catch(frames, "left_thigh", (14.96, 45, -86), (1, 0, 0), "y")
    # Leave a pocket for the back snap behind the 2.4 mm spine, where
    # it meets the yaw sleeve. The sleeve's inner wall remains unbroken.
    frames["left_thigh"] -= span((-14.1, -12), (40.8, 47.2), (-68, -66))
    thigh_side = union(frames["left_thigh"], servo_case("left_hip_yaw"), servo_case("left_knee"))
    shin_side = union(frames["left_shin"], servo_case("left_ankle_pitch"))
    foot_side = union(
        frames["left_ankle_bracket"], frames["left_foot"], servo_case("left_ankle_roll")
    )
    # The rounded knee end flows up into the yaw housing. Hold the nose at
    # x=42.8 and trim the upper lip for the belly in a 120° squat.
    th, th_in = _thigh_sleeve(
        [
            (-110, -1, 45, 40, 46),
            (-104, 0, 45, 46, 48),
            (-101, 1, 45, 50, 50),
            (-98, 3.5, 45, 55, 55),
            (-93, 7.5, 45, 61, 63),
            (-90, 8.9, 45, 63, 65.8),
            (-87, 9.4, 45, 64, 66.8),
            (-81, 9.4, 45, 66, 66.8),
            (-69, 9.4, 45, 66, 66.8),
            (-58, 9.4, 45, 62, 66.8),
            (-51, 10, 45, 58, 65),
        ],
        half_flat=15.5,
    )
    th = th ^ plane_keep((29, 0, -55), (0.52, 0, 1))
    # The two rear corners clear the shin plates at full knee flexion.
    # Keep the centre low enough to seat the rear screw.
    th = th ^ plane_keep((-18, 20, -78), (-0.92, -0.55, -1))
    th = th ^ plane_keep((-18, 70, -78), (-0.92, 0.55, -1))
    th = th ^ plane_keep((-24, 0, -87), (-0.38, 0, -1))
    th = th ^ plane_keep((0, 0, -99), (-0.46, 0, -1))
    th = th ^ plane_keep((0, 0, -106), (0, 0, -1))
    sn, sn_in = _calf_shield(
        [
            (-224, -1.5, 44.5, 59, 43, 7),
            (-208, -1, 44.5, 65, 46, 6),
            (-174, 0, 43.5, 74, 51, 7),
            (-160, 1.5, 43.5, 74, 52, 7),
            (-147, 2, 43.5, 72, 49, 9),
            (-125, 4, 43.5, 56, 40, 14),
        ]
    )
    # Curve the upper edge down behind the knee.
    sn = sn ^ plane_keep((15, 0, -133.5), (-0.32, 0, 1))
    sn = sn ^ plane_keep((0, 0, -137), (-0.70, 0, 1))
    sn = sn ^ plane_keep((-8, 0, -142.6), (-1.7, 0, 1))
    sn = sn ^ plane_keep((-11.0, 0, -148.0), (-2.75, 0, 1))
    # Narrow the front at the instep, opening the sides over the ankle servo.
    sn = sn ^ plane_keep((0, 28, -220), (0.10, -1.68, -1))
    sn = sn ^ plane_keep((0, 60, -220), (0.10, 1.68, -1))
    sn = sn ^ plane_keep((0, 0, -220), (0, 0, -1))
    th = _carve(th, shin_side, "left_knee", True)
    sn = _carve(sn, union(thigh_side, th), "left_knee", False)
    sn = _carve(sn, foot_side, "left_ankle_pitch", True)
    # split front and back beside the frame's side plates
    for name, sh, inner, xs, front, back in (
        (
            "thigh",
            th,
            th_in,
            -12.0,
            [
                Mount("left_thigh", (39.31, 45.0, -66.0), (1, 0, 0), "screw"),
                knee_hook,
            ],
            [
                Mount("left_thigh", (-16.5, 44.0, -80.0), (-1, 0, 0), "screw"),
                Mount("left_thigh", (-16.5, 44.0, -68.0), (-1, 0, 0), "snap", "y", 2.4),
            ],
        ),
        (
            "shin",
            sn,
            sn_in,
            -2.0,
            [
                Mount("left_shin", (13.4, 29.5, -180.0), (1, 0, 0), "snap", "z", 2.4),
                Mount("left_shin", (13.4, 46.0, -153.5), (1, 0, 0), "screw"),
            ],
            [Mount("left_shin", (-16.9, 44.0, -207.0), (-1, 0, 0), "screw")],
        ),
    ):
        link = f"left_{name}_link"
        f = max((sh ^ half("x", 1, xs + 0.3)).decompose(), key=lambda q: q.volume())
        b = max((sh ^ half("x", -1, xs - 0.3)).decompose(), key=lambda q: q.volume())
        out.append(_leg_part(f"left_{name}_cover", link, f, inner, front, frames))
        out.append(_leg_part(f"left_{name}_back", link, b, inner, back, frames))
    sh, hw = hip_guard(frames)
    out.append(
        Part(
            "left_hip_pod",
            "left_hip_pitch_link",
            "petg",
            to_link(sh, "left_hip_pitch_link"),
            "shells",
            "cover",
            hw,
            step=16,
        )
    )
    # Keep the toe lip ahead of the roll servo's tab screws throughout the
    # roll range. Clear the horn from inside the toe.
    toe = [
        (-286, 42, 45, 67, 53),
        (-278, 42, 45, 67, 53),
        (-272, 42, 45, 64, 53),
        (-260, 42, 45, 57, 51),
        (-253, 42, 45, 53, 48),
        (-248, 42, 45, 47, 43),
        (-245, 42, 45, 39, 35),
        (-243, 42, 45, 29, 25),
    ]
    sh, inner = _shoe_cap(toe)
    sh = sh ^ half("z", 1, -281.3) ^ half("x", 1, 58.75)
    sh = sh - cyl(26.0, 16.0, "x", (54.0, 45.0, -262.0))
    mounts = [Mount("left_foot", (59.8, 45.0, -278.0), (1, 0, 0), "screw")]
    out.append(_leg_part("left_toe_cover", "left_foot_link", sh, inner, mounts, frames))
    # Heel cap curves down to the sole and clears the lower shin during flexion.
    heel = [
        (-285, -8, 45, 61, 64),
        (-280, -8, 45, 61, 64),
        (-273, -8, 45, 59, 63),
        (-268, -8, 45, 56, 60),
        (-264, -8, 45, 51, 56),
        (-261, -8, 45, 44, 51),
        (-259, -8, 45, 34, 44),
        (-257, -8, 45, 22, 35),
    ]
    sh, inner = _shoe_cap(heel)
    sh = sh ^ half("z", 1, -280.1)
    sh = sh ^ plane_keep((-4, 0, -270), (1, 0, 1.1))
    sh = sh - union(*[frames["left_foot"].translate(list(GAP * d)) for d in _DIRS])
    sh = _carve(sh, union(shin_side, sn), "left_ankle_pitch", False)
    mounts = [Mount("left_foot", (-26.0, 45.0, -276.0), (0, 0, 1), "screw")]
    out.append(_leg_part("left_heel_cover", "left_foot_link", sh, inner, mounts, frames))
    return out


ROLL_AXIS = (95.0, 190.0)  # the left shoulder roll axis (y, z), along x


def _arm_skin(sections, exponent, cap=False):
    """Round the meridian between section stations and hollow the resulting loft."""
    profile = np.asarray(sections, float)
    for _ in range(2):
        # Cut the corners of the control polygon, preserving both end stations.
        a, b = profile[:-1], profile[1:]
        rounded = np.stack((0.75 * a + 0.25 * b, 0.25 * a + 0.75 * b), axis=1).reshape(-1, 5)
        profile = np.vstack((profile[0], rounded, profile[-1]))
    angles = np.zeros(len(profile))
    if cap:
        # Walk the inside down and in along the crown normals, all the way
        # to the flat at the screw. Leave the lower end open.
        z, _, _, w, d = profile.T
        angles = np.arctan2(-np.gradient(w + d), 4 * np.gradient(z)).clip(min=0)
        angles[-1] = math.pi / 2

    def body(offset):
        points = []
        for (z, x, y, w, d), angle in zip(profile, angles, strict=True):
            z -= offset * math.sin(angle)
            inset = offset * math.cos(angle)
            pts = superellipse(w - 2 * inset, d - 2 * inset, n=exponent)
            points.extend((x + a, y + b, z) for a, b in pts)
        return mf.Manifold.hull_points(np.array(points))

    outer = body(0)
    inner = body(SKIN)
    return outer - inner, inner


def arm_shells(frames):
    """Softly curved shells with open inner seams and rounded clearances for the pivots."""
    out = []

    def part(name, link, sh, inner, mounts):
        sh, hw = attach(mounts, sh, inner, frames)
        out.append(Part(name, link, "petg", to_link(sh, link), "shells", "cover", hw, step=16))

    # Shoulder crown and wraparound front and back cheeks.
    sh, inner = _arm_skin(
        [
            (163, -2.5, 95, 49, 66),
            (178, -2.5, 95, 57, 73),
            (198, -2.5, 95, 61, 74),
            (214, -2.5, 95, 60, 70),
            (225, -2.5, 95, 56, 61),
            (231, -2.5, 95, 48, 50),
            (235, -2.5, 95, 34, 35),
            (236, -2.5, 95, 19, 19),
        ],
        3.8,
        cap=True,
    )
    sh = sh ^ half("y", 1, 78.0)
    sh = sh ^ plane_keep((0, 95, 166), (0, -0.42, -1))
    # The open side follows a broad arc so the upper arm clears the rim
    # even with the shoulder rolled out 120 degrees and the arm twisted.
    sh = sh - cyl(280, 92, "x", (0, 246, 236), 128)
    # The bridge of the yoke sweeps the lower arch around the roll axis.
    sh = sh - (cyl(84, 64, "x", (-2.5, *ROLL_AXIS)) ^ half("z", -1, 196))
    part(
        "left_shoulder_cover",
        "left_shoulder_pitch_link",
        sh,
        inner,
        [Mount("left_shoulder_bracket", (-2.0, 95.0, 228.3), (0, 0, 1), "screw")],
    )
    # Keep the inside leading edge clear of the chest on a cross-body reach.
    # The arch leaves room for the forearm plate at full flexion.
    sh, inner = _arm_skin(
        [
            (94, -14, 95, 48, 63),
            (111, -13, 95, 49, 66),
            (135, -13, 95, 47, 67),
            (152, -13, 95, 43, 67),
        ],
        5.0,
    )
    sh = sh ^ half("y", 1, 83)
    sh = sh ^ plane_keep((20, 87, 0), (0.5, -1, 0))
    sh = sh - (cyl(70, 90, "y", (0, 96, 90)) ^ half("y", 1, 109))
    part(
        "left_upper_arm_cover",
        "left_upper_arm_link",
        sh,
        inner,
        [
            Mount("left_upper_arm", (13.31, 95, 134), (1, 0, 0), "screw"),
            _catch(frames, "left_upper_arm", (-38.31, 95, 133), (-1, 0, 0), "z"),
        ],
    )
    # A narrow tongue over the outboard elbow plate widens towards the
    # wrist servo. The rotating end runs outside the upper arm guard.
    sh, inner = _arm_skin(
        [
            (11.2, -12, 95, 52, 62),
            (23, -11.5, 95, 57, 65),
            (46, -10, 95, 64, 67),
            (66, -8, 95, 65, 57),
            (95, -3, 95, 64, 43),
            (112, 0, 95, 62, 32),
        ],
        4.2,
    )
    # Roll the cuff around the back of the wrist motor. Both cuffs open
    # inboard for the lead and taper away from the chest on a folded reach.
    sh = sh ^ half("y", 1, 80)
    sh = sh ^ plane_keep((21, 89.5, 16), (0.8, -1, -0.22))
    sh = sh - (cyl(87, 110, "y", (0, 95, 90)) ^ half("y", -1, 121))
    sh = sh ^ (half("y", 1, 121) + plane_keep((22, 0, 40.5), (1, 0, 0.67)))
    sh = sh ^ (cyl(42, 108, "y", (0, 95, 87)) + half("z", -1, 87))
    part(
        "left_forearm_cover",
        "left_forearm_link",
        sh,
        inner,
        [
            Mount("left_forearm", (13.31, 95, 22), (1, 0, 0), "screw"),
            Mount("left_forearm", (2.0, 110.0, 26.0), (0, 1, 0), "screw"),
        ],
    )
    # A narrower skirt turns with the palm, leaving a gap at the wrist.
    sh, inner = _arm_skin(
        [
            (-43, -2.5, 95, 42, 36),
            (-33, -2, 95, 50, 41),
            (-19, -1, 95, 54, 41),
            (-6, -1.4, 95, 53, 41),
            (5, -1.4, 95, 52, 40),
        ],
        4.6,
    )
    sh = sh ^ half("y", 1, 77)
    sh = sh ^ plane_keep((18, 86, 0), (0.96, -1, 0.09))
    # Follow the jaw pivot, then lift the lip along the arc of the open jaw.
    sh = sh - cyl(32, 40, "y", (0, 124, -30))
    sh = sh ^ (half("x", -1, -13) + plane_keep((0, 95, -32), (0.08, 0, -1)))
    sh = sh ^ (half("x", -1, -3) + plane_keep((0, 120, -18), (0.06, 0.90, -1)))
    part(
        "left_hand_cover",
        "left_palm_link",
        sh,
        inner,
        [
            Mount("left_palm", (-15.0, 95.75, -35.0), (-1, 0, 0), "screw"),
            Mount("left_palm", (-15.0, 95.75, 0.0), (-1, 0, 0), "screw"),
        ],
    )
    return out


ZP = ORIGIN["head_link"][2]  # the neck pitch axis (world): the head is drawn from it


def _helmet_form(inset):
    """Rounded rectangular housing around the Mini's existing camera and roof."""
    # Offset the 19 mm outer fillet inwards around the same core for each skin.
    # The outside spans x -46.8 to 40.6, y +/-42, z -21.5 to 51.3 mm about the pivot.
    core = box((49.4, 46, 34.8), (-3.1, 0, ZP + 14.9))
    return core.minkowski_sum(mf.Manifold.sphere(19 - inset, 52))


def _helmet():
    """Shell with an open chin and recessed screw seats at the two roof and one rear mounts."""
    outer = _helmet_form(0)
    seat = inner = _helmet_form(SKIN)
    # A stepped well seats the screws flat below the surface of the crown.
    for y in (-12, 12):
        outer = outer - cyl(5.8, 16, "z", (25, y, ZP + 48.0))
        inner = inner - cyl(8.8, 16, "z", (25, y, ZP + 48.0 - SKIN))
    outer = outer - cyl(5.8, 12, "x", (-50, 0, ZP + 12))
    inner = inner - cyl(8.8, 12, "x", (-50 + SKIN, 0, ZP + 12))
    # Lift the lower rim beside the chin to clear the yoke at full nod.
    shell = (outer - inner) ^ u_edge(ZP - 13, 0.35, 0)
    return shell, seat, inner


VISOR_FACE_X = 40.6 - SKIN  # face of the insert, mm ahead of the neck pitch axis


def visor_brow(clearance=0):
    """Raised pill integral to the visor, in head_link mm, also used for the colour mask."""
    # Embed 0.25 mm into the wall to meet the curve of the forehead.
    return hull(
        *[
            cyl(2.9 + 2 * clearance, 1 + 2 * clearance, "x", (VISOR_FACE_X + 0.25, y, 33.5))
            for y in (-19, 19)
        ]
    )


def _visor(shell, seat):
    """A recessed black insert with a rounded rectangular face and an integral brow."""
    from .lib import rbox

    # Retain a 2.2 mm gluing flange inside the helmet around the opening.
    at = (47, 0, ZP + 23)
    shell = shell - rbox((44, 68, 38), at, 11, "x")
    panel = (seat - _helmet_form(2 * SKIN)) ^ rbox((48, 72.4, 42.4), at, 13.2, "x")
    # Flared black reveal from the 8 mm lens mount to the wider visor opening.
    tube = hull(cyl(12.8, 0.5, "x", (32.8, 0, ZP + 20)), cyl(21, 0.5, "x", (38.6, 0, ZP + 20)))
    bore = hull(cyl(8.1, 0.5, "x", (32.2, 0, ZP + 20)), cyl(19.8, 0.4, "x", (40.6, 0, ZP + 20)))
    panel = union(panel, tube, visor_brow().translate(ORIGIN["head_link"])) - bore
    return shell, panel


def _ear(shell):
    """Recessed dark side cap. The annular shoulder supports the glue joint."""
    # Rebate the 24 mm pod into its seat, with 0.25 mm radial clearance.
    x, z = -8, ZP + 17
    ledge = cyl(27, 3.9, "y", (x, 40.35, z))
    port = cyl(20, 10, "y", (x, 41, z))
    recess = cyl(24.5, 5, "y", (x, 43.5, z))
    socket = union(port, recess)
    shell = union(shell, ledge, ledge.mirror([0, 1, 0])) - socket - socket.mirror([0, 1, 0])
    pod = hull(cyl(24, 1.5, "y", (x, 41.75, z)), cyl(22.2, 0.5, "y", (x, 42.8, z)))
    pod = pod - cyl(20, 4.6, "y", (x, 39.25, z))
    return shell, [pod, pod.mirror([0, 1, 0])]


def head_shells(frames):
    """Rounded helmet with a recessed visor and two inset side caps."""
    sh, seat, inner = _helmet()
    sh, panel = _visor(sh, seat)
    sh, pods = _ear(sh)
    # Split between the side caps and the rear edge of the visor flange.
    face = sh ^ half("x", 1, 10.0)
    back = sh ^ half("x", -1, 10.0)
    mf_ = [  # down through the head's top into the roof plate, clear of the face's opening
        Mount("head_frame", (25.0, 12.0, ZP + 32.0), (0, 0, 1), "screw"),
        Mount("head_frame", (25.0, -12.0, ZP + 32.0), (0, 0, 1), "screw"),
    ]
    mb = [
        Mount("head_frame", (-39.2, 0.0, ZP + 12.0), (-1, 0, 0), "screw"),
        Mount("head_frame", (0.0, 26.5, ZP + 32.0), (0, 0, 1), "snap", "x", 2.5),
    ]
    face, hw_f = attach(mf_, face, inner, frames)
    back, hw_b = attach(mb, back, inner, frames)
    return [
        Part(
            "head_cover_face",
            "head_link",
            "petg",
            to_link(face, "head_link"),
            "shells",
            "cover",
            hw_f,
            step=18,
        ),
        Part(
            "head_cover_back",
            "head_link",
            "petg",
            to_link(back, "head_link"),
            "shells",
            "cover",
            hw_b,
            step=18,
        ),
        Part(
            "head_face_panel",
            "head_link",
            "petg_black",
            to_link(panel, "head_link"),
            "shells",
            "cover",
            {},
            notes="slide up and forward at 45° from inside the face, then glue in place",
            step=18,
        ),
        *[
            Part(
                f"head_ear_pod_{side}",
                "head_link",
                "petg_black",
                to_link(pc, "head_link"),
                "shells",
                "cover",
                {},
                notes="glued into the back's ring",
                step=18,
            )
            for side, pc in zip(("l", "r"), pods, strict=True)
        ],
    ]


def rbox_y(size, centre, r):
    """A box with its edges along y rounded r."""
    from .lib import rbox

    return rbox(size, centre, r, "y")


def build(frame_parts: list[Part]) -> tuple[list[Part], list[Part]]:
    """The shells, and the frame parts with their shell mounts added."""

    frames = {p.name: p.solid.translate(list(ORIGIN[p.link])) for p in frame_parts}
    shells = (
        torso_shells(frames)
        + girdle(frames)
        + leg_shells(frames)
        + arm_shells(frames)
        + head_shells(frames)
    )
    for p in shells:  # their drawn hardware, into their links' frames
        if isinstance(p.hardware, Hw):
            p.extra["hardware"] = [frame._to_link(it, p.link) for it in p.hardware.drawn]
    out = []
    for p in frame_parts:
        out.append(
            Part(
                p.name,
                p.link,
                p.material,
                to_link(frames[p.name], p.link),
                p.budget,
                p.process,
                p.hardware,
                p.notes,
                p.step,
                p.extra,
            )
        )
    return out, shells


def parts() -> list[Part]:
    return build(frame.parts())[1]


__all__ = ["build", "parts", "hull"]
