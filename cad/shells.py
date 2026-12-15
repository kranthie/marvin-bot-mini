"""Clip-on shells and how they attach.

The robot works without them. The chest shields the battery and its board. Below it, two
open arches give the rising thighs room beside a central fastening tab. Swept vents run
across the computer bay and the faceted limb covers. The head has a recessed dark visor.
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


def octagon(w, d, c):
    c = min(c, w / 2 - 0.5, d / 2 - 0.5)
    x, y = d / 2, w / 2
    return [
        (x, y - c),
        (x - c, y),
        (-x + c, y),
        (-x, y - c),
        (-x, -y + c),
        (-x + c, -y),
        (x - c, -y),
        (x, -y + c),
    ]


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


def ngon(n, phase, squash):
    """Marvin Bot's torso section: a unit n-gon pushed out towards the unit square."""
    a = np.radians(phase + 360.0 * np.arange(n) / n)
    x, y = np.cos(a), np.sin(a)
    pts = np.column_stack([np.sign(x) * np.abs(x) ** squash, np.sign(y) * np.abs(y) ** squash])
    return pts[np.argsort(np.arctan2(pts[:, 1], pts[:, 0]), kind="stable")]


def loft(sections, shape) -> mf.Manifold:
    """Hull between neighbouring sections (z, cx, cy, w, d): w across (y), d front to back (x)."""
    segs = []
    for a, b in zip(sections, sections[1:], strict=False):
        pts = []
        for z, cx, cy, w, d in (a, b):
            pts += [[p[0] + cx, p[1] + cy, z] for p in shape(w, d)]
        segs.append(mf.Manifold.hull_points(np.array(pts)))
    return union(*segs)


def diamond(sections, twist=22.5, squash=0.62) -> mf.Manifold:
    """Marvin Bot's faceting: alternate octagonal sections turned half a step, hulled."""
    pts = []
    for i, (z, cx, cy, w, d) in enumerate(sections):
        poly = ngon(8, twist * (i % 2), squash) * [d / 2, w / 2] + [cx, cy]
        pts += [[p[0], p[1], z] for p in poly]
    return mf.Manifold.hull_points(np.array(pts))


def grown(sections, by: float, ends: float = 0.0):
    """Sections grown by `by` across and through, and the end ones moved out by `ends`."""
    out = [(z, cx, cy, w + 2 * by, d + 2 * by) for z, cx, cy, w, d in sections]
    if ends:
        s = 1 if out[-1][0] > out[0][0] else -1
        out[0] = (out[0][0] - s * ends,) + out[0][1:]
        out[-1] = (out[-1][0] + s * ends,) + out[-1][1:]
    return out


def chamfer_ends(sections, c):
    """An inset section past each end: chamfered ends."""
    (z0, x0, y0, w0, d0), (z1, x1, y1, w1, d1) = sections[0], sections[-1]
    s = 1 if z1 > z0 else -1
    return (
        [(z0 - s * c, x0, y0, w0 - 2 * c, d0 - 2 * c)]
        + list(sections)
        + [(z1 + s * c, x1, y1, w1 - 2 * c, d1 - 2 * c)]
    )


def skin(outer_fn, sections, by=SKIN, open_ends=False):
    """The shell between a loft and the same loft shrunk by `by`; and the inside (the void).
    With open_ends, a sleeve: the inside runs out past both ends."""
    outer = outer_fn(sections)
    inner = outer_fn(grown(sections, -by, ends=10.0 if open_ends else -by))
    return outer - inner, inner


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


def fit(
    solids,
    levels,
    shape,
    pad=GAP,
    ylim=(-BIG, BIG),
    xlim=(-BIG, BIG),
    grow=(0, 0, 0, 0),
    deep=False,
):
    """Sections (z, cx, cy, w, d) holding the solids: at each (z, z0, z1) level, the bounds of
    what lies between z0 and z1 (within the limits), plus `pad`, plus `grow` (x back, x front,
    y in, y out), and the section's inside grown until `shape(w, d, i)` (the i-th level's
    outline) holds the bounds' corners: a chamfered or rounded section clears them too. With
    `deep`, only its depth grows (where its width is held between a neighbour's plates)."""
    out = []
    for i, (z, z0, z1) in enumerate(levels):
        b = slab_bounds(solids, z0, z1, ylim, xlim)
        x0, x1 = b[0] - pad - grow[0], b[3] + pad + grow[1]
        y0, y1 = b[1] - pad - grow[2], b[4] + pad + grow[3]
        d0, w0 = x1 - x0, y1 - y0
        corners = [(sx * d0 / 2, sy * w0 / 2) for sx in (-1, 1) for sy in (-1, 1)]
        kw = 1.0
        while not all(
            _inside(np.array(shape(w0 * (1 if deep else kw), d0 * kw, i)), c) for c in corners
        ):
            kw *= 1.01
            if kw > 3.0:
                raise ValueError(f"section at z {z} cannot hold its contents")
        w = w0 * (1 if deep else kw)
        out.append((z, (x0 + x1) / 2, (y0 + y1) / 2, w + 2 * SKIN, d0 * kw + 2 * SKIN))
    return out


def sq4(w, d, i=0):
    return superellipse(w, d, 4.0)


def oct4(w, d, i=0):
    return octagon(w, d, 4.0)


def oct7(w, d, i=0):
    return octagon(w, d, 7.0)


def dia(w, d, i=0):
    return ngon(8, 22.5 * (i % 2), 0.62) * [d / 2, w / 2]


def on_link(frames, part, joints):
    return [frames[part]] + [servo_case(j) for j in joints]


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


def _inside(poly, p):
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        if (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) < -1e-9:
            return False
    return True


def vents(m, centre, axis, n=4, pitch=5.0, w=1.8, length=16.0, depth=8.0):
    """Cooling slots through a shell over a servo, `n` across `axis` (the direction they are
    spaced), each `length` long along z."""
    cuts = []
    for k in range(n):
        c = np.array(centre, float)
        c["xyz".index(axis)] += (k - (n - 1) / 2) * pitch
        size = [depth, depth, length]
        size["xyz".index(axis)] = w
        cuts.append(box(size, c))
    return m - union(*cuts)


SHELL_TOP_Z = 214.0  # the torso shell's shoulders (world z)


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


# the chest: CHEST_W wide at the shoulders, CHEST_W_LOW at its lower edge (CHEST_LOW), its front
# bulging out by CHEST_POP over the upper chest; a raised panel PANEL_PROUD proud above a
# flat-bottomed chevron (PANEL_Z: its middle and its ends' heights, PANEL_FLAT its flat half
# length), its edge a PANEL_BEVEL tall chamfer
CHEST_W, CHEST_W_LOW, CHEST_LOW, CHEST_WIDE_Z, CHEST_R = 62.5, 54.0, 118.0, 165.0, 10.0
CHEST_POP, CHEST_CF = 18.0, 15.0
PANEL_PROUD, PANEL_BEVEL, PANEL_Z, PANEL_FLAT = 4.0, 10.0, (146.0, 176.0), 22.0
BELLY_R, BELLY_TOP = 5.0, 116.0


def _rsoft(core, r):
    """soft(), finer: for the big, visible chest."""
    return core.minkowski_sum(mf.Manifold.sphere(r, 40))


def _chest_core(contents, o, R=CHEST_R):
    """The chest's core, every face moved in by R - o: rectangular sections (front corners cut)
    from CHEST_W_LOW at the lower edge to CHEST_W from CHEST_WIDE_Z up, rounding over at the
    shoulders; front and back fitted to what it holds, the front bulging over the upper chest."""
    d = R - o
    top = SHELL_TOP_Z
    zm, wm = (CHEST_LOW + CHEST_WIDE_Z) / 2, (CHEST_W_LOW + CHEST_W) / 2
    pts = []
    for z, w, p in (
        (CHEST_LOW, CHEST_W_LOW, 0.0),
        (zm, wm, 0.55 * CHEST_POP),
        (CHEST_WIDE_Z, CHEST_W, 0.9 * CHEST_POP),
        (188.0, CHEST_W, CHEST_POP),
        (top + 4.0 - d, CHEST_W, 0.45 * CHEST_POP),
    ):
        b = slab_bounds(contents, max(40.0, z - 25.0), min(top, z + 25.0))
        x0, x1 = b[0] - GAP - SKIN + d, b[3] + GAP + SKIN - d + p
        c = min(CHEST_CF * p / CHEST_POP, w - d - 1.0)  # the corners cut where the chest bulges
        pts += [[x0, s * (w - d), z] for s in (1, -1)]
        pts += [[x1, s * (w - d - c), z] for s in (1, -1)]
        pts += [[x1 - c, s * (w - d), z] for s in (1, -1)]
    # and a small section round the neck that the shoulders rise to (Marvin Bot's)
    b = slab_bounds(contents, top - 6.0, top)
    xc, a = (b[0] + b[3]) / 2, (b[3] - b[0]) / 2 * 0.55
    for x in (xc - a + d, xc + a - d):
        pts += [[x, s * (30.0 + GAP + SKIN - d), 219.0 - R] for s in (1, -1)]
    return mf.Manifold.hull_points(np.array(pts))


def _chevron(z_mid, z_side, flat):
    """The region above a flat-bottomed chevron: z_mid across |y| < flat, rising to z_side at
    |y| = 64 and on at that slope."""
    slope = (z_side - z_mid) / (64.0 - flat)
    pts = []
    for y, z in ((0.0, z_mid), (flat, z_mid), (120.0, z_mid + slope * (120.0 - flat))):
        for s in (1, -1):
            for x in (-BIG, BIG):
                pts += [[x, s * y, z], [x, s * y, BIG]]
    return mf.Manifold.hull_points(np.array(pts))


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


def _torso_vents():
    """Cut matching pairs of swept openings in the chest and computer bay.

    Keep the centreline intact. All chest slots above the pack ledge lie beyond the
    pack's side lips or on the back, away from the bezel, tether eyes and screws.
    """
    chest = [
        *[_blade("x", (7, z), (45, z + 11), (3.0, 2.0), (22, 60)) for z in (123, 133)],
        *[_blade("x", (43, z), (54, z + 13), (2.8, 1.8), (24, 60)) for z in (155, 168, 181)],
        *[_blade("x", (7, z), (29, z + 6), (2.8, 1.8), (-65, -35)) for z in (185, 194)],
    ]
    belly = [
        *[_blade("x", (8, z), (41, z + 10), (3.5, 2.5), (27, 45)) for z in (65, 76, 87, 98)],
        *[_blade("x", (7, z), (37, z + 9), (3.7, 2.6), (-60, -42)) for z in range(52, 103, 10)],
    ]
    # Side vents stop before the seam at x = -8. They leave continuous material
    # along the bottom edge and around the four clips at z = 60.
    for x in (-41, -31, -21, -2, 8, 18):
        belly.append(_blade("y", (x, 74), (x + 7, 105), (3.2, 2.1), (45, 65)))

    def both(s):
        m = union(*s)
        return union(m, m.mirror([0, 1, 0]))

    return both(chest), both(belly)


def torso_shells(frames):
    """White battery shield and a ventilated dark abdomen, each split front and back."""
    contents = torso_contents(frames)

    def chest(o):
        return _rsoft(_chest_core(contents, o), CHEST_R) ^ half(
            "z", 1, CHEST_LOW - 4.0 + (o < 0) * SKIN
        )

    co, ci = chest(0.0), chest(-SKIN)
    bo, core_o = _belly(contents, 0.0)
    bi, core_i = _belly(contents, -SKIN)
    inner = union(
        ci, core_i, bi, core_i.translate([0, 0, -10.0]) ^ half("z", -1, 48.0)
    )  # open below
    white = co - inner
    # the raised panel: the hull of the panel above its chamfer and a strip just under the
    # chest's surface along the chevron, a ruled chamfer between them
    zm, zs = PANEL_Z
    up = _rsoft(_chest_core(contents, PANEL_PROUD), CHEST_R)
    up = up ^ _chevron(zm + PANEL_BEVEL, zs + PANEL_BEVEL, PANEL_FLAT)
    foot = _rsoft(_chest_core(contents, -0.15), CHEST_R)
    foot = foot ^ (_chevron(zm, zs, PANEL_FLAT) - _chevron(zm + 0.6, zs + 0.6, PANEL_FLAT))
    white = union(white, mf.Manifold.batch_hull([up, foot]) - inner)
    # hollowed behind to the same skin: the same hull, SKIN in
    up = _rsoft(_chest_core(contents, PANEL_PROUD - SKIN), CHEST_R)
    up = up ^ _chevron(zm + PANEL_BEVEL + SKIN, zs + PANEL_BEVEL + SKIN, PANEL_FLAT)
    foot = _rsoft(_chest_core(contents, -SKIN - 0.15), CHEST_R)
    foot = foot ^ (
        _chevron(zm + SKIN, zs + SKIN, PANEL_FLAT)
        - _chevron(zm + SKIN + 0.6, zs + SKIN + 0.6, PANEL_FLAT)
    )
    inner = union(inner, mf.Manifold.batch_hull([up, foot]))
    white = white - inner
    white = white - cyl(76.0, 40.0, "z", (-4.0, 0, 225.0))  # the neck
    for sy in (1, -1):  # round the shoulder pitch servos' ends and their horns
        # A 6 mm inside radius clears the lower corners of the shoulder sleeve.
        white = white - rbox_y((34.0, 30.0, 58.0), (0.0, sy * 60.0, 177.5), 6.0)
    chest_slots, belly_slots = _torso_vents()
    white = white - chest_slots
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
    dark = (union(bo, core_o) - inner - co - _thigh_arch() - belly_slots) ^ half("z", 1, 41.0)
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
    """The dark hip girdle round the waist servo and the pelvis's front, between the hips."""
    c = [frames["pelvis"], servo_case("waist_yaw"), span((16.0, 28.0), (-14.0, 14.0), (-3.0, 27.0))]
    secs = fit(
        c, [(5.0, 4.0, 10.0), (14.0, 10.0, 20.0), (29.0, 20.0, 29.5)], dia, ylim=(-14.0, 14.0)
    )
    sh, inner = skin(lambda s: diamond(s), secs, open_ends=True)
    sh = sh - span((-80, 80), (-30, 30), (29.0, 60))  # open on top, under the pelvis's deck
    sh = sh ^ half("x", 1, -20.6)  # in front of the pelvis's front wall
    sh = sh ^ span((-BIG, BIG), (-17.0, 17.0), (-BIG, BIG))  # inside the hip pitch yokes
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


def _blade(axis, a, b, radii, through):
    """A tapered, round-ended vent, with endpoints in the plane normal to axis."""
    i = "xyz".index(axis)
    ends = []
    for end, r in zip((a, b), radii, strict=True):
        p = list(end)
        p.insert(i, sum(through) / 2)
        ends.append(cyl(2 * r, through[1] - through[0], axis, p, n=16))
    return hull(*ends)


def _sleeve(sections, chamfer):
    """Eight-sided open shell. Keep a full wall on the 45° facets as well as the flats."""
    outer = loft(sections, lambda w, d: octagon(w, d, chamfer))
    bevel = chamfer - (2 - math.sqrt(2)) * SKIN
    inner = loft(grown(sections, -SKIN), lambda w, d: octagon(w, d, bevel))
    return outer - inner, inner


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


def leg_shells(frames):
    """Thigh and shin wrapped all round, each in a front and a back piece (a closed sleeve
    would not go on over the built leg), the back covering the leads down the leg; vents
    across the calf; a domed pod on each hip pitch axis; toe and heel caps."""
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
    # The thigh tapers from the knee sleeve up to the yaw servo. Its nose
    # stops at x=42.8 and sweeps down towards the screw for deep flexion.
    th, th_in = _sleeve([(-88.0, 9.4, 43.5, 54, 66.8), (-52.0, 9.4, 45, 43, 66.8)], 5)
    th = th ^ plane_keep((29, 0, -55), (0.52, 0, 1))
    th = th - union(
        *[_blade("y", (x, -81), (x + 11, -62), (3.4, 2.0), (10, 80)) for x in (-4, 7, 18)],
        *[_blade("x", (45 + s * 6, -80), (45 + s * 14, -71), (2, 2.8), (37, 50)) for s in (-1, 1)],
    )
    # Two fields of swept vents flank a solid centre strip over the calf leads.
    sn, sn_in = _sleeve([(-209, -1.5, 43, 67, 43), (-149, 0, 43, 67, 40)], 7)
    sn = sn - union(
        *[_blade("x", (46, z), (65, z + 10), (3.5, 2.2), (12, 26)) for z in (-199, -187, -175)],
        *[_blade("x", (23, z), (34, z + 5), (2.6, 1.7), (12, 26)) for z in (-198, -166)],
        *[_blade("y", (5, z), (9, z + 17), (2.8, 1.7), (4, 80)) for z in (-201, -177)],
        *[
            _blade("x", (y, z), (y + 13, z + 9), (2.8, 2.0), (-30, -10))
            for y in (22, 51)
            for z in (-199, -188, -177, -166)
        ],
    )
    # the thigh carved where the shin's frame swings past it over the knee's range, the shin
    # where the thigh and its wrap do (the shin gives way to the thigh), and over the ankle's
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
    # hip pod: a white dome on the hip pitch axis, outside the pitch bracket
    y0 = frames["left_hip_pitch_bracket"].bounding_box()[4] + GAP
    D, H = 40.0, 5.0
    rs = (D / 2) ** 2 / (2 * H) + H / 2
    dome = mf.Manifold.sphere(rs, 96).translate([0.0, y0 + H - rs, 0.0])
    pod = cyl(D, 2 * H + 4, "y", (0.0, y0, 0.0)) ^ dome ^ half("y", 1, y0)
    dome_in = mf.Manifold.sphere(rs - SKIN, 96).translate([0.0, y0 + H - rs, 0.0])
    pod_in = cyl(D - 2 * SKIN, 2 * H + 6, "y", (0.0, y0, 0.0)) ^ dome_in
    pod = pod - pod_in
    mounts = [Mount("left_hip_pitch_bracket", (0.0, y0 - GAP, -13.0), (0, 1, 0), "screw")]
    sh, hw = attach(mounts, pod, pod_in, frames)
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
    # toe cap: over the front of the foot, ahead of the roll servo
    secs = [(-281, 58.5, 45, 55, 14), (-248, 58.5, 45, 43, 14)]
    sh, inner = _box_cap(secs, 2.5)
    # ahead of the roll servo's sleeve tabs' screw heads
    sh = sh ^ half("x", 1, 57.2) ^ half("z", 1, -281)
    sh = sh - cyl(24.0, 12.0, "x", (55.0, 45.0, -262.0))  # round the roll servo's horn
    for s in (-1, 1):
        sh = sh - _blade("x", (45 + s * 10, -272), (45 + s * 17, -256), (2.9, 1.8), (52, 70))
    # Relieve the inside corner where the flared cap meets the outer ankle lug.
    sh = sh - span((57, 62.1), (66.6, 69.5), (-282, -279.2))
    mounts = [Mount("left_foot", (59.8, 45.0, -278.0), (1, 0, 0), "screw")]
    out.append(_leg_part("left_toe_cover", "left_foot_link", sh, inner, mounts, frames))
    # heel cap: over the back of the foot, carved where the shin swings past it
    secs = [(-281.5, -30, 45, 49, 18), (-262, -28, 45, 41, 14)]
    sh, inner = _box_cap(secs, 2.5)
    sh = sh ^ half("x", -1, -22.0) ^ half("z", 1, -281.8)
    for s in (-1, 1):
        sh = sh - _blade("x", (45 + s * 5, -275), (45 + s * 15, -268), (2.5, 1.5), (-45, -30))
    sh = sh - union(*[frames["left_foot"].translate(list(GAP * d)) for d in _DIRS])
    sh = _carve(sh, union(shin_side, sn), "left_ankle_pitch", False)
    mounts = [Mount("left_foot", (-26.0, 45.0, -276.0), (0, 0, 1), "screw")]
    out.append(_leg_part("left_heel_cover", "left_foot_link", sh, inner, mounts, frames))
    return out


ROLL_AXIS = (95.0, 190.0)  # the left shoulder roll axis (y, z), along x


def _box_cap(secs, cham):
    """A faceted cap with bevelled ends, closed: shell and inside."""

    def lo(q):
        return loft(chamfer_ends(q, cham), lambda w, d: octagon(w, d, 2 * cham))

    inner = lo(grown(secs, -SKIN, ends=-SKIN))
    return lo(secs) - inner, inner


def arm_shells(frames):
    """Swept shoulder caps and open guards with the same tapered vents as the legs."""
    out = []

    def part(name, link, sh, inner, mounts):
        sh, hw = attach(mounts, sh, inner, frames)
        out.append(Part(name, link, "petg", to_link(sh, link), "shells", "cover", hw, step=16))

    # shoulder cap: outside the roll yoke's plates at the front and back; the plates swing
    # through arcs carved out of it (radius to their lowest corners, plus the gap)
    secs = [(184.0, 0.0, 96.0, 38.0, 61.0), (228.0, 0.0, 96.0, 38.0, 61.0)]
    sh, inner = _box_cap(secs, 4.0)
    for s in (-1, 1):
        sh = sh ^ plane_keep((0, 95, 192), (0, s * 0.5, -1))
    sh = sh ^ plane_keep((0.0, 111.0, 190.0), (0.0, 12.0, -4.0))  # the outer edge rolled under
    sh = sh ^ half("y", 1, 80.0)
    for sx in (1, -1):
        sh = sh - cyl(82.0, 11.3, "x", (sx * 21.15, *ROLL_AXIS))
    # near the top of the roll's range the yoke's bridge passes under the cap's outer top edge
    ax = np.array([0.0, *ROLL_AXIS])
    yoke = frames["left_shoulder_yoke"]
    sh = sh - union(
        *[
            sh ^ yoke.translate(list(-ax)).rotate([a, 0, 0]).translate(list(ax))
            for a in range(80, 127, 2)
        ]
    )
    sh = max(sh.decompose(), key=lambda m: m.volume())  # the outer wall below that notch drops off
    sh = sh - union(
        *[_blade("x", (90, z), (102, z + 7), (2.4, 1.7), (-36, 36)) for z in (201, 210, 219)],
        *[_blade("z", (s * 10, 88), (s * 18, 103), (3.0, 1.8), (224, 236)) for s in (-1, 1)],
    )
    part(
        "left_shoulder_cover",
        "left_shoulder_pitch_link",
        sh,
        inner,
        [Mount("left_shoulder_bracket", (-2.0, 95.0, 228.3), (0, 0, 1), "screw")],
    )
    # Open inboard so the guard goes on after the elbow is assembled.
    sh, inner = _sleeve([(117, -13.5, 95, 38, 67), (153, -13.5, 95, 38, 67)], 6)
    sh = sh ^ half("y", 1, 78)
    # Cut back the inside leading edge clear of the chest on a cross-body reach.
    sh = sh ^ plane_keep((20, 87, 0), (0.5, -1, 0))
    sh = sh - union(
        *[
            _blade("y", (x, 124), (x + 11, 145), (3.4, 2.1), (105, 120))
            for x in (-34, -23, -12, -1)
        ],
        *[_blade("x", (92, z), (102, z + 5), (2.2, 1.5), (-52, 25)) for z in (122, 142)],
    )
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
    # forearm: a guard over the wrist servo's front and outside
    sh, inner = _sleeve([(11, -12, 95, 42, 64), (35, -12, 95, 42, 64)], 6)
    # Leave the inboard edge open beside the chest when reaching across it.
    sh = sh ^ (half("x", 1, -6) + half("y", 1, 100)) ^ half("y", 1, 86)
    sh = sh ^ plane_keep((-30, 0, 11), (-1, 0, -0.4))
    sh = sh - union(
        *[_blade("y", (x, 16), (x + 7, 29), (2.5, 1.8), (110, 120)) for x in (-25, -15)],
        *[_blade("x", (91, z), (103, z + 3), (2.0, 1.3), (14, 25)) for z in (16, 28)],
    )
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
    # hand: a cap over the gripper servo, on the back of the palm and round its outside
    secs = [
        (-41.0, -6.0, 96.0, 43.0, 30.0),
        (-20.0, -6.0, 96.0, 58.0, 30.0),
        (4.0, -6.0, 96.0, 46.0, 30.0),
    ]
    sh, inner = _box_cap(secs, 2.5)
    # The inner lip clears the hip screws with the arm hanging in. The outer
    # lip reaches the hip pod as the wrist turns, so trim it back as well.
    sh = sh ^ half("x", -1, -15.5) ^ half("y", 1, 76) ^ half("y", -1, 119.5)
    sh = sh - union(
        *[_blade("x", (y, -27), (y + 9, -10), (3.0, 1.9), (-25, -13)) for y in (83, 93, 103)],
    )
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


def _helmet():
    """Open lower rim, a flat visor seat, sloping cheeks and a bevelled crown."""
    # Both skins are offsets of the same convex core. The head's spine, roof
    # and camera are left in place. The attachment planes are x=-45 and z=ZP+40.
    points = []
    for z, x0, x1, y, corner in (
        (-11, -42, 29, 28, 8),
        (2, -42, 38, 38, 8),
        (32, -42, 38, 38, 8),
        (37, -38, 33, 33, 6),
    ):
        points.extend((x + (x0 + x1) / 2, v, ZP + z) for x, v in octagon(2 * y, x1 - x0, corner))
    core = mf.Manifold.hull_points(np.array(points))
    outer, inner = soft(core, 3), soft(core, 3 - SKIN)
    shell = (outer - inner) ^ half("z", 1, ZP - 10)
    # Swept exhausts on either side of the spine and in the crown. Leave
    # the central strip for the back screw and both roof attachments.
    shell = shell - union(
        *[
            _blade("x", (s * 10, ZP + z), (s * 24, ZP + z + 7), (2.5, 1.6), (-50, -39))
            for s in (-1, 1)
            for z in (1, 10, 19)
        ],
        *[
            _blade("z", (x, s * 5), (x + 7, s * 19), (2.4, 1.8), (ZP + 34, ZP + 45))
            for s in (-1, 1)
            for x in (-22, -12, -2)
        ],
    )
    return shell, outer, inner


def _visor(shell, outer):
    """A dark, flat panel glued from inside against a continuous 1.2 mm ledge."""
    from .lib import plate, rounded

    # The raised tips follow the eye slots. Radius the corners of the insert
    # and aperture together so the ledge is the same width around each bend.
    side = [(0, 5), (17, 5), (29, 11), (31, 26), (26, 31), (0, 31)]
    shape = side + [(-y, z) for y, z in reversed(side[1:-1])]
    outline = rounded(mf.CrossSection([shape]), 3).translate([0, ZP])
    window = plate(outline, "x", 34, 12)
    edge = plate(outline.offset(SKIN, mf.JoinType.Round), "x", 37, 6)
    shell = union(shell, edge ^ outer) - window
    panel = plate(outline.offset(1.2, mf.JoinType.Round), "x", 37 - SKIN, SKIN)
    # Centre the sight line on the original 8 mm camera mount. The visor
    # opening is larger to leave room for a wide lens.
    panel = panel - cyl(12, 8, "x", (36, 0, ZP + 20))
    for s in (-1, 1):
        panel = panel - _blade("x", (s * 12, ZP + 19), (s * 23, ZP + 22), (2.9, 1.9), (33, 42))
    return shell, panel


def _ear(shell):
    """Vented insert in a through socket, with 0.25 mm radial assembly clearance."""
    # Draw the left pod looking along +y. A 24 mm dark disc seats on the
    # 20 mm opening. Its moulded lip is part of the white helmet.
    at = (-7, 41, ZP + 16)
    lip = cyl(27.5, 3.6, "y", at) ^ half("y", 1, 40)
    lip = lip - cyl(24.5, 6, "y", at)
    port = cyl(20, 10, "y", at)
    pod = hull(
        cyl(24, SKIN, "y", (-7, 41 + SKIN / 2, ZP + 16)), cyl(19, 0.5, "y", (-7, 43.2, ZP + 16))
    )
    pod = pod - cyl(20, 4.6, "y", (-7, 39.6, ZP + 16))
    pod = pod - union(
        *[
            _blade("y", (x, ZP + 12), (x + 4, ZP + 20), (1.35, 1.35), (40, 45))
            for x in (-14, -9, -4)
        ]
    )
    return union(shell, lip, lip.mirror([0, 1, 0])) - port - port.mirror([0, 1, 0]), [
        pod,
        pod.mirror([0, 1, 0]),
    ]


def head_shells(frames):
    """Faceted helmet, recessed visor and two inset side grilles."""
    sh, outer, inner = _helmet()
    sh, panel = _visor(sh, outer)
    sh, pods = _ear(sh)
    face = sh ^ half("x", 1, 16.0)
    back = sh ^ half("x", -1, 16.0)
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
            notes="glued into the face's opening",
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


def rbox3(size, centre, r):
    """A box with every edge rounded r (the hull of eight spheres)."""
    sx, sy, sz = (s / 2 - r for s in size)
    sph = [
        mf.Manifold.sphere(r, 32).translate(
            (centre[0] + a * sx, centre[1] + b * sy, centre[2] + c * sz)
        )
        for a in (-1, 1)
        for b in (-1, 1)
        for c in (-1, 1)
    ]
    return mf.Manifold.batch_hull(sph)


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
