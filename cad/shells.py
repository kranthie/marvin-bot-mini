"""Clip-on shells in Marvin Bot's design language, and how they attach.

The robot works without them: they give it a finished body and some protection, and carry no
load. A wide white chest plate, its front bulging, with a raised panel above a chamfered,
flat-bottomed chevron, over a narrower dark abdomen in three bands. The limbs in smooth box
sections with chamfered ends: shoulder caps with curved, rolled-under lower edges, upper-arm and
thigh and shin wrapped all round with calf vents, forearm guards, hand, toe and heel caps,
a domed pod on each hip. A dark hip girdle; a wide rounded-box
helmet head with a dark face panel set back in its opening, two eye slots for lights, and a
domed dark lens pod each side. White and black PETG, 1.4 mm skins 2 mm off the frame.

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
from .hardware import Hw, Item
from .layout import JOINTS, ORIGIN, RANGES, SERVOS, to_link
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
        wiring.strap_solid(st["at"], st["n"], st["t"]).minkowski_sum(mf.Manifold.sphere(0.3, 8))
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
BANDS, BAND_GAP, BAND_R, BELLY_TOP = 3, 2.4, 5.0, 116.0  # the dark abdomen's bands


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
    """The abdomen's bands (rounded slabs, front corners cut) and the core under their gaps."""
    b = slab_bounds(contents, 40.0, 132.0)
    g = GAP + SKIN
    w, fr, bk = max(abs(b[1]), abs(b[4])) + g + 2.5, b[3] + g + 2.0, b[0] - g - 1.0
    d = BAND_R - o
    zs = np.linspace(42.0, BELLY_TOP, BANDS + 1)
    sec = (bk, fr, w, 6.0, 4.0)
    bands = [
        soft(_belly_slab(sec, sec, z0 + BAND_GAP / 2, z1 - BAND_GAP / 2, d), BAND_R)
        for z0, z1 in zip(zs, zs[1:], strict=False)
    ]
    sec = (bk + 1.5, fr - 1.5, w - 1.5, 6.0, 4.0)
    return bands, soft(_belly_slab(sec, sec, 42.0, BELLY_TOP + 6.0, d), BAND_R)


def torso_shells(frames):
    """A wide white chest plate, its front bulging, with a raised panel above a chamfered,
    flat-bottomed chevron, a light slot across it and vents across its back; under it a
    narrower dark abdomen in three bands. Each in a front and a back half."""
    contents = torso_contents(frames)

    def chest(o):
        return _rsoft(_chest_core(contents, o), CHEST_R) ^ half(
            "z", 1, CHEST_LOW - 4.0 + (o < 0) * SKIN
        )

    co, ci = chest(0.0), chest(-SKIN)
    bo, core_o = _belly(contents, 0.0)
    bi, core_i = _belly(contents, -SKIN)
    inner = union(
        ci, core_i, *bi, core_i.translate([0, 0, -10.0]) ^ half("z", -1, 48.0)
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
        white = white - rbox_y((34.0, 30.0, 58.0), (0.0, sy * 60.0, 177.5), 8.0)
    fx = co.bounding_box()[3] + PANEL_PROUD
    white = white - rbox3((24.0, 32.0, 5.0), (fx - 8.0, 0.0, 192.0), 2.4)  # the light slot
    for z in np.arange(181.0, 200.0, 4.5):  # the back's vents, over the e-stop
        white = white - rbox3((20.0, 30.0, 2.2), (-50.0, 0.0, z), 1.0)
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
    dark = (union(*bo, core_o) - inner - co) ^ half("z", 1, 41.0)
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
    sh = shell - union(*sw)
    return max(sh.decompose(), key=lambda q: q.volume())


_DIRS = np.vstack([np.eye(3), -np.eye(3)])


def _leg_part(name, link, sh, inner, mounts, frames):
    sh, hw = attach(mounts, sh, inner, frames)
    return Part(name, link, "petg", to_link(sh, link), "shells", "cover", hw, step=16)


def leg_shells(frames):
    """Thigh and shin wrapped all round, each in a front and a back piece (a closed sleeve
    would not go on over the built leg), the back covering the leads down the leg; vents
    across the calf; a domed pod on each hip pitch axis; toe and heel caps."""
    out = []
    lo = lambda s: loft(chamfer_ends(s, 3.0), lambda w, d: superellipse(w, d, 4.0))  # noqa: E731
    thigh_side = union(frames["left_thigh"], servo_case("left_hip_yaw"), servo_case("left_knee"))
    shin_side = union(frames["left_shin"], servo_case("left_ankle_pitch"))
    foot_side = union(
        frames["left_ankle_bracket"], frames["left_foot"], servo_case("left_ankle_roll")
    )
    # thigh: smooth box sections, straight taper, from under the hip yaw horn to above the knee
    c = on_link(frames, "left_thigh", ["left_hip_yaw", "left_knee"])
    secs = fit(c, [(-86.0, -88.0, -74.0), (-52.0, -74.0, -52.0)], sq4, grow=(0, 2, 0, 0))
    th, th_in = skin(lo, secs, open_ends=True)
    # shin: from below the knee to above the ankle
    c = on_link(frames, "left_shin", ["left_ankle_pitch"])
    secs = fit(c, [(-206.0, -208.0, -180.0), (-150.0, -180.0, -150.0)], sq4)
    sn, sn_in = skin(lo, secs, open_ends=True)
    bx = sn.bounding_box()[0]
    for z in (-190.0, -180.0, -170.0):  # three slots across the back of the calf
        sn = sn - rbox3((8.0, 22.0, 3.0), (bx, 45.0, z), 1.4)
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
                Mount("left_thigh", (36.8, 45.0, -66.0), (1, 0, 0), "screw"),
                Mount("left_thigh", (15.0, 45.0, -86.0), (1, 0, 0), "snap", "y", 2.4),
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
    capf = lambda s: loft(chamfer_ends(s, 2.5), lambda w, d: superellipse(w, d, 4.0))  # noqa: E731
    secs = [(-281.5, 58.5, 45.0, 56.0, 14.0), (-246.0, 58.0, 45.0, 48.0, 12.0)]
    sh, inner = skin(capf, secs)
    # ahead of the roll servo's sleeve tabs' screw heads
    sh = sh ^ half("x", 1, 57.2) ^ half("z", 1, -281.8)
    sh = sh - cyl(24.0, 12.0, "x", (55.0, 45.0, -262.0))  # round the roll servo's horn
    mounts = [Mount("left_foot", (59.8, 45.0, -278.0), (1, 0, 0), "screw")]
    out.append(_leg_part("left_toe_cover", "left_foot_link", sh, inner, mounts, frames))
    # heel cap: over the back of the foot, carved where the shin swings past it
    secs = [(-281.5, -30.0, 45.0, 52.0, 18.0), (-262.0, -28.0, 45.0, 46.0, 14.0)]
    sh, inner = skin(capf, secs)
    sh = sh ^ half("x", -1, -22.0) ^ half("z", 1, -281.8)
    sh = sh - union(*[frames["left_foot"].translate(list(GAP * d)) for d in _DIRS])
    sh = _carve(sh, union(shin_side, sn), "left_ankle_pitch", False)
    mounts = [Mount("left_foot", (-26.0, 45.0, -276.0), (0, 0, 1), "screw")]
    out.append(_leg_part("left_heel_cover", "left_foot_link", sh, inner, mounts, frames))
    return out


ROLL_AXIS = (95.0, 190.0)  # the left shoulder roll axis (y, z), along x


def _box_cap(secs, cham):
    """A rounded-box cap (the legs' sections) with chamfered ends, closed: shell and inside."""

    def lo(q):
        return loft(chamfer_ends(q, cham), lambda w, d: superellipse(w, d, 4.0))

    inner = lo(grown(secs, -SKIN, ends=-SKIN))
    return lo(secs) - inner, inner


def arm_shells(frames):
    """The arms in the legs' language: smooth box sections with chamfered ends. A shoulder cap
    over the roll servo's top, front, back and outside, its lower edge curved like the chest
    plate's and rolled under; a band round the upper arm; a guard over the forearm's front and
    outside; a cap on the back and outside of the hand."""
    out = []

    def part(name, link, sh, inner, mounts):
        sh, hw = attach(mounts, sh, inner, frames)
        out.append(Part(name, link, "petg", to_link(sh, link), "shells", "cover", hw, step=16))

    # shoulder cap: outside the roll yoke's plates at the front and back; the plates swing
    # through arcs carved out of it (radius to their lowest corners, plus the gap)
    secs = [(184.0, 0.0, 96.0, 38.0, 61.0), (228.0, 0.0, 96.0, 38.0, 61.0)]
    sh, inner = _box_cap(secs, 4.0)
    sh = sh ^ u_edge(190.0, 0.02, 0.0, y0=97.0, w=1.0)  # lowest mid-face, rising both ways
    sh = sh ^ plane_keep((0.0, 111.0, 190.0), (0.0, 12.0, -4.0))  # the outer edge rolled under
    sh = sh ^ half("y", 1, 79.0)
    for sx in (1, -1):
        sh = sh - cyl(82.0, 11.3, "x", (sx * 21.15, *ROLL_AXIS))
    # near the top of the roll's range the yoke's bridge passes under the cap's outer top edge
    ax = np.array([0.0, *ROLL_AXIS])
    yoke = frames["left_shoulder_yoke"]
    sh = sh - union(
        *[
            yoke.translate(list(-ax)).rotate([a, 0, 0]).translate(list(ax))
            for a in range(80, 127, 2)
        ]
    )
    sh = max(sh.decompose(), key=lambda m: m.volume())  # the outer wall below that notch drops off
    part(
        "left_shoulder_cover",
        "left_shoulder_pitch_link",
        sh,
        inner,
        [Mount("left_shoulder_bracket", (-2.0, 95.0, 228.3), (0, 0, 1), "screw")],
    )
    # upper arm: a band over the whole yaw servo, between the forearm's plates
    c = on_link(frames, "left_upper_arm", ["left_shoulder_yaw", "left_elbow"])
    secs = fit(c, [(118.0, 116.0, 130.0), (152.0, 130.0, 154.0)], sq4, pad=1.2, ylim=(80.0, 110.0))
    sh, inner = skin(lambda s: loft(chamfer_ends(s, 3.0), sq4), secs, open_ends=True)
    sh = sh ^ span((-BIG, BIG), (77.0, 115.0), (-BIG, BIG))
    part(
        "left_upper_arm_cover",
        "left_upper_arm_link",
        sh,
        inner,
        [
            Mount("left_upper_arm", (13.8, 95.0, 134.0), (1, 0, 0), "screw"),
            Mount("left_upper_arm", (-36.8, 95.0, 133.0), (-1, 0, 0), "snap", "z", 2.4),
        ],
    )
    # forearm: a guard over the wrist servo's front and outside
    c = on_link(frames, "left_forearm", ["left_wrist_yaw"])
    secs = fit(c, [(12.0, 11.0, 24.0), (35.0, 24.0, 36.0)], sq4, pad=1.5, ylim=(80.0, 110.0))
    sh, inner = skin(lambda s: loft(chamfer_ends(s, 3.0), sq4), secs, open_ends=True)
    sh = sh ^ (half("x", 1, -6.0) + half("y", 1, 100.0))
    part(
        "left_forearm_cover",
        "left_forearm_link",
        sh,
        inner,
        [
            Mount("left_forearm", (13.8, 95.0, 22.0), (1, 0, 0), "screw"),
            Mount("left_forearm", (2.0, 110.0, 26.0), (0, 1, 0), "screw"),
        ],
    )
    # hand: a cap over the gripper servo, on the back of the palm and round its outside
    secs = [
        (-42.0, -6.0, 96.0, 58.0, 30.0),
        (-20.0, -6.0, 96.0, 58.0, 30.0),
        (4.0, -6.0, 96.0, 52.0, 26.0),
    ]
    sh, inner = _box_cap(secs, 2.5)
    sh = sh ^ (half("x", -1, -15.5) + half("y", 1, 123.0))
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
HEAD_C, HEAD_SIZE, HEAD_R = (-3.0, 0.0, ZP + 14.0), (88.0, 90.0, 64.0), 20.0
# the face's opening: its size (y, z), corner radius and centre height; the dark panel in it is
# set FACE_REC back from the helmet's surface
FACE_W, FACE_H, FACE_R, FACE_Z, FACE_REC = 72.0, 36.0, 12.0, ZP + 19.0, 4.0
EYE_Y, EYE_Z = 19.0, ZP + 20.0  # the eye slots, either side of the camera
POD_D, POD_H, POD_Z = 28.0, 3.5, ZP + 14.0  # the side pods: diameter, dome height, height


def _rx(w, h, yz, r, x0, x1):
    """A prism along x, its section a w x h rectangle (y, z) centred on yz, corners rounded r."""
    sec = mf.CrossSection.square([w - 2 * r, h - 2 * r], center=True).offset(
        r, mf.JoinType.Round, circular_segments=48
    )
    m = mf.Manifold.extrude(sec, x1 - x0)  # (u, v, t) -> (x, y, z) = (t, u, v)
    return m.transform(np.array([[0, 0, 1, x0], [1, 0, 0, yz[0]], [0, 1, 0, yz[1]]], float))


def head_shells(frames):
    """The head: a soft white helmet (a box rounded 20 mm) in two pieces, the face and the back.
    The face's opening holds a dark panel set back 4 mm, with two eye slots (lights behind,
    to come) either side of the camera's window; a domed dark lens pod in a white ring each
    side."""
    outer = rbox3(HEAD_SIZE, HEAD_C, HEAD_R)
    inner = rbox3([s - 2 * SKIN for s in HEAD_SIZE], HEAD_C, HEAD_R - SKIN)
    sh = outer - inner
    sh = sh - span((-40.0, 30.0), (-35.0, 35.0), (ZP - 50.0, ZP - 12.0))  # the neck's opening
    fx = HEAD_C[0] + HEAD_SIZE[0] / 2
    hole = _rx(FACE_W, FACE_H, (0.0, FACE_Z), FACE_R, fx - 20.0, BIG)
    # the dark panel: the helmet's surface moved in FACE_REC, a skin thick
    pz = [s - 2 * FACE_REC for s in HEAD_SIZE]
    pan_o = rbox3(pz, HEAD_C, HEAD_R - FACE_REC)
    pan_i = rbox3([s - 2 * SKIN for s in pz], HEAD_C, HEAD_R - FACE_REC - SKIN)
    panel = (pan_o - pan_i) ^ hole
    # the opening's return wall, from the surface in to the panel's back
    rim = _rx(FACE_W + 2 * SKIN, FACE_H + 2 * SKIN, (0.0, FACE_Z), FACE_R + SKIN, fx - 20.0, BIG)
    sh = union(sh - hole, ((rim - hole) ^ outer) - pan_i) - inner
    cam = cyl(8.0, 30.0, "x", (fx - 5.0, 0.0, ZP + 20.0))  # the camera's window
    eyes = [rbox3((12.0, 18.0, 4.0), (fx - FACE_REC, s * EYE_Y, EYE_Z), 1.9) for s in (1, -1)]
    panel = panel - cam - union(*eyes)
    # the side pods: a domed lens (a short cylinder capped by a large sphere) in a white ring
    pods = []
    rs = (POD_D / 2) ** 2 / (2 * POD_H) + POD_H / 2
    for sy in (1, -1):
        yy = sy * HEAD_SIZE[1] / 2
        keep = half("y", sy, yy - sy * 3.0)
        ring = cyl(POD_D + 5.0, 2 * POD_H - 1.0, "y", (-6.0, yy, POD_Z)) ^ keep
        sh = union(sh, ring - inner)
        dome = mf.Manifold.sphere(rs, 96).translate([-6.0, yy + sy * (POD_H + 1.2 - rs), POD_Z])
        pods.append((cyl(POD_D, 2 * POD_H + 6.0, "y", (-6.0, yy, POD_Z)) ^ dome ^ keep) - inner)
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
