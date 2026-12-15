"""The bus leads' routes through the robot, and the clips and slots that hold them to the frame.

Each lead of each daisy chain (cad/harness.py) is routed at the zero pose through the space the
frame, servos and shells leave, on a 2 mm grid: a least-cost path that hugs the parts (a lead
lies on the frame, not across a gap), keeps under the shells where it can, and crosses each
joint on its axis, just clear of the parts, where the joint twists the lead rather than
stretching it (the service loop). A wall in the way costs far more than going round, and a
servo cannot be crossed: where a lead must go through a frame wall, the wall gets a slot the
lead's plug passes through, so every lead goes in after the frame is built.

Along each stretch on one link the lead is held by printed clips on that link's frame: one at
each end of the stretch, next to the joint it crosses (the service loop's anchors), and one
every CLIP_PITCH between. A clip is a U-channel standing on the frame, open away from it, the
lead pressed in flat past two lips.

The electronics' cables (RUNS: the pack's lead, the USB leads, the IMU's cable, the camera's
ribbon, the boost regulator's leads, the switch wires) are routed the same way between the
boards (cad/electronics.py, which the routes keep clear of) and held by hook-and-loop ties:
each through a strap loop, a printed bridge standing on the frame that the tie threads under
and wraps round the cables lying on it, one every STRAP_PITCH and at each end of a joint's loop.

The routes, clips, strap loops and slots are written to description/harness_routes.yaml, which
cad/frame.py reads to add them; cad/harness.py takes each lead's length from its route.

Routing builds the frame without the clips (frame.parts(wiring=False)). Rerun it when the frame,
the servos or the shells move:
  python -m cad.wiring           # route and check the lead inventory (a few minutes)

If a candidate needs different lead stock, save it separately in outputs/reframe so the
fitted, inventory-compatible harness and clips remain available for the CAD build.
"""

from __future__ import annotations

import heapq
import sys
from pathlib import Path

import numpy as np
import yaml

from . import electronics as el
from . import harness as H
from .drawing import OFFSET, UPPER_OFFSET
from .layout import JOINTS, ORIGIN, SERVOS
from .lib import union

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "description" / "harness_routes.yaml"

V = 2.0  # mm, the grid
LO, HI = np.array([-80.0, -60.0, -330.0]), np.array([80.0, 140.0, 330.0])  # the left half
CLEAR = 1.6  # mm, a lead's half thickness and a little
CLIP_PITCH = 35.0  # mm between clips along a stretch
REACH = 7.0  # mm: a clip stands on frame at most this far from the route
# a clip: the channel's inside (a lead 4.2 x 1.8 mm, two may share it), its walls and lips
CH_W, CH_H, CH_L, WALL, LIP = 4.8, 4.0, 6.0, 1.2, 0.7
SLOT = (9.0, 5.5)  # mm: a pass-through slot, the lead's plug through it
STRAP_PITCH = 50.0  # mm between strap loops along a run
WAIST_GAP = (
    np.array([37.7, 40.5]) + UPPER_OFFSET[2]
)  # mm: the pelvis's deck top to just above the torso's floor (world z)
# a strap loop: a bridge over a tunnel the tie threads through, across the run
ST_W, ST_H, ST_L, ST_WALL, ST_TOP = 11.0, 2.6, 6.0, 2.0, 1.6

# The electronics' cables: (name, kind, from, its link, to, its link, via points). World mm.
RUNS = [
    # the pack's XT60 lead out of its right end, through the hole in the chest plate behind the
    # right lip, down behind the plate and back over the computer's top into the bay, to the
    # servo fuse
    (
        "pack lead",
        "power",
        (28.0, -38.0, 181.0),
        "torso_link",
        tuple(el.power_face(el.FUSES[0])),
        "torso_link",
        [(14.0, -42.0, 172.0), (14.0, -30.0, 154.0), (-20.0, -30.0, 154.0)],
    ),
    # the computer's fuse out through the left side frame's window to the boost regulator
    (
        "boost in",
        "power",
        tuple(el.power_face(el.FUSES[1])),
        "torso_link",
        (-30.0, 47.0, 104.0),
        "torso_link",
        [(-20.0, 30.0, 96.0), (-20.0, 47.0, 96.0)],
    ),
    # its 19 V forward along the side frame's outside to the computer's jack, at the top of its
    # ports
    (
        "boost out",
        "power",
        (-26.0, 47.5, 110.0),
        "torso_link",
        (5.5, 47.0, 143.5),
        "torso_link",
        [],
    ),
    # the three USB leads: out of each adapter's USB-C, behind the boards, through the left
    # side frame's window and forward along its outside to the computer's USB-A ports: the upper
    # stack's two, the lower stack's upper one
    (
        "USB, upper",
        "signal",
        tuple(el.usb_c("upper")),
        "torso_link",
        (11.6, 47.0, sum(el.USB_A_Z[0]) / 2),
        "torso_link",
        [(-20.0, 47.0, 102.0)],
    ),
    (
        "USB, left leg",
        "signal",
        tuple(el.usb_c("left leg")),
        "torso_link",
        (3.6, 47.0, sum(el.USB_A_Z[0]) / 2),
        "torso_link",
        [(-14.0, 30.0, 66.0), (-20.0, 47.0, 74.0)],
    ),
    (
        "USB, right leg",
        "signal",
        tuple(el.usb_c("right leg")),
        "torso_link",
        (11.6, 47.0, sum(el.USB_A_Z[1]) / 2),
        "torso_link",
        [(-14.0, 0.0, 88.0), (-14.0, 30.0, 94.0), (-20.0, 47.0, 94.0)],
    ),
    # the IMU's cable from the inside of the pelvis's back wall up through the deck's window and
    # the waist into the bay, out through the right side frame's window and forward along its
    # outside, then back in through the window's front corner beside the computer's bottom
    # corner, to the 40-pin header on its bottom edge: routed to the window; the last 20-70 mm,
    # along the board's face under the module to the header's pin 1 end, is inside the
    # computer's outline (cad/harness.py IMU_TAIL)
    (
        "IMU cable",
        "signal",
        (-48.0, 0.0, 30.0),
        "pelvis",
        (8.0, -47.0, 61.0),
        "torso_link",
        [(-20.0, -30.0, 64.0), (-20.0, -47.0, 94.0)],
    ),
    # the camera's ribbon from the head down through the neck to the computer's camera
    # connector on its top edge
    (
        "camera ribbon",
        "signal",
        (24.0, 0.0, 280.0),
        "head_link",
        (1.0, sum(el.CAM1_Y) / 2, 152.0),
        "torso_link",
        [],
    ),
    # the e-stop's two wires to the relay's coil
    (
        "e-stop",
        "signal",
        (-20.0, 18.0, 160.0),
        "torso_link",
        tuple(el.power_face(el.RELAY)),
        "torso_link",
        [],
    ),
]


def _vox(m, shape):
    """Voxels inside a solid (world mm): each slice's polygons filled even-odd."""
    from PIL import Image, ImageDraw

    occ = np.zeros(shape, bool)
    for k in range(shape[2]):
        img = np.zeros(shape[:2], bool)
        for poly in m.slice(LO[2] + (k + 0.5) * V).to_polygons():
            im = Image.new("1", (shape[1], shape[0]), 0)
            pts = [((y - LO[1]) / V, (x - LO[0]) / V) for x, y in poly]
            ImageDraw.Draw(im).polygon(pts, fill=1)
            img ^= np.asarray(im, bool)
        occ[:, :, k] = img
    return occ


def _idx(p):
    n = np.ceil((HI - LO) / V).astype(int)
    return tuple(np.clip(((np.asarray(p) - LO) / V).astype(int), 0, n - 1))


def _pt(i):
    return LO + (np.asarray(i, float) + 0.5) * V


def _astar(cost, a, b, box=60):
    """The least-cost 26-connected path from voxel a to b, within their bounds grown by box."""
    lo = np.maximum(np.minimum(a, b) - box, 0)
    hi = np.minimum(np.maximum(a, b) + box + 1, cost.shape)
    sub = cost[lo[0] : hi[0], lo[1] : hi[1], lo[2] : hi[2]]
    A, B = tuple(np.array(a) - lo), tuple(np.array(b) - lo)
    steps = [
        ((i, j, k), np.sqrt(i * i + j * j + k * k))
        for i in (-1, 0, 1)
        for j in (-1, 0, 1)
        for k in (-1, 0, 1)
        if (i, j, k) != (0, 0, 0)
    ]

    def h(p):
        return np.sqrt(sum((p[t] - B[t]) ** 2 for t in range(3)))

    g, came, done, q = {A: 0.0}, {}, set(), [(h(A), A)]
    while q:
        _, p = heapq.heappop(q)
        if p == B:
            break
        if p in done:
            continue
        done.add(p)
        for (di, dj, dk), d in steps:
            n = (p[0] + di, p[1] + dj, p[2] + dk)
            if not all(0 <= n[t] < sub.shape[t] for t in range(3)):
                continue
            c = sub[n]
            if np.isfinite(c) and g[p] + d * c < g.get(n, np.inf):
                g[n], came[n] = g[p] + d * c, p
                heapq.heappush(q, (g[n] + h(n), n))
    if A != B and B not in came:
        return None
    path = [B]
    while path[-1] != A:
        path.append(came[path[-1]])
    return [tuple(int(v) for v in np.array(p) + lo) for p in path[::-1]]


def _free_near(free, p, r=12):
    i = np.array(_idx(p))
    lo, hi = np.maximum(i - r, 0), np.minimum(i + r + 1, free.shape)
    cand = np.argwhere(free[lo[0] : hi[0], lo[1] : hi[1], lo[2] : hi[2]])
    if not len(cand):
        return None
    return tuple(int(v) for v in cand[np.argmin(np.linalg.norm(cand + lo - i, axis=1))] + lo)


def _crossing(free, j, pa, pb):
    """Where a lead crosses joint j: on its axis, clear of the parts, nearer the lead's ends."""
    o, a = ORIGIN[JOINTS[j]["child"]], np.asarray(JOINTS[j]["axis"], float)
    best = None
    for t in np.arange(-90.0, 91.0, 1.0):
        q = o + t * a
        if free[_idx(q)]:
            c = np.linalg.norm(pa - q) + np.linalg.norm(q - pb) + 0.3 * abs(t)
            if best is None or c < best[0]:
                best = (c, _idx(q))
    return best[1] if best else None


def _links(start_link, crossed):
    """The link of each stretch between a lead's joint crossings."""
    out, cur = [start_link], start_link
    for j in crossed:
        cur = JOINTS[j]["child"] if JOINTS[j]["parent"] == cur else JOINTS[j]["parent"]
        out.append(cur)
    return out


def _smooth(P, k=4):
    Q = np.array(P, float)
    for _ in range(k):
        Q[1:-1] = (Q[:-2] + 2 * Q[1:-1] + Q[2:]) / 4
    return Q


def _length(P):
    return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))


def _surface(part, p, n):
    """Where a ray from p back along -n meets the part (world), or None."""
    from .shells import _cyl_along

    hit = _cyl_along(1.0, p + n * 2.0, p - n * (REACH + 2.0)) ^ part
    if hit.is_empty():
        return None
    v = np.asarray(hit.to_mesh().vert_properties)[:, :3]
    return p + n * (float(np.max((v - p) @ n)) - 0.0)


def route():
    from scipy import ndimage

    from . import frame, shells
    from . import servo as sv

    fp = frame.parts(wiring=False)
    F = {p.name: p.solid.translate(list(ORIGIN[p.link])) for p in fp}
    link_of = {p.name: p.link for p in fp}
    _, sh = shells.build(fp)
    shape = np.ceil((HI - LO) / V).astype(int)
    mir = [F[n].mirror([0, 1, 0]) for n in F if n.startswith("left_")]
    srv = [sv.body(s) for s in SERVOS.values()]
    srv += [m.mirror([0, 1, 0]) for m in srv]
    from .lib import span

    elec = [it.solid.translate(UPPER_OFFSET) for it in el.torso_items()]
    elec.extend(it.solid for it in el.pelvis_items())
    elec.append(span(*frame.COMPUTER).translate(UPPER_OFFSET))  # the computer, on end
    servo = _vox(union(*srv, *elec), shape)  # neither a servo nor a board can be crossed
    names = list(F)
    label = np.zeros(shape, np.int16)  # 1 + the frame part's index; -1 a right-side part
    for i, n in enumerate(names):
        label[_vox(F[n], shape)] = i + 1
    label[_vox(union(*mir), shape) & (label == 0)] = -1
    shw = [p.solid.translate(list(ORIGIN[p.link])) for p in sh]
    shell = _vox(union(*shw), shape)
    covered = _vox(union(*[m.hull() for m in shw]), shape)
    occ = servo | (label != 0)
    free = ~ndimage.binary_dilation(occ, iterations=int(np.ceil(CLEAR / V)))
    dist = ndimage.distance_transform_edt(free) * V
    cost = np.where(free, 1.0 + 0.6 * np.clip(dist - V, 0, 12.0), np.inf)  # hug the parts
    cost = np.where(free & ~covered, cost * 4.0, cost)  # under the shells where it can
    cost = np.where(free & ndimage.binary_dilation(shell), 60.0, cost)
    thru = ~ndimage.binary_dilation(servo) & ~free & (label > 0)  # a frame wall: a slot
    cost = np.where(thru, 300.0, cost)

    everything = union(*srv, *elec, *shw, *mir)
    blockers = {n: union(everything, *[F[m] for m in names if m != n]) for n in names}
    # Clips remain when the leads are out. Keep a straight tool path to the boards
    # on both sides, including the reflected copy of a clip on a paired chain.
    tools = union(*frame.board_tools(), *frame.switch_access()).translate(UPPER_OFFSET)
    blockers["torso"] = union(blockers["torso"], tools, tools.mirror([0, 1, 0]))

    def _clip(P, i, link, lead, chain, solid=None):
        """A clip at route point i on a frame part of `link`, or None where none fits."""
        solid = solid or clip_solid
        p, t = P[i], P[i + 1] - P[i - 1]
        t = t / np.linalg.norm(t)
        best = None
        lo_, hi_ = _idx(p - REACH), np.array(_idx(p + REACH)) + 1
        box = label[lo_[0] : hi_[0], lo_[1] : hi_[1], lo_[2] : hi_[2]]
        for k_, name in enumerate(names):
            if link_of[name] != link:
                continue
            cand = np.argwhere(box == k_ + 1)
            if len(cand):
                q = _pt(cand + lo_)
                dd = np.linalg.norm(q - p, axis=1)
                if best is None or dd.min() < best[0]:
                    best = (dd.min(), name, q[np.argmin(dd)])
        if best is None:
            return None
        _, name, q = best
        n = p - q
        n = n - (n @ t) * t
        if np.linalg.norm(n) < 1e-6:
            return None
        n = n / np.linalg.norm(n)
        s_ = _surface(F[name], p, n)
        if s_ is None or (solid(s_, n, t) ^ blockers[name]).volume() > 0.05:
            return None
        # nothing hangs into the gap between the pelvis's deck and the torso's floor, which
        # the waist turns across (the blockers are at the zero pose)
        bb = solid(s_, n, t).bounding_box()
        if (
            link == "torso_link"
            and bb[2] < WAIST_GAP[1]
            or link == "pelvis"
            and bb[5] > WAIST_GAP[0]
        ):
            return None
        return dict(
            part=name,
            at=s_.round(2).tolist(),
            n=n.round(4).tolist(),
            t=t.round(4).tolist(),
            lead=lead,
            both=chain.startswith("left") and not name.startswith("left_"),
        )

    # Short paths for the waist feeds and camera ribbon. Keep the same joint
    # crossings, shell penalties, pass-through costs and solid keepouts.
    short_cost = np.where(cost < 60, np.maximum(1, cost / 10), cost)
    leads, clips, slots = [], [], []
    for chain, (start, servos) in H.CHAINS.items():
        prev, prev_link = start, H.link_of_point(start)
        prev_name = "adapter" if start is H.LEG_ADAPTER else "power board"
        for s in servos:
            pa, pb = np.asarray(prev, float), H.connector(s)
            crossed = H.path(prev_link, SERVOS[s].link)
            way = [_free_near(free, pa)]
            way += [_crossing(free, j, pa, pb) for j in crossed]
            way += [_free_near(free, pb)]
            lead_cost = short_cost if s == "left_hip_roll" else cost
            stretches = []
            for a, b in zip(way[:-1], way[1:], strict=True):
                seg = _astar(lead_cost, a, b) if a and b else None
                if seg is None:
                    raise RuntimeError(f"no route for {chain}: {prev_name} to {s}")
                stretches.append(seg)
            for k, (seg, link) in enumerate(
                zip(stretches, _links(prev_link, crossed), strict=True)
            ):
                P = _smooth([_pt(i) for i in seg])
                # through a frame wall: a slot there
                run = [i for i, v in enumerate(seg) if thru[v]]
                if run:
                    c = _pt(seg[run[len(run) // 2]])
                    t = P[min(run[-1] + 1, len(P) - 1)] - P[max(run[0] - 1, 0)]
                    part = names[label[seg[run[len(run) // 2]]] - 1]
                    slots.append(
                        dict(
                            part=part,
                            at=c.round(1).tolist(),
                            along=(t / np.linalg.norm(t)).round(3).tolist(),
                            both=chain.startswith("left") and not part.startswith("left_"),
                        )
                    )
                # clips along the stretch, on its own link's frame: an anchor as near each end
                # as one fits, then one about every CLIP_PITCH between
                d_along = np.cumsum(np.r_[0, np.linalg.norm(np.diff(P, axis=0), axis=1)])
                L = d_along[-1]
                tried = {}

                def at(i, P=P, link=link, lead=f"{prev_name} - {s}", chain=chain, tried=tried):
                    if i not in tried:
                        tried[i] = _clip(P, i, link, lead, chain)
                    return tried[i]

                inner = [i for i in range(1, len(P) - 1)]
                placed = []
                for order in (inner, inner[::-1]):  # the two anchors
                    for i in order:
                        if abs(d_along[i] - d_along[order[0]]) > 0.45 * L:
                            break
                        if at(i):
                            placed.append(i)
                            break
                if len(placed) == 2 and placed[0] < placed[1]:
                    a_, b_ = placed
                    target = d_along[a_] + CLIP_PITCH
                    while target < d_along[b_] - 0.6 * CLIP_PITCH:
                        win = [i for i in inner if abs(d_along[i] - target) <= 10.0]
                        win.sort(key=lambda i, t=target: abs(d_along[i] - t))
                        got = next((i for i in win if at(i)), None)
                        if got is not None:
                            placed.append(got)
                        target += CLIP_PITCH
                for i in sorted(set(placed)):
                    clips.append(tried[i])
                stretches[k] = P
            P = np.concatenate([stretches[0]] + [x[1:] for x in stretches[1:]])
            leads.append(
                dict(
                    chain=chain,
                    frm=prev_name,
                    to=s,
                    crosses=list(crossed),
                    routed_mm=round(_length(P), 1),
                    path=P[::3].round(1).tolist(),
                )
            )
            print(f"{chain:9} {prev_name:20} -> {s:20} {_length(P):5.0f} mm", flush=True)
            prev, prev_link, prev_name = pb, SERVOS[s].link, s
    runs, straps = [], []
    for name, kind, a, a_link, b, b_link, via in RUNS:
        pa, pb = a + OFFSET[a_link], b + OFFSET[b_link]
        crossed = H.path(a_link, b_link)
        # (the via points are on the far side of any joint the run crosses)
        way = [_free_near(free, pa)] + [_crossing(free, j, pa, pb) for j in crossed]
        way += [_free_near(free, v + OFFSET[b_link]) for v in via] + [_free_near(free, pb)]
        # Lay the camera ribbon along the shortest free path between the
        # same neck crossings. Save slack for flexion on a 300 mm ribbon.
        # Preserve shell penalties, pass-through costs and all keepouts.
        run_cost = short_cost if name == "camera ribbon" else cost
        segs = []
        for u, w in zip(way[:-1], way[1:], strict=True):
            seg = _astar(run_cost, u, w) if u and w else None
            if seg is None:
                raise RuntimeError(f"no route for {name}")
            segs.append(seg)
        P = _smooth([_pt(i) for seg in segs for i in seg])
        d_along = np.cumsum(np.r_[0, np.linalg.norm(np.diff(P, axis=0), axis=1)])
        # a strap loop about every STRAP_PITCH, on whichever link's frame is there
        target = 15.0
        while target < d_along[-1] - 10.0:
            win = [i for i in range(1, len(P) - 1) if abs(d_along[i] - target) <= 12.0]
            win.sort(key=lambda i, t=target: abs(d_along[i] - t))
            for i in win:
                got = None
                for link in dict.fromkeys([a_link, b_link, *(JOINTS[j]["child"] for j in crossed)]):
                    got = _clip(P, i, link, name, "", strap_solid)
                    if got:
                        break
                if got:
                    got.pop("both", None)
                    got["run"] = got.pop("lead")
                    straps.append(got)
                    break
            target += STRAP_PITCH
        runs.append(
            dict(
                name=name,
                kind=kind,
                crosses=list(crossed),
                routed_mm=round(_length(P), 1),
                path=P[::3].round(1).tolist(),
            )
        )
        print(f"{'run':9} {name:20} {_length(P):5.0f} mm, {crossed}", flush=True)
    merged = []
    for sl in slots:
        if not any(
            m["part"] == sl["part"] and np.linalg.norm(np.subtract(m["at"], sl["at"])) < 8.0
            for m in merged
        ):
            merged.append(sl)
    return dict(leads=leads, clips=clips, slots=merged, runs=runs, straps=straps)


def clip_solid(at, n, t):
    """A clip standing on the frame at `at` (world), open along n, the lead running along t."""
    import manifold3d as mf

    at, n, t = (np.asarray(v, float) for v in (at, n, t))
    b = np.cross(n, t)
    R = np.column_stack([t, b, n])  # local (along, across, out) to world

    def box(lo, hi):
        c = (np.asarray(lo) + np.asarray(hi)) / 2
        m = mf.Manifold.cube(list(np.asarray(hi) - np.asarray(lo)), center=True)
        return m.transform(np.column_stack([R, at + R @ c]))

    w = CH_W / 2
    parts = [box((-CH_L / 2, -w - WALL, -1.0), (CH_L / 2, w + WALL, 0.6))]  # foot, into the frame
    for s in (-1, 1):
        y0, y1 = sorted((s * w, s * (w + WALL)))
        parts.append(box((-CH_L / 2, y0, 0.0), (CH_L / 2, y1, CH_H + 0.8)))
        l0, l1 = sorted((s * (w - LIP), s * (w + 0.3)))  # into the wall
        parts.append(box((-CH_L / 2, l0, CH_H), (CH_L / 2, l1, CH_H + 0.8)))
    return union(*parts)


def strap_solid(at, n, t):
    """A strap loop standing on the frame at `at` (world), its tunnel across the run (along t):
    a hook-and-loop tie threads through it and round the cables lying on its top."""
    import manifold3d as mf

    at, n, t = (np.asarray(v, float) for v in (at, n, t))
    b = np.cross(n, t)
    R = np.column_stack([t, b, n])

    def box(lo, hi):
        c = (np.asarray(lo) + np.asarray(hi)) / 2
        m = mf.Manifold.cube(list(np.asarray(hi) - np.asarray(lo)), center=True)
        return m.transform(np.column_stack([R, at + R @ c]))

    w = ST_W / 2 + ST_WALL
    outer = box((-w, -ST_L / 2, -1.0), (w, ST_L / 2, ST_H + ST_TOP))
    tunnel = box((-ST_W / 2, -ST_L, 0.0), (ST_W / 2, ST_L, ST_H))
    return outer - tunnel


def slot_solid(at, along, n_hint=(0.0, 0.0, 1.0)):
    """A rounded pass-through slot for a plug, its axis along the lead."""
    import manifold3d as mf

    at, a = np.asarray(at, float), np.asarray(along, float)
    sec = mf.CrossSection.square([SLOT[0] - SLOT[1], 0.01], center=True).offset(
        SLOT[1] / 2, mf.JoinType.Round, circular_segments=24
    )
    m = mf.Manifold.extrude(sec, 30.0).translate([0, 0, -15.0])
    z = a / np.linalg.norm(a)
    x = np.cross(np.asarray(n_hint, float), z)
    if np.linalg.norm(x) < 1e-3:
        x = np.cross([1.0, 0, 0], z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return m.transform(np.column_stack([x, y, z, at]))


def features(part: str, link_origin) -> tuple:
    """The clips to add to and the slots to cut from a frame part, in its link's frame."""
    W = load()
    o = -np.asarray(link_origin, float)
    m = np.array([1.0, -1.0, 1.0])
    add, cut = [], []
    for c in W["clips"]:
        if c["part"] != part:
            continue
        add.append(clip_solid(c["at"], c["n"], c["t"]).translate(list(o)))
        if c.get("both"):
            add.append(
                clip_solid(
                    np.multiply(c["at"], m), np.multiply(c["n"], m), np.multiply(c["t"], m)
                ).translate(list(o))
            )
    for st in W.get("straps", []):
        if st["part"] == part:
            add.append(strap_solid(st["at"], st["n"], st["t"]).translate(list(o)))
    for sl in W["slots"]:
        if sl["part"] != part:
            continue
        cut.append(slot_solid(sl["at"], sl["along"]).translate(list(o)))
        if sl.get("both"):
            cut.append(
                slot_solid(np.multiply(sl["at"], m), np.multiply(sl["along"], m)).translate(list(o))
            )
    return add, cut


def load() -> dict:
    if not OUT.exists():
        return dict(leads=[], clips=[], slots=[])
    return yaml.safe_load(OUT.read_text())


def main() -> int:
    data = route()
    head = (
        "# Generated by python -m cad.wiring: each bus lead's route at the zero pose (world mm,\n"
        "# every third point), and the clips and pass-through slots cad/frame.py adds for it.\n"
    )
    errors = H.check(H.table(data))
    target = OUT
    if errors:
        for message in errors:
            print(message)
        print("Keeping the fitted harness. Review the candidate before changing the frame.")
        target = ROOT / "outputs" / "reframe" / "candidate_routes.yaml"
        target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(head + yaml.safe_dump(data, sort_keys=False, width=100))
    print(
        f"wrote {target.relative_to(ROOT)}: {len(data['leads'])} leads, "
        f"{len(data['clips'])} clips, {len(data['slots'])} slots, {len(data['runs'])} runs, "
        f"{len(data['straps'])} strap loops"
    )
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
