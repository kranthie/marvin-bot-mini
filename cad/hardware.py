"""The bought hardware drawn as solids: screws and heat-set inserts, placed in the parts' holes,
so the clearance check (cad/check.py) sees them and the assembly pictures show them.

Each part's hardware is counted in a `Hw`, a dict of name -> count that also carries the drawn
`items` (world frame, zero pose, while the part is built; its link's frame once the part is
finished, in `Part.extra["hardware"]`). Screws are ISO 7045 pan heads into the servos' cases,
ISO 7380 button heads into their horns and ISO 4762 socket heads elsewhere, inserts the short
M2 x 3 heat-set kind. A screw is drawn by its nominal diameter (its
thread is where it overlaps what it screws into) and an insert as a tube, so a screw that is too
long, a hole that isn't cut or a head that lands on a moving part shows as an overlap.
"""

from __future__ import annotations

from dataclasses import dataclass

import manifold3d as mf
import numpy as np

from .lib import SEGMENTS

HEAD = {2.0: (3.8, 2.0), 2.5: (4.5, 2.5), 3.0: (5.5, 3.0)}  # screw d: head d, head height
BUTTON = {3.0: (5.7, 1.65)}  # ISO 7380 button heads
PAN = {2.0: (4.0, 1.6)}  # ISO 7045 pan heads (and PA2.0 self-tappers' heads)
INSERT_OD = {2.0: 3.2, 3.0: 4.0}  # the insert's outside, as its bore in the part
NUT = {6.0: (10.0, 5.0)}  # ISO 4032 hex nuts: across flats, height


@dataclass
class Item:
    """One drawn item. `grown`, 0.1 mm larger: a head or race that touches a part turning past
    it rubs. `into`: the joint whose servo it screws into (that overlap is its thread).
    `link`: its link when it isn't the part's."""

    name: str
    solid: mf.Manifold
    grown: mf.Manifold | None = None  # 0.1 mm larger all round: what it touches
    into: str = ""
    link: str = ""
    access: mf.Manifold | None = None  # the room a hex key needs to reach its head

    def moved(self, f) -> Item:
        """The item with f applied to its solids."""
        g = None if self.grown is None else f(self.grown)
        a = None if self.access is None else f(self.access)
        return Item(self.name, f(self.solid), g, self.into, self.link, a)


class Hw(dict):
    """A part's hardware: name -> count, with the drawn items."""

    def __init__(self, counts=None, items=None):
        super().__init__(counts or {})
        self.drawn: list[Item] = list(items or [])

    @staticmethod
    def merged(*ds) -> Hw:
        out = Hw()
        for d in ds:
            for k, v in d.items():
                out[k] = out.get(k, 0) + v
            out.drawn += getattr(d, "drawn", [])
        return out


def _along(m: mf.Manifold, p, n) -> mf.Manifold:
    """A solid drawn along +z from the origin, turned to run along n from point p."""
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n)
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(z, n)
    s, c = float(np.linalg.norm(v)), float(z @ n)
    if s < 1e-9:
        R = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    else:
        k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]) / s
        R = np.eye(3) + s * k + (1 - c) * k @ k
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return m.transform(M[:3, :4].tolist())


def _tube(od: float, id_: float, z0: float, z1: float) -> mf.Manifold:
    m = mf.Manifold.cylinder(z1 - z0, od / 2, od / 2, SEGMENTS).translate([0, 0, z0])
    if id_ > 0:
        m = m - mf.Manifold.cylinder(z1 - z0 + 2, id_ / 2, id_ / 2, SEGMENTS).translate(
            [0, 0, z0 - 1]
        )
    return m


def screw(
    d: float, length: float, p, n, grow: float = 0.0, button: bool = False, pan: bool = False
) -> mf.Manifold:
    """A socket (or button, or pan) head screw: its head's underside at p, the shank running
    `length` along n."""
    hd, hh = (BUTTON if button else PAN if pan else HEAD)[d]
    g = grow
    m = _tube(d + 2 * g, 0, -g, length + g) + _tube(hd + 2 * g, 0, -hh - g, g)
    return _along(m, p, n)


def insert(d: float, length: float, p, n) -> mf.Manifold:
    """A heat-set insert for a d screw: from p, `length` along n."""
    return _along(_tube(INSERT_OD[d], d, 0, length), p, n)


def nut(d: float, p, n, grow: float = 0.0) -> mf.Manifold:
    """A hex nut for a d screw: from p, its height along n (along x, two corners at +-z)."""
    af, h = NUT[d]
    r = af / 2 / np.cos(np.pi / 6) + grow
    hexa = mf.CrossSection.circle(r, 6)  # corners on its x, which along x is +-z
    m = hexa.extrude(h + 2 * grow).translate([0, 0, -grow])
    m = m - mf.Manifold.cylinder(h + 4, d / 2, d / 2, SEGMENTS).translate([0, 0, -2])
    return _along(m, p, n)


def rod(d: float, path, grow: float = 0.0) -> mf.Manifold:
    """A bent rod d across along a polyline of points (an eye bolt, its thread at the start)."""
    r = d / 2 + grow
    beads = [mf.Manifold.sphere(r, SEGMENTS).translate(list(map(float, q))) for q in path]
    return mf.Manifold.batch_boolean(
        [mf.Manifold.batch_hull([a, b]) for a, b in zip(beads[:-1], beads[1:], strict=True)],
        mf.OpType.Add,
    )
