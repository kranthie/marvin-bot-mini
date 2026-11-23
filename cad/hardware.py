"""The bought hardware drawn as solids: screws, heat-set inserts and bearings, placed in the parts'
holes, so the clearance check (cad/check.py) sees them and the assembly pictures show them.

Each part's hardware is counted in a `Hw`, a dict of name -> count that also carries the drawn
`items` (world frame, zero pose, while the part is built; its link's frame once the part is
finished, in `Part.extra["hardware"]`). Screws are ISO 4762 socket heads (the idler pins ISO 7380
button heads, which stand less proud of the plate), inserts the short
M2 x 3 and M3 x 3 heat-set kind, bearings 683s. A screw is drawn by its nominal diameter (its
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
INSERT_OD = {2.0: 3.2, 3.0: 4.0}  # the insert's outside, as its bore in the part
# a 683: the inner race's outside, the shields' bore and the outer race's land (the shields turn
# with the outer race, set 0.15 mm into its faces)
BEARING_683 = dict(d=3.0, inner=4.1, shield=4.5, land=6.0, od=7.0, w=3.0, recess=0.15)


@dataclass
class Item:
    """One drawn item. `grown`, 0.1 mm larger: a head or race that touches a part turning past
    it rubs. `into`: the joint whose servo it screws into (that overlap is its thread).
    `link`: its link when it isn't the part's (an idler's pin and inner race stay with the
    cradle the pin screws into, while the plate turns round them)."""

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


def screw(d: float, length: float, p, n, grow: float = 0.0, button: bool = False) -> mf.Manifold:
    """A socket (or button) head screw: its head's underside at p, the shank running `length`
    along n."""
    hd, hh = (BUTTON if button else HEAD)[d]
    g = grow
    m = _tube(d + 2 * g, 0, -g, length + g) + _tube(hd + 2 * g, 0, -hh - g, g)
    return _along(m, p, n)


def insert(d: float, length: float, p, n) -> mf.Manifold:
    """A heat-set insert for a d screw: from p, `length` along n."""
    return _along(_tube(INSERT_OD[d], d, 0, length), p, n)


def bearing_683(p, n, grow: float = 0.0) -> tuple[mf.Manifold, mf.Manifold]:
    """A 683's (inner race, outer race with its shields), from p, its width along n."""
    b, g = BEARING_683, grow
    inner = _tube(b["inner"] + 2 * g, b["d"] - 2 * g, -g, b["w"] + g)
    outer = _tube(b["od"] + 2 * g, b["land"] - 2 * g, -g, b["w"] + g)
    outer = outer + _tube(
        b["land"] + 1, b["shield"] - 2 * g, b["recess"] - g, b["w"] - b["recess"] + g
    )
    return _along(inner, p, n), _along(outer, p, n)


def shim(p, n, grow: float = 0.0) -> mf.Manifold:
    """A 3 x 5 x 0.5 mm shim washer, from p along n."""
    return _along(_tube(5.0 + 2 * grow, 3.2 - 2 * grow, -grow, 0.5 + grow), p, n)
