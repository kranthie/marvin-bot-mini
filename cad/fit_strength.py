"""Screen experimental prints with separate meshes and no bond across the shin.

    python -m cad.fit_strength --size 2 --where --check
    python -m cad.fit_strength --host torso --size 3 --where --check

Case screws are tied to a rigid servo. The default also ties sleeve walls in
the same way as cad.fea. Use --screws-only to test loss of wall support.
No strength credit is taken for loose rails, friction or seam contact.
"""

import argparse
import math
from dataclasses import replace

from . import fea, fit_kit, layout

KNEE = ("left_thigh", "left_shin")
HOSTS = (*KNEE, "torso")


def members(host, mounts, followers, *, screws_only=False):
    pieces, _ = fit_kit.build_host(host, mounts, followers)
    group = []
    # The solver selects patches geometrically on the combined node set.
    patches = [
        p
        for p in host.extra["ifaces"]
        if not (screws_only and p["role"] == "case" and p["kind"] == "face")
    ]
    for name, solid in pieces.items():
        if name != host.name and not name.endswith("_cheek"):
            # Single-case rails only touch that servo. They cannot transmit
            # force to the next joint without relying on contact at the cut.
            continue
        components = [m for m in solid.decompose() if abs(m.volume()) > 1e-5]
        if len(components) != 1:
            raise fea.AnalysisError(f"{name} is not one solid")
        selected = patches if name == host.name else []
        group.append(replace(host, name=name, solid=components[0], extra={"ifaces": selected}))
    return group


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", choices=HOSTS, nargs="+", default=KNEE)
    ap.add_argument("--size", type=float, default=2.0)
    ap.add_argument("--where", action="store_true")
    ap.add_argument("--screws-only", action="store_true")
    ap.add_argument("--check", action="store_true", help="fail below the standard factor target")
    args = ap.parse_args()
    if not math.isfinite(args.size) or args.size <= 0:
        ap.error("mesh size must be positive and finite")
    mass, peak, joints, origin, parts = fea.setup()
    # The new cheeks add material that is absent from the standard URDF.
    mass = max(mass, layout.ROBOT["robot"]["mass_limit_kg"])
    print(f"Evaluating weight-dependent loads at {mass:.3f} kg.")
    scores = {}
    for host, mounts, followers in fit_kit.variants(parts):
        if host.name not in args.host:
            continue
        group = members(host, mounts, followers, screws_only=args.screws_only)
        loads = fea.cases(host.link, group, mass, peak, joints, origin)
        scores[host.name] = fea.check(host.link, group, loads, args, separate=True)
    if set(scores) != set(args.host) or not all(map(math.isfinite, scores.values())):
        raise fea.AnalysisError("missing strength result")
    print(f"Minimum factor {min(scores.values()):.3f}, target {fea.TARGET}. Unpowered trial only.")
    return int(args.check and min(scores.values()) < fea.TARGET)


if __name__ == "__main__":
    raise SystemExit(main())
