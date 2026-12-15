"""Clearance check: move every joint through its range and report parts that collide.

Each joint is taken to both ends of its range and half of each end (the others at zero), plus a few
combined poses (a deep squat, arms forward and in, a reach across the chest). In each pose every
part and servo case is compared with those on other links it can reach: within a limb, a limb
against the body it hangs from, the pelvis and leg against the upper body, and the arm against
the pelvis and the leg while the leg stands straight. A leg swung out meets a hanging arm,
which the policies handle through self-collision. A joint that
another's angle limits (robot.yaml: coupled_limits) is held at its lowest allowed angle where a pose
leaves it at zero below that. A pair fails when their overlap is more than MIN_CM3: mating faces (a
horn plate on its horn, a sleeve on its case's face) touch without overlapping. Every part must also
be one piece, and no shell may cut into the frame it covers. Two covers on one link, such as
a helmet and its glued trim, use the tighter HW_CM3 threshold.
The drawn hardware (cad/hardware.py) is checked with them, at HW_CM3: through the poses against
the parts and servos of other links; at the zero pose against its own link, where it may meet
only the servo it screws into (a hole not cut, a screw too long or a buried head shows), and
grown 0.1 mm against other links (a screw head that a turning part rubs). Each part's drawn
items must match its hardware count.

Usage:
  python -m cad.check            # frame and shells
  python -m cad.check --frame    # the frame only
"""

from __future__ import annotations

import argparse
import sys

import numpy as np

from . import servo as sv
from .layout import JOINTS, RANGES, ROBOT, SERVOS, to_link
from .lib import Part

MIN_CM3 = 0.05
HW_CM3 = 0.0003  # 0.3 mm³: a drawn screw or insert overlaps only what it screws into


def _rot(axis, q: float) -> np.ndarray:
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * k + (1 - np.cos(q)) * k @ k


def link_poses(q: dict) -> dict[str, np.ndarray]:
    """World 4x4 of every link (left side and centre) for joint angles q (degrees)."""
    out = {"pelvis": np.eye(4)}
    pending = dict(JOINTS)
    while pending:
        for name, j in list(pending.items()):
            if j["parent"] not in out:
                continue
            T = np.eye(4)
            T[:3, 3] = j["xyz"]
            R = np.eye(4)
            R[:3, :3] = _rot(j["axis"], np.radians(q.get(name, 0.0)))
            out[j["child"]] = out[j["parent"]] @ T @ R
            del pending[name]
    return out


def group(link: str) -> str:
    if link.startswith("left_"):
        rest = link[5:]
        return (
            "arm" if rest.startswith(("shoulder", "upper_arm", "forearm", "palm", "jaw")) else "leg"
        )
    return "pelvis" if link == "pelvis" else "upper"


def checked(a: str, b: str, leg_moved: bool = True) -> bool:
    """Whether links a and b are compared; the arm against the pelvis and the leg only in the
    poses that leave the leg standing straight."""
    ga, gb = group(a), group(b)
    if ga == gb:
        return True
    pair = {ga, gb}
    if pair in ({"arm", "leg"}, {"arm", "pelvis"}):
        return not leg_moved
    return pair in ({"pelvis", "upper"}, {"leg", "pelvis"}, {"leg", "upper"}, {"arm", "upper"})


COUPLED = [
    {k: (v.replace("{side}", "left") if isinstance(v, str) else v) for k, v in c.items()}
    for c in ROBOT.get("coupled_limits", [])
]


def lowest(joint: str, q: dict) -> float:
    """A joint's lowest angle in pose q: its range, raised by any coupled limit."""
    lo = RANGES[joint][0]
    for c in COUPLED:
        if c["joint"] == joint:
            pts = np.array(c["min"], float)
            lo = max(lo, float(np.interp(q.get(c["by"], 0.0), pts[:, 0], pts[:, 1])))
    return lo


def allowed(q: dict) -> dict:
    """Pose q with each coupled joint it leaves below its lowest allowed angle raised to it."""
    out = dict(q)
    for c in COUPLED:
        out[c["joint"]] = max(out.get(c["joint"], 0.0), lowest(c["joint"], q))
    return out


def poses() -> list[tuple[str, dict]]:
    out = [("zero", {})]  # check() raises the coupled joints to their limits (allowed)
    for name, (lo, hi) in RANGES.items():
        if name not in JOINTS:
            continue
        for q in (lo, lo / 2, hi / 2, hi):
            if q and q >= lowest(name, {}):
                out.append((f"{name} {q:+.0f}", {name: q}))
    for c in COUPLED:
        pts = c["min"]
        mids = [[(a[0] + b[0]) / 2, (a[1] + b[1]) / 2] for a, b in zip(pts, pts[1:], strict=False)]
        for by, q in pts + mids:
            out.append(
                (f"{c['joint']} {q:+.0f} at {c['by']} {by:+.0f}", {c["by"]: by, c["joint"]: q})
            )
    out += [
        ("squat", {"left_hip_pitch": 100, "left_knee": 120, "left_ankle_pitch": -30}),
        # The foot's upper follower screw comes closest to the shin between
        # neutral and half travel, well away from either pitch limit.
        ("ankle follower screw", {"left_ankle_pitch": 5.5}),
        ("arm forward, elbow bent", {"left_shoulder_pitch": 90, "left_elbow": 120}),
        (
            "arm across the chest",
            {
                "left_shoulder_pitch": 60,
                "left_shoulder_roll": -15,
                "left_shoulder_yaw": 60,
                "left_elbow": 100,
            },
        ),
        ("arm up", {"left_shoulder_pitch": 180}),
        ("arm out, elbow bent", {"left_shoulder_roll": 90, "left_elbow": 130}),
        ("leg out and twisted", {"left_hip_roll": 45, "left_hip_yaw": 45}),
        ("wrist and grip", {"left_elbow": 90, "left_wrist_yaw": 150, "left_gripper": 60}),
        ("head down and turned", {"neck_yaw": 80, "neck_pitch": RANGES["neck_pitch"][1]}),
        ("head up and turned", {"neck_yaw": -80, "neck_pitch": RANGES["neck_pitch"][0]}),
    ]
    return out


def solids(parts: list[Part]) -> list[tuple[str, str, object]]:
    """(name, link, solid in link frame) for the parts and every servo case."""
    out = [(p.name, p.link, p.solid) for p in parts]
    for s in SERVOS.values():
        out.append((f"{s.name} servo", s.link, to_link(sv.body(s), s.link)))
    return out


def hardware_items(parts: list[Part]) -> list[tuple[str, object]]:
    """(label, Item) for every drawn screw and insert."""
    return [(f"{p.name}: {it.name}", it) for p in parts for it in p.extra.get("hardware", [])]


def _boxes_apart(a, b) -> bool:
    a, b = np.array(a.bounding_box()), np.array(b.bounding_box())
    return bool(np.any(a[3:] < b[:3]) or np.any(b[3:] < a[:3]))


def _exempt(it, name: str) -> bool:
    """What an item may meet: the servo it screws into."""
    return name == f"{it.into} servo"


def fasteners(parts: list[Part]) -> list[str]:
    """The drawn hardware at the zero pose: on its own link, it may overlap nothing but the
    servo it screws into (a hole not cut, a screw too long or a head buried in the part shows
    here); grown 0.1 mm, it may touch nothing on another link (a screw head that a turning part
    rubs on)."""
    from .layout import ORIGIN  # noqa: PLC0415

    def world(m, link):
        return m.translate(list(ORIGIN[link]))

    things = [(name, link, world(m, link)) for name, link, m in solids(parts)]
    hw = [(lb, it.moved(lambda m, k=it.link: world(m, k))) for lb, it in hardware_items(parts)]
    errors = []
    for label, it in hw:
        for name, link, m in things:
            if _exempt(it, name):
                continue
            if link == it.link:
                if _boxes_apart(it.solid, m):
                    continue
                v = (it.solid ^ m).volume() / 1000.0
                if v > HW_CM3:
                    errors.append(f"{'hardware':32} {label} x {name}: {v * 1000:.1f} mm³")
            elif it.grown is not None and checked(it.link, link):
                if _boxes_apart(it.grown, m):
                    continue
                v = (it.grown ^ m).volume() / 1000.0
                if v > HW_CM3:
                    errors.append(f"{'hardware touches':32} {label} x {name}: {v * 1000:.1f} mm³")
        for label2, it2 in hw:
            if it2.link == it.link or it.grown is None or label2 <= label or _exempt(it, it2.name):
                continue
            if not checked(it.link, it2.link) or _boxes_apart(it.grown, it2.solid):
                continue
            v = (it.grown ^ it2.solid).volume() / 1000.0
            if v > HW_CM3:
                errors.append(f"{'hardware touches':32} {label} x {label2}: {v * 1000:.1f} mm³")
    return errors


def counts(parts: list[Part]) -> list[str]:
    """Every screw and insert a part counts is drawn, and nothing more."""
    errors = []
    for p in parts:
        drawn: dict = {}
        for it in p.extra.get("hardware", []):
            drawn[it.name] = drawn.get(it.name, 0) + 1
        counted = {k for k in p.hardware if k.split()[0] in DRAWN and not k.endswith(UNDRAWN)}
        for k in set(drawn) | counted:
            if drawn.get(k, 0) != p.hardware.get(k, 0):
                n, c = drawn.get(k, 0), p.hardware.get(k, 0)
                errors.append(f"{'hardware count':32} {p.name}: {k} drawn {n}, counted {c}")
    return errors


# the hardware drawn (by its name's first word); the rest (the computer's and camera's screws,
# straps, pads) is counted only
DRAWN = ("M3", "M2")
UNDRAWN = ("(computer)", "(camera)")


def own_link(parts: list[Part]) -> list[str]:
    """Check each shell against its frame, servo and the other shells on the same link.

    Mating faces can touch. Glued inserts and adjacent shell halves must occupy
    separate volumes, even when both parts are optional covers.
    """
    items = solids(parts)
    printed = {p.name for p in parts}
    covers = {p.name for p in parts if p.process == "cover"}
    errors = []
    for p in parts:
        if p.process != "cover":
            continue
        for name, link, m in items:
            if link != p.link or (name in covers and name <= p.name):
                continue
            v = (p.solid ^ m).volume() / 1000.0
            if v > (HW_CM3 if name in printed else MIN_CM3):
                errors.append(f"{'own link':32} {p.name} x {name}: {v:.4f} cm³")
    return errors


def check(parts: list[Part], verbose: bool = False) -> list[str]:
    items = solids(parts)
    n_solid = len(items)
    hw = {}  # index in items -> the drawn hardware there
    for label, it in hardware_items(parts):
        hw[len(items)] = it
        items.append((label, it.link, it.solid))
    pairs = [
        (i, k)
        for i in range(len(items))
        for k in range(i + 1, len(items))
        if items[i][1] != items[k][1]
        and checked(items[i][1], items[k][1], leg_moved=False)
        and not (i in hw and k in hw)  # hardware against hardware: at the zero pose (fasteners)
        and not (i in hw and _exempt(hw[i], items[k][0]))
        and not (k in hw and _exempt(hw[k], items[i][0]))
    ]
    limit = {(i, k): MIN_CM3 if k < n_solid else HW_CM3 for i, k in pairs}
    errors = []
    seen = set()
    leg_joints = {n for n, j in JOINTS.items() if group(j["child"]) == "leg"}
    for label, q in poses():
        T = link_poses(allowed(q))
        placed = [m.transform(T[link][:3, :4].tolist()) for _, link, m in items]
        boxes = [np.array(p.bounding_box()) for p in placed]
        leg_moved = any(q.get(n) for n in leg_joints)
        for i, k in pairs:
            if not checked(items[i][1], items[k][1], leg_moved):
                continue
            a, b = boxes[i], boxes[k]
            if np.any(a[3:] < b[:3]) or np.any(b[3:] < a[:3]):
                continue
            v = (placed[i] ^ placed[k]).volume() / 1000.0
            if v > limit[i, k]:
                key = (items[i][0], items[k][0])
                msg = f"{label:32} {items[i][0]} x {items[k][0]}: {v:.4f} cm³"
                if verbose or key not in seen:
                    errors.append(msg)
                seen.add(key)
    return errors


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--frame", action="store_true", help="the frame only, no shells")
    ap.add_argument("-v", "--verbose", action="store_true", help="every pose a pair collides in")
    args = ap.parse_args()
    from . import frame

    parts = frame.parts()
    if not args.frame:
        from . import shells

        framed, covers = shells.build(parts)
        parts = framed + covers
    # every part one piece: a boss or hook over a window, or a cut that splits a part, shows here
    errors = [
        f"{'pieces':32} {p.name}: {n} separate pieces"
        for p in parts
        if (n := len(p.solid.decompose())) > 1
    ]
    errors += (own_link(parts) if not args.frame else []) + check(parts, args.verbose)
    errors += counts(parts) + fasteners(parts)
    for e in errors:
        print(e)
    print(f"{len(poses())} poses, {len(errors)} collisions")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
