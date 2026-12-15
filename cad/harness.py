"""The servo buses' wiring: the daisy chains, each cable's length and the joints it crosses.

Each Feetech bus is a daisy chain of three-wire cables (ground, 12 V, data) with 5264-type
three-pin plugs, each servo carrying two sockets side by side in the bottom face of its case,
beside the shaft (cad/sts.py), the plugs standing out of the sleeve's open face. A leg's chain
starts at its bus adapter, the upper body's four (each arm, the neck, the waist) at the power
board's headers, all on the middle plate's back face behind the computer (cad/electronics.py);
the legs' 12 V runs from the power board down through the waist beside each leg's first lead.

A cable's length is its run between the two connectors (its route through the frame,
cad/wiring.py, plus SLACK for laying it into the clips; or, unrouted, the straight distance at
the zero pose times ROUTE), plus a service loop for every joint it crosses: the
loop's arc at LOOP_R from the axis over half the joint's range, plus LOOP_SLACK. The loops lie
in the gaps the shells leave at the joints and are held either side of the joint by the
frame's clips (cad/wiring.py). At the boards, budget the extra distance between the
mirrored trunk and each actual socket. Lengths are rounded up to the next STOCK length.

Usage:
  python -m cad.harness          # print the table
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

from . import electronics as el
from . import sts
from .drawing import UPPER_OFFSET
from .layout import JOINTS, RANGES, SERVOS

ROUTE = 1.35
SLACK = 1.1
LOOP_R, LOOP_SLACK = 15.0, 25.0  # mm
STOCK = (100, 150, 200, 300, 400, 600, 900)  # mm, the common lengths of 5264 three-pin leads

LEG_ADAPTER = (
    el.servo_socket("left leg") + UPPER_OFFSET
)  # world: behind the computer, on the middle plate
POWER_BOARD = el.headers() + UPPER_OFFSET  # the power board's headers, beside it
# the IMU cable's end inside the computer's outline, not routed (cad/wiring.py): from the side
# frame's window along the board's face to the 40-pin header's pin 1 end, the far end at most
IMU_TAIL = 70.0  # mm

CHAINS = {
    "left leg": (
        LEG_ADAPTER,
        [
            "left_hip_roll",
            "left_hip_pitch",
            "left_hip_yaw",
            "left_knee",
            "left_ankle_pitch",
            "left_ankle_roll",
        ],
    ),
    "left arm": (
        POWER_BOARD,
        [
            "left_shoulder_pitch",
            "left_shoulder_roll",
            "left_shoulder_yaw",
            "left_elbow",
            "left_wrist_yaw",
            "left_gripper",
        ],
    ),
    "neck": (POWER_BOARD, ["neck_yaw", "neck_pitch"]),
    "waist": (POWER_BOARD, ["waist_yaw"]),
}


def connector(j: str) -> np.ndarray:
    """Where a servo's bus plugs are: in its bottom face, beside the shaft."""
    p = sts.PLUG
    return SERVOS[j].at([sum(p["x"]) / 2, 0.0, p["z"][0]])


def link_of_point(name) -> str:
    return "torso_link" if name is LEG_ADAPTER or name is POWER_BOARD else SERVOS[name].link


def path(a: str, b: str) -> list[str]:
    """The joints between two links (through their common ancestor)."""
    parent = {j["child"]: (n, j["parent"]) for n, j in JOINTS.items()}

    def up(link):
        out = []
        while link in parent:
            n, link = parent[link]
            out.append((n, link))
        return out

    ua, ub = up(a), up(b)
    la = [a] + [p for _, p in ua]
    lb = [b] + [p for _, p in ub]
    common = next(x for x in la if x in lb)
    joints = [n for n, p in ua[: la.index(common)]] + [n for n, p in ub[: lb.index(common)]]
    return joints


def loop_mm(j: str) -> float:
    lo, hi = RANGES[j]
    return LOOP_R * math.radians(hi - lo) / 2 + LOOP_SLACK


def table(routes: dict | None = None) -> list[dict]:
    from . import wiring

    if routes is None:
        routes = wiring.load()
    routed = {(r["chain"], r["to"]): r["routed_mm"] for r in routes["leads"]}
    rows = []
    for chain, (start, servos) in CHAINS.items():
        prev_p, prev_link, prev_name = (
            start,
            link_of_point(start),
            "adapter" if start is LEG_ADAPTER else "power board",
        )
        for s in servos:
            p = connector(s)
            crossed = path(prev_link, SERVOS[s].link)
            run = routed.get((chain, s))
            run = run * SLACK if run else float(np.linalg.norm(p - prev_p)) * ROUTE
            loops = sum(loop_mm(j) for j in crossed)
            # Clip locations are mirrored. The plugs at the boards are not.
            # For the power-board fanout, allow for the offset between header
            # rows as well as the offset of the right trunk from board centre.
            for right in [False, True] if chain.startswith("left") else [False]:

                def on_side(name, right=right):
                    return name.replace("left", "right") if right else name

                need = run + loops
                if prev_link == "torso_link" and prev_name == "adapter" and right:
                    need += SLACK * np.linalg.norm(
                        el.servo_socket("right leg") + UPPER_OFFSET - LEG_ADAPTER * [1, -1, 1]
                    )
                if prev_name == "power board":
                    trunk = POWER_BOARD * [1, -1 if right else 1, 1]
                    need += SLACK * max(
                        np.linalg.norm(el.power_face(h) - [6, 0, 0] + UPPER_OFFSET - trunk)
                        for h in el.HEADERS
                    )
                rows.append(
                    dict(
                        chain=on_side(chain),
                        frm=on_side(prev_name),
                        to=on_side(s),
                        crosses=[on_side(j) for j in crossed],
                        mm=float(need),
                        stock=next((x for x in STOCK if x >= need), None),
                    )
                )
            prev_p, prev_link, prev_name = p, SERVOS[s].link, s
    # Allow a separate wire run from the terminal strip to each adapter
    # before following the corresponding servo trunk down to the hip.
    terminal = el.power_face(el.TERMINALS)
    for side in ("left", "right"):
        key = f"{side} leg"
        first = next(r for r in rows if r["chain"] == key)
        feed = first["mm"] + ROUTE * float(np.linalg.norm(terminal - el.servo_socket(key)))
        rows.append(dict(first, chain=f"{side} power", frm="power board", stock=None, mm=feed))
    # the electronics' cables
    for r in routes.get("runs", []):
        loops = sum(loop_mm(j) for j in r["crosses"])
        rows.append(
            dict(
                chain=r["name"],
                frm=r["kind"],
                to="",
                crosses=r["crosses"],
                mm=r["routed_mm"] * SLACK + loops + (IMU_TAIL if r["name"] == "IMU cable" else 0),
                stock=None,
            )
        )
    return rows


def counts(rows) -> dict:
    """Leads by stock length including the separate left and right connector allowances."""
    out: dict = {}
    for r in rows:
        if r["stock"] is None:
            continue
        out[r["stock"]] = out.get(r["stock"], 0) + 1
    return dict(sorted(out.items()))


def check(rows) -> list[str]:
    """The lead counts copied into docs/assembly.md and the BOM's servo-cables line, against
    these (the routes, description/harness_routes.yaml, are committed; routing them takes
    minutes, so cad.wiring is run by hand after a frame change and this checks what follows)."""
    import re  # noqa: PLC0415

    from openpyxl import load_workbook  # noqa: PLC0415

    root = Path(__file__).resolve().parents[1]
    n = counts(rows)
    errors = []
    if sum(n.values()) != 27:
        errors.append("every servo must have a lead within the available stock lengths")
    doc = (root / "docs" / "assembly.md").read_text()
    words = re.search(r"In all (\d+) leads: ([^,]+(?:, [^,]+)*?)(?:,| and) (\d+ x \d+) mm", doc)
    listed = re.findall(r"(\d+) x (\d+)", doc[words.start() : words.end()]) if words else []
    if {int(k): int(c) for c, k in listed} != n or int(words.group(1)) != sum(n.values()):
        errors.append(f"docs/assembly.md lead counts differ from {n}")
    long = {k: c for k, c in n.items() if k > 215}  # the servos come with 215 mm leads
    ws = load_workbook(root / "bom" / "bom.xlsx")["Servos"]
    line = next(str(r[1]) for r in ws.iter_rows(values_only=True) if r[0] == "servo-cables")
    found = {int(k): int(c) for c, k in re.findall(r"(\d+) x (\d+)", line)}
    if found != long:
        errors.append(f"bom.xlsx servo-cables lists {found}, the routes need {long}")
    return errors


def main() -> int:
    rows = table()
    if "--check" in sys.argv:
        errors = check(rows)
        for e in errors:
            print(e)
        print("FAIL" if errors else "OK")
        return 1 if errors else 0
    print(f"{'chain':10} {'from':20} {'to':20} {'mm':>5} {'lead':>5}  joints crossed")
    for r in rows:
        stock = f"{r['stock']}" if r["stock"] else "wire"
        crossed = ", ".join(r["crosses"]) or "-"
        print(f"{r['chain']:10} {r['frm']:20} {r['to']:20} {r['mm']:5.0f} {stock:>5}  {crossed}")
    print("leads (both sides):", ", ".join(f"{n} x {k} mm" for k, n in counts(rows).items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
