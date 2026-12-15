"""The bought electronics, drawn where they go: the pack and its BMS, the three bus adapters, the
power board, the computer's boost regulator and the IMU.

Each is a box at its board's outline and its tallest part's height (from the makers' drawings and
listings; the ones marked `# to measure` are typical sizes), with the room its plugs need, drawn
as `Item`s in the hardware of the part it is fixed to, so the clearance check (cad/check.py) holds
them clear of the frame, the shells, the servos and each other through every pose. The cable runs
between them (cad/wiring.py) start and end at the points named here. World frame, millimetres,
zero pose.

Where they go (docs/decisions.md, 2026-12-03):

- the pack in the chest, in front of the computer's top, on the chest plate between two side
  lips, held by two hook-and-loop straps round the lips' front edges; its BMS on its front,
  between the straps;
- behind the computer, on the middle plate's back face (the bay the pack had), the three bus
  adapters and the power board, each on four printed standoffs, their parts facing back: the left
  leg's adapter low on the left, the right leg's low on the right, the upper body's above the
  left one, the power board above the right one;
- the boost regulator outside the left side frame, behind the computer's ports, under the belly
  shell, its 19 V lead forward to the computer's jack;
- the IMU on the inside of the pelvis's back wall, behind the waist servo, on foam tape.
"""

from __future__ import annotations

import manifold3d as mf
import numpy as np

from .hardware import Item


def _box(x, y, z) -> mf.Manifold:
    (x0, x1), (y0, y1), (z0, z1) = x, y, z
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def _union(*ms) -> mf.Manifold:
    return mf.Manifold.batch_boolean(list(ms), mf.OpType.Add)


def _item(name, *boxes, link="") -> Item:
    solid = _union(*[_box(*b) for b in boxes])
    grown = _union(*[_box(*[(lo - 0.1, hi + 0.1) for lo, hi in b]) for b in boxes])
    return Item(name, solid, grown, link=link)


# -------------------------------------------------------------------------------- the chest

# The chest plate (cad/frame.py CHEST_PLATE_X): the pack stands on its front face, on a ledge
PACK = ((19.4, 38.4), (-35.0, 35.0), (152.1, 207.1))  # 3S1P 18650: 19 x 70 x 55 # to measure
PACK_LEADS_Y = -35.0  # the XT60 and balance leads leave its right end (the cells' ends)
BMS = ((38.6, 43.0), (-26.0, 26.0), (167.6, 190.6))  # on the pack's front, foam tape # to measure
# the two straps across its front, round the lips' front edges (12.7 mm wide)
STRAPS_Z = ((153.5, 166.2), (192.6, 205.3))
LIP_Y = (35.3, 37.8)  # the side lips, either side of the pack
LIP_FRONT = 42.0  # the lips' front edge: the post each strap goes round
STRAP_SLOT_X = (38.5, 40.0)  # the slot behind each post
STRAP_T = 1.5

# ---------------------------------------------------------------------------- the back bay

MID_FACE = -11.6  # the middle plate's back face (cad/frame.py MID_X)
STANDOFF = 7.0  # printed standoffs: the boards' backs this far behind it, room for the cables
PCB = 1.6
# Waveshare Bus Servo Adapter (A): 42 x 33 mm, four 2.5 mm holes 37 x 28 apart, 2.5 mm in from
# the edges (its maker's drawing); the DC jack is its tallest part, taken as 11 mm # to measure.
# One long edge carries the two servo sockets (top entry), 5-28 mm along it, the other the DC
# jack, the power terminal and the USB-C socket, 28-37 mm along it (from the photo, about 1 mm):
# seen from its parts' side with the servo edge on the left, the USB-C is at the top and the
# sockets low. Turned the other way up, the USB-C is low and the sockets high.
ADAPTER = (33.0, 42.0)  # across (y) and up (z), standing on end
ADAPTER_H = 11.0
HOLE_IN = 2.5
# where each stands on the middle plate: (y range, z range, the servo edge's side, the USB-C's
# end, which follows from the side: seen from behind, +y is on the left). The two leg adapters'
# servo sockets face out, to the side frames, where their leads go down through the floor; the
# upper one's faces in, beside the power board's headers.
ADAPTERS = {
    "upper": ((6.0, 39.0), (96.5, 138.5), -1, "low"),
    "left leg": ((6.0, 39.0), (52.5, 94.5), +1, "high"),
    "right leg": ((-39.0, -6.0), (52.5, 94.5), -1, "low"),
}
USB_C_IN = 9.5  # the USB-C's centre from its end of the board
SOCKETS_OFF = 4.5  # the servo sockets' centre from the board's middle, towards the other end
# The power board: a 33 x 42 perfboard on the same standoffs, its holes 3 mm in from the corners,
# carrying the relay, the two fuse holders, the terminal strip and the upper bus's four headers.
POWER = ((-39.0, -6.0), (96.5, 138.5))
POWER_HOLE_IN = 3.0
# Keep the four corners clear for a 5 mm socket-head access path. The two fuses
# lie across the ends of the board, with the paired bus headers just inside them.
# These are envelope allocations. Confirm the actual footprints and pin locations
# on the purchased perfboard before drilling or soldering.
RELAY = ((-38.7, -23.7), (106.0, 128.5), 16.0)  # full 15 × 22.5 × 16 mm allowance
FUSES = [((-31.0, -12.0), (131.5, 138.5), 16.0), ((-31.0, -12.0), (96.5, 103.5), 16.0)]
TERMINALS = ((-23.2, -8.2), (109.75, 125.25), 10.0)
# Two pin rows nine 2.54 mm pitches apart, centred on the power board.
HEADERS = [((-22.8, -6.3), (103.62, 108.52), 10.0), ((-22.8, -6.3), (126.48, 131.38), 10.0)]

# -------------------------------------------------------------------- the left side, outside

# Pololu U3V70A-class boost regulator, 15.2 x 40.6 x 5.5 mm (its maker's drawing), on foam tape
# on the left side frame's outside, behind the computer's ports, under the belly shell
BOOST = ((-42.0, -26.8), (44.6, 50.3), (84.0, 125.0))

# ------------------------------------------------------------------------------- the pelvis

# Adafruit BNO085 breakout, 25.6 x 22.7 x 4.6 mm, on 0.8 mm foam tape on the inside of the
# pelvis's back wall (its face at x -56), behind the waist servo, below the deck, its long side
# across (the front plate carries the hip girdle's mounts)
IMU = ((-55.2, -50.6), (-12.8, 12.8), (7.0, 29.7))


def _pcb_x():
    back = MID_FACE - STANDOFF  # the board's back
    return back - PCB, back  # (front of the parts: back - PCB - height)


def adapter_holes(name: str) -> list[tuple[float, float]]:
    (y0, y1), (z0, z1), *_ = ADAPTERS[name]
    return [(y, z) for y in (y0 + HOLE_IN, y1 - HOLE_IN) for z in (z0 + HOLE_IN, z1 - HOLE_IN)]


def power_holes() -> list[tuple[float, float]]:
    (y0, y1), (z0, z1) = POWER
    i = POWER_HOLE_IN
    return [(y, z) for y in (y0 + i, y1 - i) for z in (z0 + i, z1 - i)]


def standoffs() -> list[tuple[float, float]]:
    """(y, z) of every board's standoff on the middle plate's back face."""
    return [p for n in ADAPTERS for p in adapter_holes(n)] + power_holes()


def usb_c(name: str) -> np.ndarray:
    """Where an adapter's USB-C plug's lead leaves it (its socket on the power edge)."""
    (y0, y1), (z0, z1), servo_side, end = ADAPTERS[name]
    pcb0, _ = _pcb_x()
    y = y0 if servo_side > 0 else y1  # the power edge: opposite the servo edge
    z = z0 + USB_C_IN if end == "low" else z1 - USB_C_IN
    return np.array([pcb0 - 1.6, y, z])


def servo_socket(name: str) -> np.ndarray:
    """Where an adapter's servo plugs' leads leave it (top entry, on the servo edge)."""
    (y0, y1), (z0, z1), servo_side, end = ADAPTERS[name]
    pcb0, _ = _pcb_x()
    y = y1 - 3.0 if servo_side > 0 else y0 + 3.0
    z = (z0 + z1) / 2 + (SOCKETS_OFF if end == "low" else -SOCKETS_OFF)
    return np.array([pcb0 - ADAPTER_H - 6.0, y, z])


def power_face(component) -> np.ndarray:
    """Centre of a power board component's outward face, in the torso drawing."""
    y, z, h = component
    return np.array([_pcb_x()[0] - h, sum(y) / 2, sum(z) / 2])


def headers() -> np.ndarray:
    """Shared routing point between the two header pairs, 6 mm out for their plugs."""
    return np.mean([power_face(pair) for pair in HEADERS], axis=0) - [6.0, 0.0, 0.0]


# ------------------------------------------------------------------ the computer's connectors

# The dev kit's carrier board stands on end (cad/frame.py COMPUTER): its ports' edge faces the left
# side frame (+y), the DC jack's end up, its parts forward. Positions scaled off NVIDIA's carrier
# board specification (SP-11324-001, figure 4-1; it dimensions only the outline, so about
# 0.3 mm), which also put the mounting holes where COMPUTER_HOLES has them. World mm.
CARRIER_PCB_X = (-2.5, -0.9)  # its back face on the computer's standoffs, then 1.6 mm
CARRIER_TOP_Z = 149.4  # the camera connectors' edge, 4.0 mm above the holes
CARRIER_PORTS_Y = 38.6  # the ports' edge, 17.0 mm out from the holes; the ports stand 1.8 out
# along the ports' edge, down from the top (z ranges): the DC jack (5.5 x 2.5 mm), DisplayPort,
# two stacks of two USB-A, RJ45, USB-C
JACK_Z = (138.8, 148.2)
USB_A_Z = ((99.8, 113.9), (82.8, 96.9))  # each a stack: a port near the board and one above it
USB_C_Z = (53.0, 61.9)
# the 40-pin header (2 x 20) along the bottom edge, its pins forward, 8.9 mm tall; which end
# is pin 1 is to read off the board's silkscreen
HEADER_40 = ((-0.9, 8.0), (-32.8, 18.0), (51.6, 56.8))
# the two 22-pin camera connectors on the top edge: CAM1 nearer the ports, CAM0 further in
CAM1_Y = (-3.2, 13.2)
CAM0_Y = (-28.1, -11.8)


# The e-stop switch behind its panel (cad/frame.py ESTOP_*), drawn as the room it may take: a base
# in the pod up to 40 mm across with its corners chamfered 4 mm, then a 30 x 29 mm contact block,
# 42.5 mm in all from the panel's front face. A 22 mm XB2-class switch with one contact block
# (its maker's datasheet) takes 42.5 mm and a body about 30 wide and 40 tall behind the panel:
# inside this. Its tip sits in a 1 mm pocket in the middle plate's back face.
ESTOP = (
    ((-51.0, -41.0), (-20.0, 20.0), (138.0, 170.0)),  # the base, its corners chamfered 4 mm
    ((-51.0, -41.0), (-16.0, 16.0), (134.0, 174.0)),
    ((-41.0, -11.5), (-15.0, 15.0), (139.5, 168.5)),  # the contact block
)


def torso_items() -> list[Item]:
    """The torso's electronics, drawn (world, zero pose)."""
    pcb0, pcb1 = _pcb_x()
    items = [
        _item("battery pack", PACK),
        _item("BMS board", BMS),
        _item("boost regulator", BOOST),
        _item("e-stop switch", *ESTOP),
    ]
    for z0, z1 in STRAPS_Z:  # across the pack's front, through the slots and round the posts
        x0 = PACK[0][1]
        bands = [((x0, x0 + STRAP_T), (-LIP_Y[0], LIP_Y[0]), (z0, z1))]
        for sy in (1, -1):
            a, b = sorted((sy * LIP_Y[0], sy * LIP_Y[1]))  # through the slot
            bands.append(((STRAP_SLOT_X[0] + 0.1, STRAP_SLOT_X[1] - 0.1), (a, b), (z0, z1)))
            a, b = sorted((sy * LIP_Y[1], sy * (LIP_Y[1] + STRAP_T)))  # round the post's outside
            bands.append(((STRAP_SLOT_X[0], LIP_FRONT + STRAP_T), (a, b), (z0, z1)))
            a, b = sorted((sy * LIP_Y[0], sy * (LIP_Y[1] + STRAP_T)))  # and its front
            bands.append(((LIP_FRONT, LIP_FRONT + STRAP_T), (a, b), (z0, z1)))
        items.append(_item("hook-and-loop strap, 12.7 x 200 mm (battery)", *bands))
    for name, ((y0, y1), (z0, z1), servo_side, _end) in ADAPTERS.items():
        board = ((pcb0, pcb1), (y0, y1), (z0, z1))
        parts = ((pcb0 - ADAPTER_H, pcb0), (y0 + 1.0, y1 - 1.0), (z0 + 1.0, z1 - 1.0))
        # the servo plugs, standing out of their top-entry sockets, leads bent along the edge
        sy = (y1 - 7.0, y1) if servo_side > 0 else (y0, y0 + 7.0)
        zc = (z0 + z1) / 2
        plugs = ((pcb0 - ADAPTER_H - 7.0, pcb0 - ADAPTER_H), sy, (zc - 14.0, zc + 6.0))
        # the USB-C plug: a right-angle head, its lead turned back towards the middle plate
        u = usb_c(name)
        dy = -1.0 if servo_side > 0 else 1.0
        head_y = sorted((u[1], u[1] + dy * 9.0))
        head = ((pcb0 - 3.4, MID_FACE - 0.5), tuple(head_y), (u[2] - 6.0, u[2] + 6.0))
        items.append(_item(f"bus adapter ({name})", board, parts, plugs, head))
    (y0, y1), (z0, z1) = POWER
    items.append(_item("power board", ((pcb0, pcb1), (y0, y1), (z0, z1))))
    for name, ((a0, a1), (b0, b1), h) in [
        ("relay", RELAY),
        ("fuse holder (servos, 20 A)", FUSES[0]),
        ("fuse holder (computer, 5 A)", FUSES[1]),
        ("terminal strip", TERMINALS),
    ]:
        items.append(_item(name, ((pcb0 - h, pcb0), (a0, a1), (b0, b1))))
    items.append(_item("bus headers", *[((pcb0 - h, pcb0), y, z) for y, z, h in HEADERS]))
    return items


def pelvis_items() -> list[Item]:
    return [_item("IMU", IMU)]


def counts(items: list[Item]) -> dict:
    """The drawn electronics as a part's hardware count."""
    out: dict = {}
    for it in items:
        out[it.name] = out.get(it.name, 0) + 1
    return out
