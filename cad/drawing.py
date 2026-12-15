"""Shop datums for the upper and lower assemblies, in mm.

The leg drawings use the pelvis frame. The upper assembly is dimensioned from a
plane 45 mm below the waist pivot. Put both drawings into their respective link
frames before assembling them. The waist servo case belongs to the pelvis and
its drive plate belongs to the torso, so they use different datums.
"""

from dataclasses import replace

import numpy as np

from . import layout

UPPER_OFFSET = layout.ORIGIN["torso_link"] - [0, 0, 45]


def _offsets():
    shifts = {"pelvis": np.zeros(3)}
    for link in layout.ORIGIN:  # layout resolves parents before children
        if link == "pelvis":
            continue
        parent = next(j["parent"] for j in layout.JOINTS.values() if j["child"] == link)
        shifts[link] = UPPER_OFFSET if link == "torso_link" else shifts[parent]
    return shifts


OFFSET = _offsets()
ORIGIN = {link: xyz - OFFSET[link] for link, xyz in layout.ORIGIN.items()}


def to_link(solid, link):
    return solid.translate(list(-ORIGIN[link]))


def _servo(servo, datum):
    matrix = servo.M.copy()
    matrix[:3, 3] -= OFFSET[datum]
    return replace(servo, M=matrix)


SERVOS = {name: _servo(s, s.link) for name, s in layout.SERVOS.items()}
WAIST_DRIVE = _servo(layout.SERVOS["waist_yaw"], "torso_link")
