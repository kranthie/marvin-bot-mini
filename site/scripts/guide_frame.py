"""Full-frame review in the CAD zero pose (mm), following tools/render_assembly.py.

The offset vectors only separate overlapping items for inspection. They are
deliberately independent of insertion paths or tool-access certification.
"""

import numpy as np

from cad import drawing, frame, layout, servo
from cad.lib import box
from cad.tool_access_audit import _origin, shaft


def _group(part):
    side = part.name.partition("_")[0]
    return f"frame-{part.step}" + (f"-{side}" if side in ("left", "right") else "")


def _separation(part):
    name = part.name
    side = -1 if name.startswith("right_") else 1
    if part.step == 1:
        return (0, 0, 0)
    if part.step in (8, 14, 15):
        return (0, 0, 34)
    if part.step == 16 and any(w in name for w in ("shoulder", "arm", "hand")):
        return (0, side * 40, 0)
    if part.step >= 16:
        if name.startswith("head_ear_pod"):
            return (0, 38 if name.endswith("_l") else -38, 0)
        if name == "head_face_panel":
            return (14, 0, -22)
        return (-38 if name.endswith("_back") or "heel" in name else 38, 0, 0)
    if name.endswith("_sole"):
        return (0, side * 24, -54)
    if name.endswith("_jaw"):
        return (26, side * 36, -22)
    return (0, side * 24, -22 if part.step in (4, 5, 6, 7, 11, 12, 13) else 0)


def _equipment(name):
    if name.startswith(("battery", "hook-and-loop")):
        return (66, 0, 0)
    if name.startswith("BMS"):
        return (90, 0, 0)
    if name.startswith("M6 hex"):
        return (24, 0, 0)
    if name == "boost regulator":
        return (0, 48, 0)
    return (-42, 0, 0)


def _label(name):
    return name.replace("_", " ").capitalize()


def collect(parts, add):
    """Emit each print, installed servo and its hardware at the owning drawing's stage."""
    hosts = {p.link: p for p in parts if p.process != "cover" and p.material != "tpu"}
    case_offsets = {}
    for joint in layout.SERVOS.values():
        body = servo.body(joint)  # Already world space, including plugs and both horns.
        for mirror in (False, True) if joint.name.startswith("left_") else (False,):
            name, link = joint.name, joint.link
            axis = joint.axis_w
            if mirror:
                name = name.replace("left_", "right_", 1)
                link = link.replace("left_", "right_", 1)
                axis = axis * [1, -1, 1]
            host = hosts[link]
            offset = np.array(_separation(host)) + axis * 44
            case_offsets[name] = offset
            add(
                _group(host),
                f"{_label(name)} · {joint.model}",
                "servo",
                body.mirror([0, 1, 0]) if mirror else body,
                offset,
                stage=host.step,
            )

    for part in parts:
        group = _group(part)
        shift = np.array(_separation(part))
        kind = "shell" if part.process == "cover" else "print"
        label = _label(part.name)
        add(group, label, kind, part.solid.translate(_origin(part.link)), shift, stage=part.step)

        for item in part.extra.get("hardware", []):
            offset = shift.copy()
            hardware = item.name.replace(" x ", " × ")
            role = "screw"
            if item.access is not None:
                # On mirrored parts the recorded joint still names the left original.
                joint = item.into
                if part.name.startswith("right_"):
                    joint = joint.replace("left_", "right_", 1)
                if "(servo case)" in item.name:
                    offset = case_offsets[joint].copy()
                _, axis, sign, _ = shaft(item.solid, 3, 40)
                offset[axis] += 18 * sign
                hardware += f" · {_label(joint)}"
            elif part.process == "cover":
                # Separate inserts less than the cover and pull screws farther out.
                offset = shift * (0.25 if "insert" in item.name else 1.5)
                hardware += f" · {label}"
            else:
                role = "screw" if item.name.startswith("M6") else "other"
                offset = shift + _equipment(item.name)
            add(
                group,
                hardware,
                role,
                item.solid.translate(_origin(item.link)),
                offset,
                stage=part.step,
            )

        if part.step == 13:
            moving = part.name.endswith("_jaw")
            pad = frame.finger_pad(moving).translate(drawing.UPPER_OFFSET)
            if part.name.startswith("right_"):
                pad = pad.mirror([0, 1, 0])
            add(
                group,
                f"TPU finger pad · {label}",
                "print",
                pad,
                shift + [(-8 if moving else 8), 0, 0],
                stage=13,
            )

    # The equipment envelopes are in the skeleton, separate from the fasteners.
    # The board, computer and camera screws are listed only on the hardware sheet.
    for body in layout.SKEL["bodies"]:
        if body["budget"] in ("compute", "camera"):
            host = hosts[body["link"]]
            name = "Jetson" if body["budget"] == "compute" else "Camera"
            shape = box(
                np.array(body["size"]) * 1000, _origin(host.link) + np.array(body["xyz"]) * 1000
            )
            add(
                _group(host),
                f"{name} envelope",
                "other",
                shape,
                np.array(_separation(host)) + [40, 0, 0],
                stage=host.step,
            )
