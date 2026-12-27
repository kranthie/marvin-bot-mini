"""Unpowered trial parts for the assembly guide, in the CAD zero pose (mm).

The fit kit splits the original hosts before they are oriented for printing.
Keep their assembled coordinates. Each offset shows the start of one local
move. The guide moves prefitted subassemblies together and supplies the
additional waypoints for the two bent torso driver paths.
"""

from collections import Counter

import numpy as np

from cad import fit_kit, knee_access, layout, torso_fit
from cad.tool_access_audit import _fasteners, _origin, shaft

HOSTS = {
    "left_thigh": ("thigh", "Left thigh"),
    "left_shin": ("shin", "Open left shin"),
    "torso": ("torso", "Open torso"),
}
JOINTS = {
    "left_hip_yaw": ("hip", "Hip yaw"),
    "left_knee": ("knee", "Knee"),
    "left_ankle_pitch": ("ankle", "Ankle pitch"),
    "left_shoulder_pitch": ("left", "Left shoulder"),
    "right_shoulder_pitch": ("right", "Right shoulder"),
    "neck_yaw": ("neck", "Neck yaw"),
}
SCREW_COUNTS = {
    "hip_screws": 4,
    "knee_fixed": 4,
    "knee_drive": 4,
    "ankle_fixed": 4,
    "ankle_drive": 4,
    "horn_follower": 4,
    "horn_drive": 4,
    "left_outward": 4,
    "right_outward": 4,
    **{f"{joint}_{step}": 2 for joint in ("left", "right", "neck") for step in ("bench", "inside")},
}


def _split_label(key, matrix):
    # "plus" in the STL filename means local servo +Y. That is forward
    # at the knee, rearward at the shoulders and rightward at the neck.
    direction = matrix[:3, 1] * (1 if key.endswith("_plus") else -1)
    where = {(1, 0, 0): "Forward", (-1, 0, 0): "Rear", (0, 1, 0): "Left", (0, -1, 0): "Right"}
    part = "seat" if key.startswith("seat_") else "rail"
    name = key.removeprefix("seat_").replace("_", " ")
    return f"{where[tuple(direction)]} {part} · {name}"


def _motor(joint, follower):
    # The frame stores only the left and central servo poses. Reflect the
    # whole unplugged case with its horns, as in the trial's to_host matrix.
    source = joint.replace("right_", "left_", 1)
    case = knee_access._servo(source, follower)
    if source != joint:
        case = case.mirror([0, 1, 0])
    return layout.SERVOS[source].model, case


def _leg_screws(host):
    for _, item, joint in _fasteners([host]):
        _, axis, sign, _ = shaft(item.solid, 3, 40)
        if item.name.endswith("(servo case)"):
            if joint == "left_hip_yaw":
                group, label = "hip_screws", "Hip yaw"
            else:
                code, name = JOINTS[joint]
                side = "drive" if sign > 0 else "fixed"
                group, label = f"{code}_{side}", f"{name} {side}"
        elif joint == "left_knee":
            side = "drive" if sign > 0 else "follower"
            group, label = f"horn_{side}", f"Knee {side} horn"
        else:
            raise ValueError(f"Unexpected trial hardware for {joint}")
        yield item, group, label, 18 * sign * np.eye(3)[axis]


def _torso_screws(host, matrices):
    # Classify against each local servo frame. Only the six screws nearest
    # the shafts carry the loose rear seats into the open torso.
    for item, joint, role, _, axis, sign in torso_fit._screws(host, matrices):
        code, name = JOINTS[joint]
        distance = {"inside": 16, "bench": 28, "outward": 18}[role]
        yield item, f"{code}_{role}", f"{name} {role}", distance * sign * np.eye(3)[axis]


def collect(parts, add):
    """Emit each trial piece and fastener once, separated by insertion step."""
    counts = Counter()
    for host, mounts, followers in fit_kit.variants(parts):
        if host.name not in HOSTS:
            continue
        prints, checks = fit_kit.build_host(host, mounts, followers)
        for joint, check in checks.items():
            if max(check[k] for k in ("seated_mm3", "sweep_mm3", "rail_path_mm3")) > 0.001:
                raise ValueError(f"Blocked trial entry for {joint}")
        origin = _origin(host.link)
        group, label = HOSTS[host.name]
        add(group, label, "print", prints.pop(host.name).translate(origin), [0, 0, 0])
        matrices = {j: fit_kit.to_host(host.link, j) for j in mounts}
        for joint, matrix in matrices.items():
            code, name = JOINTS[joint]
            side = matrix[:3, 2]
            model, motor = _motor(joint, joint in followers)
            group = f"{code}_servo" if host.name == "torso" else code
            add(group, f"{name} · {model}", "servo", motor, (side * 64).tolist())
            if joint == "left_ankle_pitch":
                cheek = prints.pop("left_ankle_pitch_cheek").translate(origin)
                add("cheek", "Long ankle side plate", "print", cheek, (side * 46).tolist())
            elif mounts[joint] == 8:
                for suffix in ("plus", "minus"):
                    key = f"{joint}_{suffix}"
                    rail = prints.pop(key).translate(origin)
                    group = "rails" if code == "knee" else f"{code}_rails"
                    add(group, _split_label(key, matrix), "print", rail, (side * 28).tolist())
            if host.name == "torso":
                for key in torso_fit.seat_names(joint):
                    seat = prints.pop(key).translate(origin)
                    label = _split_label(key, matrix)
                    add(f"{code}_seats", label, "seat", seat, (side * -14).tolist())
        if prints:
            raise ValueError(f"Unassigned trial prints: {list(prints)}")
        hardware = _torso_screws(host, matrices) if host.name == "torso" else _leg_screws(host)
        for item, group, name, offset in hardware:
            counts[group] += 1
            size = item.name.split(" ", 3)[:3]
            label = f"{name} {counts[group]} · {size[0]} × {size[2]}"
            solid = item.solid.translate(_origin(item.link))
            add(group, label, "screw", solid, offset.tolist())
    if counts != SCREW_COUNTS:
        raise ValueError(f"Trial screw groups no longer match the guide: {dict(counts)}")
