"""Alternate servo mounts for unpowered fit trials only.

    python -m cad.fit_kit --out outputs/fit-kit --host left_thigh left_shin

The variants replace the corresponding whole prints for this test. They reuse
the same material and screws. Never mix these STLs into the normal print folder.
The original stress analysis does not cover a separable sleeve or shin.
"""

import argparse
import io
import json
from collections import Counter
from dataclasses import replace
from pathlib import Path

import numpy as np
import trimesh

from . import knee_access, layout, sts, torso_fit
from .build import all_parts
from .case_access import drive_sweep, overlap_mm3
from .export import lay_flat, print_stl
from .lib import cyl, plate, poly, rounded, span, transform, union
from .tool_access_audit import _fasteners, _origin, shaft

LAND = -0.45  # 2.2 mm of side wall below the drive tabs
PLAY = 0.20  # mm per end of a removable rail, never under its bearing surface
SIDE = 0.10  # minimum nominal approach clearance at each side of the case


def to_host(link, joint):
    """Rigid map from local servo mm to the printed link, including reflection."""
    servo = layout.SERVOS[joint.replace("right_", "left_", 1)]
    m = servo.M.copy()
    if joint.startswith("right_"):
        m[1] *= -1
    m[:3, 3] -= _origin(link)
    return m


def split_mount(solid, joint, link):
    """Separate the drive cheek of a shin or the two screw-bearing top rails."""
    m = to_host(link, joint)
    local = transform(solid, np.linalg.inv(m))
    src = joint.replace("right_", "left_", 1)
    if src == "left_ankle_pitch":
        # The knee yoke crosses the entire entry path. Its outer cheek
        # also carries the drive-side tabs of the ankle case.
        # Cut through the continuous wall below the tab face. A coplanar
        # split at the drive face can leave needle-like wedges at the corners.
        cheek, base = local.split_by_plane([0, 0, 1], LAND)
        return transform(base, m), {f"{joint}_cheek": transform(cheek, m)}

    # Retain a continuous length of sidewall under each pair of tabs. On
    # heavy sleeves also remove the lip up to the far edge of the cavity.
    end = 35.5 if layout.SERVOS[src].model == "STS3250" else 32.0
    pieces = {}

    def slot(sign, pad):
        return span(
            (5.6 - pad, end + pad),
            (sign * (7.85 - pad), sign * (15.05 + pad)),
            (LAND, 4.05 + pad),
        )

    for sign, side in ((1, "plus"), (-1, "minus")):
        rail = local ^ slot(sign, 0.0)
        pieces[f"{joint}_{side}"] = transform(rail, m)
        local = local - slot(sign, PLAY)
    return transform(local, m), pieces


def cheek_backing(host):
    """Carry ankle torque up to the knee drive horn without crossing the split."""
    # Left shin coordinates, in mm. Close the two lightening windows, keeping
    # the shaft opening and all existing fastener recesses. The stiffeners run
    # to the edge of the ankle case and taper away from the knee servo.
    edge = 16.8
    shoulder = 8.3
    outline = [(-edge, -83), (edge, -83), (edge, -12), (11.5, 2), (-11.5, 2), (-edge, -12)]
    backing = plate(rounded(poly(outline), 3), "y", 21.6, 5)
    backing -= cyl(6, 30, "y", (0, 20, 0))
    profile = [
        (26.6, -84.55),
        (26.6, -7),
        (21.6, -7),
        (21.6, -29),
        (20.1, -38),
        (14.75, -64),
        (14.75, -84.55),
    ]
    rib = rounded(poly(profile), 1.8)
    solid = union(
        backing,
        span((-14.7, 14.7), (19.2, 24), (-100, -78)),
        plate(rib, "x", -edge, edge - shoulder),
        plate(rib, "x", shoulder, edge - shoulder),
    )
    # At 135 degrees of knee flexion the back of the thigh cover passes
    # through the rear rib. Ease the transition on both sides of its path.
    relief = [(-23, -62), (-edge, -62), (-13, -53), (-13, -33), (-edge, -24), (-23, -24)]
    solid -= plate(rounded(poly(relief), 4), "y", 12, 20)
    if host.name.startswith("right_"):
        solid = solid.mirror([0, 1, 0])
    for item in host.extra["hardware"]:
        if item.access is not None:
            solid -= item.access
    return solid


def _entry(solid, joint, link):
    m = to_host(link, joint)
    local = transform(solid, np.linalg.inv(m))
    # Leave the follower-side seats at their original height. Trim only
    # web material protruding into the padded approach.
    path = span(
        (sts.X0 - SIDE, sts.X1 + SIDE),
        (-sts.W2 - SIDE, sts.W2 + SIDE),
        (sts.HIGH_Z[0], local.bounding_box()[5] + 1),
    )
    label = sts.BOTTOM_LABEL
    relief = span(
        (label["x"][0] - SIDE, label["x"][1] + SIDE),
        (-label["y"] - SIDE, label["y"] + SIDE),
        (label["z"] - SIDE, sts.HIGH_Z[0] + 1),
    )
    return transform(local - union(path, relief), m)


def arm_ports(host):
    """Open only the remote wall across an empty elbow sleeve.

    The M2 screws sit in the shoulder yaw tabs. Before the elbow goes
    in, a driver can reach the heads through ports in the far wall.
    """
    ports = []
    for _, item, joint in _fasteners([host]):
        if not joint.endswith("_shoulder_yaw") or not item.name.endswith("(servo case)"):
            continue
        head, axis, sign, port = shaft(item.solid, 3.6, 160)
        if axis != 2 or sign != -1:
            continue
        if item.link != host.link:
            raise ValueError("expected case screw in its host link frame")
        hit = port ^ host.solid
        lo, hi = np.array(hit.bounding_box()).reshape(2, 3)
        if head[axis] - hi[axis] < 35 or not np.isclose(hi[axis] - lo[axis], 2.4, atol=0.01):
            raise ValueError(f"{joint}: inspect wall before cutting driver ports")
        ports.append(port)
    if len(ports) != 4:
        raise ValueError("expected four shoulder yaw case screws")
    return union(*ports)


def variants(parts):
    """Yield a host, the number of case screws for each joint and follower set."""
    screws = list(_fasteners(parts))
    follows = {j for _, item, j in screws if item.name.endswith("(follower horn)")}
    for host in parts:
        mounts = Counter(
            j for h, item, j in screws if h is host and item.name.endswith("(servo case)")
        )
        if mounts:
            yield host, mounts, follows


def build_host(host, mounts, followers):
    trunk = host.solid
    if host.name.endswith("_upper_arm"):
        trunk = trunk - arm_ports(host)
    extras = {}
    for name, count in mounts.items():
        if count == 8:
            trunk, pieces = split_mount(trunk, name, host.link)
            extras.update(pieces)
        elif count != 4:
            raise ValueError(f"{name}: unexpected case screw count")
    for name in mounts:
        trunk = _entry(trunk, name, host.link)
    if host.name.endswith("_shin"):
        extras[host.name.replace("_shin", "_ankle_pitch_cheek")] += cheek_backing(host)
    if host.name == "torso":
        if set(mounts) != set(torso_fit.JOINTS):
            raise ValueError("unexpected torso mounts")
        for name in torso_fit.JOINTS:
            trunk, seats = torso_fit.rear_seats(trunk, name, to_host(host.link, name))
            extras.update(seats)
    parts = {host.name: trunk, **extras}
    assembled = replace(host, solid=union(*parts.values()))
    result = {}
    for name, count in mounts.items():
        entry = drive_sweep(replace(host, solid=trunk), name, follower=name in followers)
        seated = drive_sweep(assembled, name, follower=name in followers)
        top = [solid for key, solid in extras.items() if key.startswith(name + "_")]
        # Check that the separate rails can reach the seat. Project the
        # full silhouette of each rail through all remaining host material.
        obstruction = 0.0
        if top and not name.endswith("_ankle_pitch"):
            inv = np.linalg.inv(to_host(host.link, name))
            local = transform(trunk, inv)
            for rail in top:
                projection = transform(rail, inv).project()
                prism = projection.extrude(local.bounding_box()[5] + 1 - LAND).translate(
                    (0, 0, LAND)
                )
                obstruction += overlap_mm3(local, prism)
        result[name] = dict(
            screws=count,
            seated_mm3=seated.seated_mm3,
            sweep_mm3=entry.swept_mm3,
            rail_path_mm3=obstruction,
        )
    return parts, result


def encode(name, solid):
    components = [s for s in solid.decompose() if abs(s.volume()) > 1e-5]
    if len(components) != 1 or solid.volume() <= 0:
        raise ValueError(f"{name}: expected one solid, found {len(components)}")
    # A coplanar cut can leave a detached sheet of zero volume. Encode the
    # actual component and retain the volume check against the original CAD.
    g = components[0].to_mesh64()
    mesh = trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts, process=False)
    raw = print_stl(lay_flat(mesh), name, solid.volume())
    if trimesh.load_mesh(io.BytesIO(raw), file_type="stl").body_count != 1:
        raise ValueError(f"{name}: multiple bodies in trial STL")
    return raw


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", nargs="+", help="only these host prints")
    ap.add_argument("--out", type=Path, help="new separate directory for dry-fit STLs")
    args = ap.parse_args()
    if args.out and args.out.exists():
        ap.error("choose a new directory for experimental fit prints")
    selected = set(args.host or [])
    stls = {}
    report = {}
    knee_hosts, knee_prints = {}, {}
    for host, mounts, followers in variants(all_parts()):
        if selected and host.name not in selected:
            continue
        parts, checks = build_host(host, mounts, followers)
        if host.name in ("left_thigh", "left_shin"):
            knee_hosts[host.name] = host
            knee_prints.update(parts)
        removed = host.solid.volume() - sum(p.volume() for p in parts.values())
        print(f"{host.name}  volume change {-removed:+.2f} mm³", flush=True)
        for joint, row in checks.items():
            print(
                f"  {joint}  case sweep {row['sweep_mm3']:.5f} mm³  "
                f"rail approach {row['rail_path_mm3']:.5f} mm³"
            )
        for name, solid in parts.items():
            stls[name] = encode(name, solid)
        report[host.name] = dict(
            material=host.material, parts=list(parts), removed_mm3=removed, checks=checks
        )
        if host.name == "torso":
            matrices = {j: to_host(host.link, j) for j in mounts}
            paths = torso_fit.trial(host, parts, matrices)
            report[host.name]["torso_assembly"] = paths
            print("Torso: pre-fit the rear seats on the bench. Check the compact driver route.")
    if missing := selected - set(report):
        ap.error(f"unknown host(s): {sorted(missing)}")
    if len(knee_hosts) == 2:
        paths = knee_access.trial(knee_hosts["left_thigh"], knee_hosts["left_shin"], knee_prints)
        report["left_shin"]["knee_assembly"] = paths
        print("Knee: bring the open shin to the follower, then close the drive cheek.")
    if any(
        max(r["seated_mm3"], r["sweep_mm3"], r["rail_path_mm3"]) > 0.001
        for h in report.values()
        for r in h["checks"].values()
    ):
        raise ValueError("obstructed assembly path")
    if args.out:
        args.out.mkdir(parents=True)
        for name, raw in stls.items():
            (args.out / f"fit_only_{name}.stl").write_bytes(raw)
        (args.out / "fit_only.json").write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n"
        )
    print(f"Unpowered fit only: {len(report)} hosts, {len(stls)} pieces")


if __name__ == "__main__":
    main()
