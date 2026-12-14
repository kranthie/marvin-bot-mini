"""Compare a ProtoMotions tracking rollout with its reference motions, clip by clip.

ProtoMotions' evaluation counts a clip as tracked when the torso never strays more than
25 cm in height from the reference. A policy that shuffles on the spot while the reference
walks off passes that test, so this also prints how far the robot went against the reference
(travel, path length in the plane), the joint-angle error, and the body-position error in the
pelvis frame (heading-aligned, so a slow turn is not counted as error): averaged over all bodies,
and for the hands and feet alone, since the all-body average dilutes a limb that misses (an arm
left at the side while the reference raises it barely moves the average).

The rollout is the predicted_motion_lib_epoch_*.pt that training writes under results/, or
the one a --full-eval inference run writes; the reference is the packaged motion file trained on.

Marvin Bot's check, on the mini's MJCF (its hands are the hand bodies at the forearms' ends).

Usage (in the ProtoMotions environment, from the checkout, which has the mini's MJCF):
  python sim/motion/check_tracking.py <predicted_motion_lib.pt> <motions.pt>
"""

import argparse
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import torch


def yaw(q: torch.Tensor) -> torch.Tensor:
    x, y, z, w = q.unbind(-1)  # xyzw
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def local(gts: torch.Tensor, heading: torch.Tensor) -> torch.Tensor:
    """Body positions relative to the pelvis, rotated so the pelvis faces +x."""
    d = gts - gts[:, :1]
    c, s = torch.cos(-heading)[:, None], torch.sin(-heading)[:, None]
    return torch.stack(
        [c * d[..., 0] - s * d[..., 1], s * d[..., 0] + c * d[..., 1], d[..., 2]], -1
    )


def clip(lib: dict, i: int) -> tuple[dict, float]:
    s, n = int(lib["length_starts"][i]), int(lib["motion_num_frames"][i])
    return {k: lib[k][s : s + n] for k in ("gts", "grs", "dps")}, float(lib["motion_dt"][i])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("rollout")
    ap.add_argument("reference")
    ap.add_argument(
        "--active-hand",
        choices=("left", "right"),
        help="also score this hand, wrist yaw and gripper separately",
    )
    ap.add_argument(
        "--max-grip-rms",
        type=float,
        metavar="DEGREES",
        help="fail a clip when its active gripper exceeds this RMS error",
    )
    args = ap.parse_args()
    if args.max_grip_rms is not None and (
        not args.active_hand or not math.isfinite(args.max_grip_rms) or args.max_grip_rms < 0
    ):
        ap.error("--max-grip-rms requires --active-hand and a finite nonnegative angle")
    pred = torch.load(args.rollout, weights_only=False, map_location="cpu")
    ref = torch.load(args.reference, weights_only=False, map_location="cpu")
    mjcf = ET.parse(Path("protomotions/data/assets/mjcf/marvin_bot_mini.xml"))
    bodies = [b.attrib["name"] for b in mjcf.findall(".//worldbody//body")]
    hands = [bodies.index(f"{s}_hand_link") for s in ("left", "right")]
    feet = [bodies.index(f"{s}_foot_link") for s in ("left", "right")]
    if args.active_hand:
        joints = [
            j.attrib["name"] for j in mjcf.findall(".//worldbody//joint") if j.get("type") != "free"
        ]
        hand = bodies.index(f"{args.active_hand}_hand_link")
        wrist = joints.index(f"{args.active_hand}_wrist_yaw")
        jaw = joints.index(f"{args.active_hand}_gripper")
    print(
        f"{'clip':32} {'s':>5} {'travel':>7} {'path':>6} {'joint':>6} {'body':>6} {'hands':>6} "
        f"{'feet':>6} {'pelvis':>7}"
    )
    # a rollout of some clips only (replay_mujoco.py --clips) lists the ones it has
    where = {str(f): i for i, f in enumerate(ref["motion_files"])}
    misses = []
    for i, name in enumerate(pred.get("motion_files", ref["motion_files"])):
        name = str(name)
        p, pdt = clip(pred, i)
        if name in where:
            ref_index = where[name]
        else:
            # Libraries may move between machines. Match the basename only if it is unique.
            matches = [j for path, j in where.items() if Path(path).name == Path(name).name]
            if len(matches) != 1:
                ap.error(f"cannot match rollout clip {name!r} to a unique reference")
            ref_index = matches[0]
        r, rdt = clip(ref, ref_index)
        n = p["gts"].shape[0]
        idx = (torch.arange(n) * pdt / rdt).round().long().clamp(max=r["gts"].shape[0] - 1)
        r = {k: v[idx] for k, v in r.items()}

        def travel(g):
            root = g[:, 0, :2]
            return (root[-1] - root[0]).norm(), (root[1:] - root[:-1]).norm(dim=-1).sum()

        (pt, pp), (rt, rp) = travel(p["gts"]), travel(r["gts"])
        joint = (p["dps"] - r["dps"]).pow(2).mean().sqrt()
        body = local(p["gts"], yaw(p["grs"][:, 0])) - local(r["gts"], yaw(r["grs"][:, 0]))
        body = body.norm(dim=-1)
        label = name.split("/")[-1].split("__")[0].strip("_")
        label = re.sub(r"^(soma_)?(proto_)?|_keypoints.*$|_retargeted.*$", "", label)[:32]
        print(
            f"{label:32} {n * pdt:5.1f} {pt / max(rt, 1e-3):6.0%} {pp / max(rp, 1e-3):6.0%} "
            f"{math.degrees(joint):5.1f}° {body.mean() * 100:4.1f}cm "
            f"{body[:, hands].mean() * 100:4.1f}cm {body[:, feet].mean() * 100:4.1f}cm "
            f"{p['gts'][:, 0, 2].min():6.3f}m"
        )
        if args.active_hand:
            joint_rms = torch.rad2deg((p["dps"] - r["dps"]).square().mean(0).sqrt())
            print(
                f"  {args.active_hand} hand {100 * body[:, hand].mean():.1f} cm mean, "
                f"wrist yaw {joint_rms[wrist]:.1f}° RMS, gripper {joint_rms[jaw]:.1f}° RMS"
            )
            if args.max_grip_rms is not None and not float(joint_rms[jaw]) <= args.max_grip_rms:
                misses.append(label)
    print("travel, path: the robot's against the reference's; joint: RMS error; body, hands, feet:")
    print(
        "mean position error relative to the pelvis; pelvis: its lowest height (under 0.15 m: fell)"
    )
    if misses:
        raise SystemExit(
            f"FAIL: {args.active_hand} grip exceeds {args.max_grip_rms:g}° RMS "
            f"in {', '.join(misses)}"
        )


if __name__ == "__main__":
    main()
