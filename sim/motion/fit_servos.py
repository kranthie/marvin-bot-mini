"""Fit the retargeted clips to the servos: inside their ranges, within their speeds, from standing.

The retarget keeps the joints it solves a margin inside their ranges and under their servos'
speeds (retarget_mini.py), but add_head_motion.py and add_hand_motion.py set the neck, the wrists
and the pincers afterwards from the person's motion, clipped only to the full range: the neck sat
at its look-down end through 59-100% of the side steps, the wave and the right turn, and the
wave's wrist turned faster than its servo can (check_feasibility.py). This holds every joint
retarget_mini.MARGIN inside its range (the pincers may close to 0) and limits its speed to
retarget_mini.SPEED_SHARE of its servo's no-load speed on an empty pack, forward and back in time
so the motion keeps its timing.

A clip whose first pose is far from the standing pose (any joint but the arms' twists more than
EASE_FROM away; all 30 clips are, mostly by the elbows) starts from standing instead: STILL of
standing, then a smooth move over EASE into the clip's first pose. The robot starts each skill
standing; and the two-hand wave, which began with both arms overhead, was never learned (the policy
dropped the arms on the first step and its episodes ended at once). The feet stay where the clip's
first frame has them: the arms, waist and neck move from the standing pose's angles to the first
frame's, the pelvis from upright to its first tilt, and the legs and the pelvis's position are
solved in each frame to hold both feet, as near the same blend of the two poses as that allows.
(Blending the leg joints with the pelvis held slid the feet 0.7-4.4 cm while their labels said
planted, and stood the robot 2-3 cm above the walking clips' floor.) The shoulder and wrist yaw are
left out of the test: with the elbow nearly straight no keypoint fixes the upper arm's twist, and
the retarget leaves it near 90° in most clips' first frames. The get-up clips, which start lying,
get no standing start.

The shoulder roll is also kept above robot.yaml's coupled limit (its lowest angle depends on the
shoulder pitch). Run it after add_hand_motion.py, before fix_balance.py; it edits the retargeted and
contact .npz files in place and marks them (lead_in_frames), so run it once: add_head_motion.py and
add_hand_motion.py, which read the person's motion from its first frame, refuse a marked clip.

Use --shoulder-pitch-deg CLIP SIDE OFFSET for an explicit CAD clearance adjustment.
Apply it before range, coupling, speed and standing-entry fitting so these checks still
cover the adjusted pose. Angles follow the joint convention in robot.yaml.

Usage (in the ProtoMotions environment):
  python sim/motion/fit_servos.py /path/to/ProtoMotions <retargeted dir> <contacts dir>
"""

import argparse
import ast
import re
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from retarget_mini import _ROBOT, MARGIN, SPEED_SHARE, servo_speed  # noqa: E402

EASE_FROM = np.radians(20)
TWISTS = ("shoulder_yaw", "wrist_yaw")  # left out of the test for easing in
STILL, EASE = 0.5, 1.0  # s
FEET = ("left_foot_link", "right_foot_link")
LEG = ("hip_roll", "hip_pitch", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
COUPLED = yaml.safe_load(_ROBOT).get("coupled_limits", [])


class Feet:
    """The model posed, to hold the feet where a clip's first frame has them."""

    def __init__(self, m: mujoco.MjModel, order: list[str]):
        self.m, self.d = m, mujoco.MjData(m)
        self.adr = [m.joint(n).qposadr[0] for n in order]
        self.leg = [order.index(f"{s}_{j}") for s in ("left", "right") for j in LEG]
        self.feet = [m.body(n).id for n in FEET]

    def pose(self, pos, wxyz, q) -> np.ndarray:
        """Both feet's positions and rotation matrices with the model in this pose."""
        self.d.qpos[:3], self.d.qpos[3:7] = pos, wxyz
        self.d.qpos[self.adr] = q
        mujoco.mj_kinematics(self.m, self.d)
        return np.concatenate([np.r_[self.d.xpos[b], self.d.xmat[b]] for b in self.feet])


def lead_in(feet: Feet, pos0, wxyz0, q0, stance, lo, hi, fps: float):
    """The frames before a clip: standing still, then into its first pose, the feet held.

    Returns the pelvis positions, its orientations and the joint angles. Solved from the first
    pose back to standing, each frame starting from the one after it.
    """
    n_still, n_ease = round(STILL * fps), round(EASE * fps)
    u = np.arange(1, n_ease + 1) / (n_ease + 1)
    blend = u * u * (3 - 2 * u)  # smoothstep, short of 1: the clip's first frame follows
    target = feet.pose(pos0, wxyz0, q0)
    upright = heading_only(wxyz0)
    x = np.r_[pos0, q0[feet.leg]]
    low, high = np.r_[pos0 - 0.2, lo[feet.leg]], np.r_[pos0 + 0.2, hi[feet.leg]]
    out = []
    for s in np.r_[blend[::-1], 0.0]:
        q = stance + s * (q0 - stance)
        rot = slerp(upright, wxyz0, s)
        want = q[feet.leg].copy()

        def residual(x, q=q, rot=rot, want=want):
            q[feet.leg] = x[3:]
            return np.r_[300.0 * (feet.pose(x[:3], rot, q) - target), 0.1 * (x[3:] - want)]

        x = least_squares(residual, np.clip(x, low, high), bounds=(low, high), x_scale="jac").x
        q[feet.leg] = x[3:]
        out.append((x[:3].copy(), rot, q))
    out = [out[-1]] * n_still + out[-2::-1]  # still, then the ease forward in time
    return tuple(np.array(c) for c in zip(*out, strict=True))


def coupled(q: np.ndarray, order: list[str]) -> np.ndarray:
    """q with robot.yaml's coupled limits kept (a joint's lowest angle set by another's)."""
    for c in COUPLED:
        pts = np.radians(np.array(c["min"], float))
        for side in ("left", "right"):
            joint, by = (order.index(c[k].replace("{side}", side)) for k in ("joint", "by"))
            q[:, joint] = np.maximum(q[:, joint], np.interp(q[:, by], pts[:, 0], pts[:, 1]))
    return q


def rate_limit(q: np.ndarray, vmax: np.ndarray, dt: float) -> np.ndarray:
    """Each column held to vmax (rad/s): forward, then back from the end, averaged."""

    def one_way(x):
        y = x.copy()
        for k in range(1, len(y)):
            y[k] = y[k - 1] + np.clip(y[k] - y[k - 1], -vmax * dt, vmax * dt)
        return y

    return 0.5 * (one_way(q) + one_way(q[::-1])[::-1])


def heading_only(wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = wxyz
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])


def slerp(a: np.ndarray, b: np.ndarray, u: float) -> np.ndarray:
    if np.dot(a, b) < 0:
        b = -b
    th = np.arccos(np.clip(np.dot(a, b), -1, 1))
    if th < 1e-6:
        return a
    return (np.sin((1 - u) * th) * a + np.sin(u * th) * b) / np.sin(th)


def shoulder_offsets(settings, names):
    """Resolve optional clip and side adjustments before any input files are changed."""
    offsets = {}
    for clip, side, degrees in settings:
        if names.count(clip) != 1 or side not in ("left", "right"):
            raise ValueError(
                f"choose one existing clip and a left or right shoulder: {clip} {side}"
            )
        joint = f"{side}_shoulder_pitch"
        angle = float(degrees)
        if not np.isfinite(angle) or joint in offsets.setdefault(clip, {}):
            raise ValueError(f"expected one finite pitch offset for {clip} {side}")
        offsets[clip][joint] = np.deg2rad(angle)
    return offsets


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("protomotions", type=Path)
    ap.add_argument("retargeted", type=Path)
    ap.add_argument("contacts", type=Path)
    ap.add_argument(
        "--shoulder-pitch-deg",
        action="append",
        nargs=3,
        default=[],
        metavar=("CLIP", "SIDE", "OFFSET"),
        help="add pitch for the named shoulder before fitting, in degrees",
    )
    a = ap.parse_args()
    paths = sorted(a.retargeted.glob("*_retargeted.npz"))
    names = [re.sub(r"^(soma_)?(proto_)?|_keypoints_retargeted\.npz$", "", p.name) for p in paths]
    try:
        offsets = shoulder_offsets(a.shoulder_pitch_deg, names)
    except ValueError as e:
        ap.error(str(e))
    xml = a.protomotions / "protomotions/data/assets/mjcf/marvin_bot_mini.xml"
    mjcf = xml.read_text()
    joints = re.findall(r'<joint name="([^"]+)"[^>]*? range="([^"]+)"', mjcf)
    order = [n for n, _ in joints]
    lo = np.array([float(r.split()[0]) for _, r in joints])
    hi = np.array([float(r.split()[1]) for _, r in joints])
    grip = np.array(["gripper" in n for n in order])
    lo = np.where(grip, lo, lo + MARGIN)
    hi = hi - MARGIN
    vmax = SPEED_SHARE * np.array([servo_speed(n) for n in order])
    config = (a.protomotions / "protomotions/robot_configs/marvin_bot_mini.py").read_text()
    pose = ast.literal_eval(re.search(r"DEFAULT_JOINT_POS = (\{.*\})", config).group(1))
    stance = np.array([pose.get(n, 0.0) for n in order])
    tested = np.array([not n.endswith(TWISTS) for n in order])
    feet = Feet(mujoco.MjModel.from_xml_path(str(xml)), order)
    for path, name in zip(paths, names, strict=True):
        d = dict(np.load(path))
        if "lead_in_frames" in d:
            sys.exit(f"{path.name}: already fitted (run once, on the retarget's output)")
        cpath = a.contacts / path.name.replace("_retargeted", "_contacts")
        c = dict(np.load(cpath))
        fps = float(d["fps"])
        q = d["joint_angles"].astype(float)
        before = q.copy()
        for joint, angle in offsets.get(name, {}).items():
            q[:, order.index(joint)] += angle
        q = coupled(np.clip(q, lo, hi), order)
        far = np.abs(q[0] - stance) * tested
        note, n_lead = "", 0
        if far.max() > EASE_FROM and "getup" not in path.name:
            p0, r0 = d["base_frame_pos"][0].astype(float), d["base_frame_wxyz"][0].astype(float)
            pos, rot, head = lead_in(feet, p0, r0, q[0], stance, lo, hi, fps)
            n_lead = len(head)
            q = np.concatenate([head, q])
            d["base_frame_pos"] = np.concatenate([pos, d["base_frame_pos"]]).astype(np.float32)
            d["base_frame_wxyz"] = np.concatenate([rot, d["base_frame_wxyz"]]).astype(np.float32)
            fc = c["foot_contacts"]  # the feet stay as the first frame has them
            c["foot_contacts"] = np.concatenate([np.repeat(fc[:1], n_lead, 0), fc])
            before = np.concatenate([head, before])
            j = int(far.argmax())
            note = f", eased in from standing ({order[j]} {np.degrees(far[j]):.0f}° away)"
        d["lead_in_frames"] = np.array(n_lead)
        q = coupled(rate_limit(q, vmax, 1 / fps), order)
        moved = np.degrees(np.abs(q - before).max(0))
        top = np.argsort(-moved)[:2]
        d["joint_angles"] = q.astype(np.float32)
        np.savez(path, **d)
        np.savez(cpath, **c)
        print(
            f"{name:15} most changed: "
            + ", ".join(f"{order[t]} {moved[t]:.0f}°" for t in top if moved[t] > 0.5)
            + note
        )


if __name__ == "__main__":
    main()
