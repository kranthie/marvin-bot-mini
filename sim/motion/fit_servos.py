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
EASE_FROM away; all 30 clips are, mostly by the elbows) starts from standing instead: STILL of the
standing pose, then a smooth move over EASE into the clip's first pose, both feet down. The robot
starts each skill standing; and the two-hand wave, which began with both arms overhead, was never
learned (the policy dropped the arms on the first step and its episodes ended at once). The shoulder
and wrist yaw are left out of that test: with the elbow nearly straight no keypoint fixes the upper
arm's twist, and the retarget leaves it near 90° in most clips' first frames. Run it after
add_hand_motion.py, before fix_balance.py; edits the retargeted and contact .npz files in place, so
run it once.

Usage (in the ProtoMotions environment):
  python sim/motion/fit_servos.py /path/to/ProtoMotions <retargeted dir> <contacts dir>
"""

import argparse
import ast
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from retarget_mini import _ROBOT, MARGIN, SPEED_SHARE, servo_speed  # noqa: E402

EASE_FROM = np.radians(20)
TWISTS = ("shoulder_yaw", "wrist_yaw")  # left out of the test for easing in
STILL, EASE = 0.5, 1.0  # s
STANCE_Z = float(re.search(r"^stance_pelvis_height: ([0-9.]+)", _ROBOT, re.M).group(1))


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


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("protomotions", type=Path)
    ap.add_argument("retargeted", type=Path)
    ap.add_argument("contacts", type=Path)
    a = ap.parse_args()
    mjcf = (a.protomotions / "protomotions/data/assets/mjcf/marvin_bot_mini.xml").read_text()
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
    for path in sorted(a.retargeted.glob("*_retargeted.npz")):
        d = dict(np.load(path))
        cpath = a.contacts / path.name.replace("_retargeted", "_contacts")
        c = dict(np.load(cpath))
        fps = float(d["fps"])
        q = d["joint_angles"].astype(float)
        before = q.copy()
        q = np.clip(q, lo, hi)
        far = np.abs(q[0] - stance) * tested
        note = ""
        if far.max() > EASE_FROM:
            n_still, n_ease = round(STILL * fps), round(EASE * fps)
            u = np.arange(1, n_ease + 1) / n_ease
            s = u * u * (3 - 2 * u)  # smoothstep
            head = np.concatenate(
                [np.repeat(stance[None], n_still, 0), stance + s[:, None] * (q[0] - stance)]
            )
            q = np.concatenate([head, q])
            p0, r0 = d["base_frame_pos"][0].astype(float), d["base_frame_wxyz"][0].astype(float)
            r_stand = heading_only(r0)
            ss = np.concatenate([np.zeros(n_still), s])
            pos = np.array([[p0[0], p0[1], STANCE_Z + v * (p0[2] - STANCE_Z)] for v in ss])
            rot = np.array([slerp(r_stand, r0, v) for v in ss])
            d["base_frame_pos"] = np.concatenate([pos, d["base_frame_pos"]]).astype(np.float32)
            d["base_frame_wxyz"] = np.concatenate([rot, d["base_frame_wxyz"]]).astype(np.float32)
            fc = c["foot_contacts"]
            c["foot_contacts"] = np.concatenate([np.ones((len(head), fc.shape[1])), fc])
            before = np.concatenate([head, before])
            j = int(far.argmax())
            note = f", eased in from standing ({order[j]} {np.degrees(far[j]):.0f}° away)"
        q = rate_limit(q, vmax, 1 / fps)
        moved = np.degrees(np.abs(q - before).max(0))
        top = np.argsort(-moved)[:2]
        d["joint_angles"] = q.astype(np.float32)
        np.savez(path, **d)
        np.savez(cpath, **c)
        name = re.sub(r"^(soma_)?(proto_)?|_keypoints_retargeted\.npz$", "", path.name)
        print(
            f"{name:15} most changed: "
            + ", ".join(f"{order[t]} {moved[t]:.0f}°" for t in top if moved[t] > 0.5)
            + note
        )


if __name__ == "__main__":
    main()
