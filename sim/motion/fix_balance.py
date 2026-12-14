"""Keep the centre of mass over the feet in the retargeted clips' still, two-footed frames.

The retarget matches the human's keypoints within the mini's joint ranges, not its balance. In
the squat and the pick-up the human folds deeper at the ankle and hip than the mini can (45° and
120°), and at the bottom of the retargeted pose the centre of mass is 5.2-5.5 cm ahead of the
middle of the soles, at the toes (5 cm): nothing can hold it, and the trackers stopped those clips
12 cm high. The retargeted feet also sink as the squat goes down, 3.4 cm at the bottom, so the
bottom is deeper than the robot reaches with its soles on the floor (the clip is lifted as a whole
later, by fix_sole_height.py). This moves such frames to the nearest pose that balances with the
feet at their standing height. Where both feet are down and still, and the centre of mass (of the
model with the shells) is more than ``MARGIN`` fore or aft of the soles' middle, or ``SIDE``
sideways, or a foot is off its standing height by more than ``LEVEL``, it shifts and pitches the
pelvis and sets the leg joints, the feet held where they were but at that height, by least
squares; the changes are then smoothed over time, which fades them in and out. Walking is left as
it is. Run it between the retarget and the
conversion to ProtoMotions' format, which computes the bodies from the joint angles. Edits the
.npz files in place.

With --thigh-clearance the solve also separates the covered torso and thigh collision boxes.
Outside a stance the solve targets the original moving foot poses. It smooths the corrections
over four frames and reapplies the retargeter's joint speed limits. Check the final NPZs with
cad.check_thigh_clearance and the converted library with check_feasibility.py --reject-collisions.

Usage (in the ProtoMotions environment, after setup_protomotions.py --covers):
  python sim/motion/fix_balance.py /path/to/ProtoMotions <retargeted dir>
"""

import argparse
import re
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fit_servos import rate_limit  # noqa: E402
from retarget_mini import MARGIN as RANGE_MARGIN  # noqa: E402
from retarget_mini import SPEED_SHARE, servo_speed  # noqa: E402

FEET = ("left_foot_link", "right_foot_link")
LEG = tuple(
    f"{s}_{j}"
    for s in ("left", "right")
    for j in ("hip_roll", "hip_pitch", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
)
MARGIN = 0.015  # m, the centre of mass from the middle of the feet, fore-aft
SIDE = 0.025  # m, and sideways from the line between them
DOWN = 0.025  # m, a foot below its standing height plus this is down
STILL = 0.1  # m/s, and they and the pelvis moving slower than this: the frame is a stance
LEVEL = 0.003  # m, a stance foot further than this from its standing height is moved to it
SMOOTH = 2.0  # frames, the time smoothing of the changes (Gaussian sigma)
THIGH_CLEARANCE = 0.012  # m between the box proxies; check the resulting poses on the CAD


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


class Pose:
    """The model in one frame's pose: the pelvis offset and leg joints are the unknowns."""

    def __init__(self, m: mujoco.MjModel, order: list[str]):
        self.m, self.d = m, mujoco.MjData(m)
        self.adr = [m.joint(n).qposadr[0] for n in order]
        self.leg = [order.index(n) for n in LEG]
        # inside the ranges by the retarget's margin, which fit_servos.py holds too
        self.lo = np.array([m.joint(n).range[0] for n in LEG]) + RANGE_MARGIN
        self.hi = np.array([m.joint(n).range[1] for n in LEG]) - RANGE_MARGIN
        self.feet = [m.body(n).id for n in FEET]
        # the middle of each foot's sole in its frame (the collision box's centre)
        self.sole = [m.geom_pos[np.flatnonzero(m.geom_bodyid == b)[0]] for b in self.feet]
        torso_geoms = np.flatnonzero(m.geom_bodyid == m.body("torso_link").id)
        thighs = [m.body(f"{s}_thigh_link").id for s in ("left", "right")]
        self.thigh_pairs = [
            (t, b) for t in np.flatnonzero(np.isin(m.geom_bodyid, thighs)) for b in torso_geoms
        ]

    def thigh_gaps(self) -> np.ndarray:
        return np.array(
            [
                mujoco.mj_geomDistance(self.m, self.d, t, b, THIGH_CLEARANCE + 0.002, None)
                for t, b in self.thigh_pairs
            ]
        )

    def set(self, pos, wxyz, q, x=None):
        """Pose the model; x = [forward shift, height shift, pitch, 12 leg joints]."""
        pos, wxyz, q = pos.copy(), wxyz.copy(), q.copy()
        if x is not None:
            yaw = 2 * np.arctan2(wxyz[3], wxyz[0])
            pos += [x[0] * np.cos(yaw), x[0] * np.sin(yaw), x[1]]
            wxyz = quat_mul(wxyz, [np.cos(x[2] / 2), 0.0, np.sin(x[2] / 2), 0.0])
            q[self.leg] = x[3:]
        self.d.qpos[:3], self.d.qpos[3:7] = pos, wxyz
        self.d.qpos[self.adr] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)

    def feet_pose(self) -> np.ndarray:
        return np.concatenate(
            [np.r_[self.d.xpos[b], self.d.xmat[b]] for b in self.feet]
        )  # positions and rotation matrices

    def com_offset(self) -> np.ndarray:
        """The centre of mass from the middle of the feet: fore-aft along their mean heading,
        and sideways from the line between them, m."""
        mids = [
            self.d.xpos[b] + self.d.xmat[b].reshape(3, 3) @ s
            for b, s in zip(self.feet, self.sole, strict=True)
        ]
        fwd = sum(self.d.xmat[b].reshape(3, 3)[:2, 0] for b in self.feet)
        fwd /= np.linalg.norm(fwd)
        mid = (mids[0][:2] + mids[1][:2]) / 2
        rel = self.d.subtree_com[0][:2] - mid
        return np.array([rel @ fwd, rel @ np.array([-fwd[1], fwd[0]])])


def fix(
    pose: Pose, pos, wxyz, q, fps: float, thigh_clearance: bool = False
) -> tuple[np.ndarray, np.ndarray, int, np.ndarray]:
    """Per-frame changes [forward, height, pitch, 12 leg joint deltas], the double-support
    frames, how many were changed, and the feet's standing heights."""
    n = len(q)
    feet = []
    close = np.zeros(n, dtype=bool)
    for i in range(n):
        pose.set(pos[i], wxyz[i], q[i])
        feet.append([pose.d.xpos[b].copy() for b in pose.feet])
        if thigh_clearance:
            close[i] = pose.thigh_gaps().min() < THIGH_CLEARANCE
    feet = np.array(feet)  # (n, 2, 3)
    speed = np.linalg.norm(np.gradient(feet[..., :2], 1.0 / fps, axis=0), axis=-1)
    # both feet down and still: a stance the robot holds, where the centre of mass must stay over
    # the feet (in walking it leaves them, as it should)
    pelvis = np.linalg.norm(np.gradient(pos[:, :2], 1.0 / fps, axis=0), axis=-1)
    still = (speed < STILL).all(axis=1) & (pelvis < STILL)
    # the feet's standing height: where they are in the still frames with the pelvis highest,
    # the lower of the two (each at its own, a foot the retarget left hovering through the clip,
    # 1.1 cm in the drink, counted as standing)
    level = np.zeros(2)
    if still.any():
        tall = still & (pos[:, 2] >= np.median(pos[still, 2]))
        level[:] = np.median(feet[tall, :, 2], axis=0).min()
    down = still & (feet[..., 2] < level + DOWN).all(axis=1)
    delta = np.zeros((n, 15))
    changed = 0
    # Deep folds allow several leg configurations for the same pair of soles. Keep nearby
    # frames on similar solutions and limit abrupt changes in pelvis height.
    max_rise = 0.03 if thigh_clearance else 0.1
    leg_weight = 0.8 if thigh_clearance else 0.1
    for i in np.flatnonzero(down | close):
        pose.set(pos[i], wxyz[i], q[i])
        c = pose.com_offset()
        sunk = np.abs(feet[i, :, 2] - level).max()
        if not close[i] and abs(c[0]) <= MARGIN and abs(c[1]) <= SIDE and sunk <= LEVEL:
            continue
        target = pose.feet_pose()
        if down[i]:
            target[[2, 14]] = level  # the feet's heights, in [position, rotation matrix] x 2
        x0 = np.r_[0.0, 0.0, 0.0, q[i, pose.leg]]
        previous = delta[i - 1] if i and thigh_clearance else np.zeros_like(x0)

        def residual(x, i=i, target=target, x0=x0, previous=previous):
            pose.set(pos[i], wxyz[i], q[i], x)
            c = pose.com_offset()
            return np.r_[
                30.0 * (pose.feet_pose() - target),
                100.0 * np.maximum(np.abs(c) - [MARGIN, SIDE], 0.0) * down[i],
                200.0 * np.maximum(THIGH_CLEARANCE - pose.thigh_gaps(), 0.0)
                if thigh_clearance
                else [],
                [1.0, 3.0, 0.3] * x[:3],  # prefer shifting back over rising
                leg_weight * (x[3:] - x0[3:]),
                0.3 * (x - x0 - previous) if thigh_clearance else [],
            ]

        lo = np.r_[-0.1, -max_rise, -0.6, pose.lo]
        hi = np.r_[0.1, max_rise, 0.6, pose.hi]
        sol = least_squares(
            residual, np.clip(x0 + previous, lo, hi), bounds=(lo, hi), x_scale="jac"
        )
        delta[i] = sol.x - x0
        changed += 1
    # smooth the changes in time, which also fades them in and out
    delta = gaussian_filter1d(delta, 4.0 if thigh_clearance else SMOOTH, axis=0, mode="nearest")
    return delta, down, changed, level


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("protomotions", type=Path)
    ap.add_argument("retargeted", type=Path)
    ap.add_argument("--thigh-clearance", action="store_true", help="keep thighs clear of the torso")
    a = ap.parse_args()
    assets = a.protomotions / "protomotions/data/assets"
    m = mujoco.MjModel.from_xml_path(str(assets / "mjcf/marvin_bot_mini.xml"))
    text = (assets / "urdf/for_retargeting/marvin_bot_mini.urdf").read_text()
    order = [
        n for n, t in re.findall(r'<joint name="([^"]+)" type="([^"]+)"', text) if t != "fixed"
    ]
    pose = Pose(m, order)
    if a.thigh_clearance:
        vmax = SPEED_SHARE * np.array([servo_speed(n) for n in order])
    for path in sorted(a.retargeted.glob("*_retargeted.npz")):
        if "getup" in path.name:  # lying, the feet are down and still too: left as is
            continue
        d = dict(np.load(path))
        pos = d["base_frame_pos"].astype(float)
        wxyz = d["base_frame_wxyz"].astype(float)
        q = d["joint_angles"].astype(float)
        before, feet_before = [], []
        for i in range(len(q)):
            pose.set(pos[i], wxyz[i], q[i])
            before.append(pose.com_offset())
            feet_before.append([pose.d.xpos[b][2] for b in pose.feet])
        delta, down, changed, level = fix(pose, pos, wxyz, q, float(d["fps"]), a.thigh_clearance)
        if not changed:
            continue
        for i in range(len(q)):
            x = np.r_[delta[i, :3], np.clip(q[i, pose.leg] + delta[i, 3:], pose.lo, pose.hi)]
            pose.set(pos[i], wxyz[i], q[i], x)
            pos[i], wxyz[i] = pose.d.qpos[:3], pose.d.qpos[3:7]
            q[i, pose.leg] = x[3:]
        if a.thigh_clearance:
            q = rate_limit(q, vmax, 1.0 / float(d["fps"]))
        after, feet_after = [], []
        for i in range(len(q)):
            pose.set(pos[i], wxyz[i], q[i])
            after.append(pose.com_offset())
            feet_after.append([pose.d.xpos[b][2] for b in pose.feet])
        d["base_frame_pos"] = pos.astype(np.float32)
        d["base_frame_wxyz"] = wxyz.astype(np.float32)
        d["joint_angles"] = q.astype(np.float32)
        np.savez(path, **d)
        if not down.any():
            print(f"{path.name}: adjusted {changed} moving frames for thigh clearance")
            continue
        b = np.abs(np.array(before)[down]).max(axis=0)
        f = np.abs(np.array(after)[down]).max(axis=0)
        sunk_before = np.abs(np.array(feet_before)[down] - level).max()
        sunk_after = np.abs(np.array(feet_after)[down] - level).max()
        print(
            f"{path.name}: {changed} frames; in double support the centre of mass fore-aft up to "
            f"{b[0] * 100:.1f} -> {f[0] * 100:.1f} cm, sideways {b[1] * 100:.1f} -> "
            f"{f[1] * 100:.1f} cm; pelvis raised up to {delta[:, 1].max() * 100:.1f} cm, "
            f"feet off their standing height up to {sunk_before * 100:.1f} -> "
            f"{sunk_after * 100:.1f} cm"
        )


if __name__ == "__main__":
    main()
