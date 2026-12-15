"""Anticipate close approaches between moving hands and the covered lower body.

The auxiliary model provides geometry only. It never changes the rollout's contacts,
forces or measured joint state. MuJoCo computes distances on the convex hulls of the
actual print meshes. Use the independent CAD check on the resulting trajectory.
"""

import mujoco
import numpy as np

from sim.mujoco.model import Robot

PAIRS = tuple(
    (f"{side}_{arm}", other)
    for side in ("left", "right")
    for arm in ("hand_cover", "forearm_cover", "palm", "jaw")
    for other in (
        f"{side}_thigh_cover",
        f"{side}_hip_pitch_bracket",
        f"{side}_hip_roll_bracket",
        "pelvis",
    )
)


def _distance(model, data, a, b, limit, witness):
    """Retry degenerate convex queries on the geometry-only copy of the robot."""
    distance = mujoco.mj_geomDistance(model, data, a, b, limit, witness)
    if abs(distance) < 1e-9:
        # MuJoCo 3.5 can report zero with unrelated witness points even for
        # separated hulls. Break ties between support vertices, then try a
        # slightly larger offset if true tangency leaves a zero-length normal.
        position = data.geom_xpos[a]
        original = position.copy()
        try:
            for offset in (1e-9, 1e-7):
                for axis in range(3):
                    position[:] = original
                    position[axis] += offset
                    distance = mujoco.mj_geomDistance(model, data, a, b, limit, witness)
                    if abs(distance) >= 1e-9:
                        return distance
        finally:
            position[:] = original
    return distance


class HandClearance:
    """Project the next servo goals away from the nearest hip surface on each side."""

    def __init__(self, names, clearance_mm, delay_s):
        if not 0 < clearance_mm <= 30:
            raise ValueError("hand clearance must be in (0, 30] mm")
        self.gap = clearance_mm / 1000
        self.delay = delay_s
        robot = Robot(visual=True, covers=True)
        m = robot.model
        self.m, self.d = m, robot.data
        self.adr = np.array([m.joint(n).qposadr[0] for n in names])
        geoms = {m.mesh(i).name: g for g, i in enumerate(m.geom_dataid) if i >= 0}
        self.sides = []
        for side in ("left_", "right_"):
            joints = [
                side + j for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")
            ]
            idx = np.array([names.index(j) for j in joints])
            ids = np.array([m.joint(j).id for j in joints])
            pairs = [(geoms[a], geoms[b]) for a, b in PAIRS if a.startswith(side)]
            self.sides.append((idx, ids, pairs))

    def __call__(self, goal, pos, vel):
        m, d = self.m, self.d
        # Forecast part of the move toward the new servo goal after the bus delay.
        progress = 0.55
        d.qpos[self.adr] = pos + self.delay * vel + progress * (goal - pos)
        mujoco.mj_fwdPosition(m, d)
        result = goal.copy()
        witness = np.zeros(6)
        for idx, ids, pairs in self.sides:
            best = self.gap
            for a, b in pairs:
                dist = _distance(m, d, a, b, self.gap, witness)
                if dist >= best:
                    continue
                sep = witness[:3] - witness[3:]
                length = np.linalg.norm(sep)
                if length < 1e-9:
                    continue
                best = dist
                normal = sep / (-length if dist < 0 else length)
                point = witness[:3].copy()
            if best < self.gap:
                # Linearize separation along the surface normal. Damp the inverse
                # for moment arms below 30 mm and cap each correction at 0.15 rad.
                jac = np.cross(d.xaxis[ids], point - d.xanchor[ids]) @ normal
                delta = (self.gap - best) / progress * jac / (jac @ jac + 0.03**2)
                result[idx] += np.clip(delta, -0.15, 0.15)
        return result
