"""Steer close feet apart and brake ankle roll near its stops in assisted replay.

Use the same geometry-only forecast as the hand guard. Verify the resulting
clearance and ankle travel on the measured poses under load and bus delay.
"""

import numpy as np

from sim.motion.hand_clearance import _distance

_PARTS = ("foot", "foot_sole", "toe_cover", "heel_cover")
PAIRS = tuple((f"left_{a}", f"right_{b}") for a in _PARTS for b in _PARTS)


class FootClearance:
    """Extend the arm guard without loading another robot or repeating forward kinematics."""

    def __init__(self, names, bounds_rad, hands):
        self.hands = hands
        model = hands.m
        hips = ("left_hip_roll", "right_hip_roll")
        self.hips = np.array([names.index(n) for n in hips])
        self.ids = np.array([model.joint(n).id for n in hips])
        self.ankles = np.array([names.index(n) for n in ("left_ankle_roll", "right_ankle_roll")])
        self.lo, self.hi = np.asarray(bounds_rad)[self.ankles].T
        geoms = {model.mesh(i).name: g for g, i in enumerate(model.geom_dataid) if i >= 0}
        self.pairs = [(geoms[a], geoms[b]) for a, b in PAIRS]

    def _brake(self, goal, pos, vel):
        # A loaded ankle can coast beyond a bounded command. Look through the bus
        # delay and 50 ms of servo response. Bound the extrapolation to 1 rad/s.
        forecast = pos + (self.hands.delay + 0.05) * np.clip(vel, -1, 1)
        reserve = np.deg2rad(0.5)
        lo, hi = self.lo + reserve, self.hi - reserve
        excess = forecast - np.clip(forecast, lo, hi)
        # Only brake commands approaching the same stop. Fade in from 2 to 1.5°
        # of command headroom and cap the extra reserve at 4°.
        room = np.where(excess < 0, goal - self.lo, self.hi - goal)
        weight = np.clip((np.deg2rad(2) - room) / reserve, 0, 1)
        brake = weight * np.clip(4 * excess, -np.deg2rad(4), np.deg2rad(4))
        return np.clip(goal, lo - np.minimum(brake, 0), hi - np.maximum(brake, 0))

    def __call__(self, goal, pos, vel):
        result = self.hands(goal, pos, vel)
        model, data = self.hands.m, self.hands.d
        idx = self.ankles
        result[idx] = self._brake(goal[idx], pos[idx], vel[idx])
        gap = 0.010  # m, allow for servo lag and the loaded stance foot
        best = gap
        witness = np.empty(6)
        for a, b in self.pairs:
            dist = _distance(model, data, a, b, gap, witness)
            if dist >= best:
                continue
            sep = witness[:3] - witness[3:]
            length = np.linalg.norm(sep)
            if length < 1e-9:
                continue
            best = dist
            normal = sep / (-length if dist < 0 else length)
            points = witness.reshape(2, 3).copy()
        if best < gap:
            # Both witnesses move. Use opposite signs for the derivatives of
            # their separation and the hand forecast's 55% servo progress.
            jac = np.cross(data.xaxis[self.ids], points - data.xanchor[self.ids]) @ normal
            jac[1] *= -1
            delta = (gap - best) / 0.55 * jac / (jac @ jac + 0.03**2)
            result[self.hips] += np.clip(delta, -np.deg2rad(1.5), np.deg2rad(1.5))
        return result
