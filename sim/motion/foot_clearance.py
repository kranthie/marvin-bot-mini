"""Steer close feet apart and brake ankle roll near its stops in assisted replay.

Use the same geometry-only forecast as the hand guard. Verify the resulting
clearance and ankle travel on the measured poses under load and bus delay.
"""

import numpy as np

from sim.motion.hand_clearance import _distance

_PARTS = ("foot", "foot_sole", "toe_cover", "heel_cover")
PAIRS = tuple((f"left_{a}", f"right_{b}") for a in _PARTS for b in _PARTS)


def _heading(frame, pelvis):
    """Horizontal forward vector from the reference's xyzw pelvis quaternion."""
    x, y, z, w = frame["body_rot"][pelvis]
    yaw = np.arctan2(2 * (x * y + z * w), 1 - 2 * (y * y + z * z))
    return np.array([np.cos(yaw), np.sin(yaw)])


def _close_sidestep(player, bodies):
    """Return horizontal direction and trailing leg for a lateral crossing."""
    if player.total_frames < 3:
        return None
    pelvis = bodies.index("pelvis")
    first = player.get_state_at_frame(0)
    last = player.get_state_at_frame(player.total_frames - 1)
    forward = _heading(first, pelvis)
    lateral = np.array([-forward[1], forward[0]])
    travel = last["body_pos"][pelvis, :2] - first["body_pos"][pelvis, :2]
    # Require at least 20 cm sideways, twice the forward travel, without a large turn.
    sideways = travel @ lateral
    if abs(sideways) < max(0.20, 2 * abs(travel @ forward)):
        return None
    if forward @ _heading(last, pelvis) < np.cos(np.pi / 4):
        return None
    left, right = (bodies.index(f"{side}_foot_link") for side in ("left", "right"))
    for k in range(player.total_frames):
        feet = player.get_state_at_frame(k)["body_pos"]
        # A projected separation below one sole width includes a full crossover.
        if (feet[left, :2] - feet[right, :2]) @ lateral < 0.060:
            return travel / np.linalg.norm(travel), (1 if sideways > 0 else 0)
    return None


class FootClearance:
    """Extend the arm guard without loading another robot or repeating forward kinematics."""

    def __init__(self, names, bounds_rad, hands):
        self.hands = hands
        self.crossing = None
        model = hands.m
        hips = ("left_hip_roll", "right_hip_roll")
        self.hips = np.array([names.index(n) for n in hips])
        self.pitch = np.array([names.index(n) for n in ("left_hip_pitch", "right_hip_pitch")])
        self.ids = np.array([model.joint(n).id for n in hips])
        self.ankles = np.array([names.index(n) for n in ("left_ankle_roll", "right_ankle_roll")])
        self.lo, self.hi = np.asarray(bounds_rad)[self.ankles].T
        geoms = {model.mesh(i).name: g for g, i in enumerate(model.geom_dataid) if i >= 0}
        self.pairs = [(geoms[a], geoms[b]) for a, b in PAIRS]

    def set_reference(self, player, bodies):
        """Opt into anticipatory stance control. Call once at the start of each clip."""
        self.crossing = _close_sidestep(player, bodies)

    @property
    def close_sidestep(self):
        return self.crossing is not None

    def recover_travel(self, goal, remaining_xy):
        """Extend the push on the trailing leg if sideways travel is falling behind.

        Project the measured torso error onto the reference direction. Ignore
        cross-track drift, overshoot and the first 100 mm of lag. Ramp in over
        the next 40 mm, and weight by the commanded opening between the legs
        to leave the crossover alone. Opposed pitch offsets limit the yaw
        caused by the extra push. Apply before the normal command and CAD guards.
        """
        if self.crossing is None:
            return goal
        direction, trailing = self.crossing
        lag = remaining_xy @ direction
        weight = np.clip((lag - 0.10) / 0.04, 0, 1)
        opening = np.clip(np.degrees(goal[self.hips].sum()) / 12, 0, 1)
        if weight * opening == 0:
            return goal
        result = goal.copy()
        result[self.hips[trailing]] += np.deg2rad(4.0) * weight * opening
        lead = 1 - trailing
        result[self.pitch[[lead, trailing]]] += np.deg2rad([-1.5, 1.5]) * weight * opening
        return result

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
        if self.close_sidestep:
            # Feet can pass fore and aft in the reference while lagging servos
            # bring them together. Preserve the hip-roll difference (weight
            # shift) and bias the sum toward 1.5° before the mesh forecast reacts.
            # Positive roll opens either leg. Never stack the two corrections.
            hips = goal[self.hips]
            reserve = np.deg2rad(1.5)
            delta = np.clip((reserve - hips.sum()) / 2, 0, np.deg2rad(2.5))
            result[self.hips] = np.maximum(result[self.hips], hips + delta)
        return result
