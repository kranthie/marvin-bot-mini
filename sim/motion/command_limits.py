"""Position commands bounded by the replay model and the robot's coupled limits."""

from pathlib import Path

import numpy as np
import yaml


class CommandLimits:
    """Precompute joint indices and piecewise-linear lower bounds in radians."""

    def __init__(self, names, ranges_rad, margin_deg):
        if not np.isfinite(margin_deg) or margin_deg < 0:
            raise ValueError("coupled joint margin must be finite and nonnegative")
        self.lo, self.hi = np.asarray(ranges_rad, dtype=np.float32).T
        self.coupled = []
        robot = yaml.safe_load(
            (Path(__file__).resolve().parents[2] / "description/robot.yaml").read_text()
        )
        for rule in robot["coupled_limits"]:
            pitch, floor = np.deg2rad(rule["min"]).T
            floor += np.deg2rad(margin_deg)
            for side in ("left", "right"):
                joint = names.index(rule["joint"].format(side=side))
                by = names.index(rule["by"].format(side=side))
                if floor.max() > self.hi[joint]:
                    raise ValueError("coupled margin exceeds joint range")
                self.coupled.append((joint, by, pitch, floor))

    def __call__(self, requested, measured):
        if not np.isfinite(requested).all() or not np.isfinite(measured).all():
            raise ValueError("nonfinite joint command or measured angle")
        goal = np.clip(requested, self.lo, self.hi)
        for joint, by, pitch, floor in self.coupled:
            # Lag can put shoulder pitch between its current angle and the new goal.
            # The highest floor along that sweep is at an endpoint or a curve knot.
            a, b = sorted((measured[by], goal[by]))
            boundary = max(np.interp([a, b], pitch, floor))
            interior = floor[(pitch > a) & (pitch < b)]
            if len(interior):
                boundary = max(boundary, interior.max())
            goal[joint] = max(goal[joint], boundary)
        return goal
