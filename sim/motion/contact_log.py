"""Score physical contacts at the physics rate, independently of controller inputs."""

import mujoco as mj
import numpy as np


class ContactLog:
    """Integrate load-weighted tangential travel at each sole's contact points."""

    def __init__(self, model):
        self.model = model
        self.floor = model.geom("floor").id
        self.feet = {
            model.body(f"{side}_foot_link").id: i for i, side in enumerate(("left", "right"))
        }
        self.slip = np.zeros(2)
        self.peak = np.zeros(2)
        self.current_air = self.longest_air = self.double = self.steps = 0
        self.others = {}
        self.force = np.empty(6)

    def step(self, data):
        """Call immediately after mj_step, while contacts and cvel describe the same state."""
        m = self.model
        loads, travel = np.zeros(2), np.zeros(2)
        other_loads = {}
        for i, contact in enumerate(data.contact):
            mj.mj_contactForce(m, data, i, self.force)
            if self.force[0] <= 0:
                continue
            a, b = contact.geom
            body = m.geom_bodyid[a if b == self.floor else b]
            if self.floor not in (a, b) or body not in self.feet:
                pair = sorted(m.body(m.geom_bodyid[g]).name for g in (a, b))
                key = " / ".join(pair)
                other_loads[key] = other_loads.get(key, 0.0) + float(self.force[0])
                continue
            foot = self.feet[body]
            # MuJoCo's cvel uses world axes about the root subtree COM. Measuring
            # the material point in contact avoids counting stance-foot rotation as slip.
            x, y, z = contact.pos - data.subtree_com[m.body_rootid[body]]
            wx, wy, wz, vx, vy, _ = data.cvel[body]
            speed = np.hypot(vx + wy * z - wz * y, vy + wz * x - wx * z)
            loads[foot] += self.force[0]
            travel[foot] += speed * self.force[0]
        # A body pair can touch at several points. Keep the largest simultaneous
        # sum of normal forces over the clip, as for the sole loads above.
        for pair, load in other_loads.items():
            self.others[pair] = max(self.others.get(pair, 0.0), load)
        stance = loads > 1.0
        self.current_air = 0 if stance.any() else self.current_air + 1
        self.longest_air = max(self.longest_air, self.current_air)
        self.double += int(stance.all())
        self.steps += 1
        self.slip[stance] += travel[stance] / loads[stance] * m.opt.timestep
        self.peak = np.maximum(self.peak, loads)

    def summary(self):
        return dict(
            longest_unsupported_s=self.longest_air * self.model.opt.timestep,
            double_support_fraction=self.double / max(1, self.steps),
            sole_slip_mm=(self.slip * 1000).tolist(),
            peak_foot_force_n=self.peak.tolist(),
            other_peak_contact_n=self.others,
        )
