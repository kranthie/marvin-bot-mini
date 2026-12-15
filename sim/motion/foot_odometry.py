"""Estimate torso pose on level ground from pelvis orientation and joint encoders."""

import mujoco
import numpy as np


class FootOdometry:
    """Dead reckoning from the lowest sole corners. Start a new instance per clip.

    Horizontal translation is relative to the starting pelvis. Height is above the support
    plane. Sliding feet, flight and non-level terrain violate the support assumption.
    """

    def __init__(self, model, joint_addresses, torso, *, blend_m=0.003):
        if not np.isfinite(blend_m) or blend_m <= 0:
            raise ValueError("expected positive finite corner blending height")
        self.blend_m = blend_m
        self.model = model
        self.kin = mujoco.MjData(model)
        self.kin.qpos[:3] = 0  # all FK positions are relative to the pelvis
        self.joint_addresses = joint_addresses
        self.torso = torso
        feet = [model.body(f"{side}_foot_link").id for side in ("left", "right")]
        self.geoms = []
        for foot in feet:
            boxes = np.flatnonzero(
                (model.geom_bodyid == foot)
                & (model.geom_type == mujoco.mjtGeom.mjGEOM_BOX)
                & (model.geom_contype != 0)
            )
            if len(boxes) != 1:
                raise ValueError("foot odometry expects one collision box per sole")
            self.geoms.append(boxes[0])
        signs = np.array([[x, y, -1] for x in (-1, 1) for y in (-1, 1)])
        self.local_corners = model.geom_size[self.geoms, None, :] * signs
        self.xy = np.zeros(2)
        self.previous = None

    def update(self, pelvis_quat, joint_angles):
        """Return estimated world position and wxyz orientation of the torso."""
        self.kin.qpos[3:7] = pelvis_quat
        self.kin.qpos[self.joint_addresses] = joint_angles
        mujoco.mj_kinematics(self.model, self.kin)
        rotation = self.kin.geom_xmat[self.geoms].reshape(2, 3, 3)
        corners = self.local_corners @ rotation.transpose(0, 2, 1)
        corners += self.kin.geom_xpos[self.geoms, None, :]
        corners = corners.reshape(-1, 3)
        if self.previous is not None:
            # Prefer corners close to the support plane at BOTH ends of the interval.
            # Blend corners within a few mm to soften heel/toe and double-support transitions.
            z = corners[:, 2]
            last_z = self.previous[:, 2]
            clearance = np.maximum(z - z.min(), last_z - last_z.min())
            weights = np.exp(-(clearance - clearance.min()) / self.blend_m)
            self.xy += np.average(self.previous[:, :2] - corners[:, :2], weights=weights, axis=0)
        self.previous = corners
        translation = np.r_[self.xy, -corners[:, 2].min()]
        return self.kin.xpos[self.torso] + translation, self.kin.xquat[self.torso].copy()
