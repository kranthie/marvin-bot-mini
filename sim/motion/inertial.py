"""Simulated pelvis IMU and a gravity-aided orientation estimate. No position fixes."""

import mujoco as mj
import numpy as np

from sim.mujoco.model import IMU_OFFSET


def add_imu(spec):
    """Measure specific force and angular rate in the pelvis axes at the board."""
    if spec.site("imu") is None:
        spec.body("pelvis").add_site(name="imu", pos=IMU_OFFSET)
    for name, kind in (
        ("rate", mj.mjtSensor.mjSENS_GYRO),
        ("accel", mj.mjtSensor.mjSENS_ACCELEROMETER),
    ):
        spec.add_sensor(name=name, type=kind, objtype=mj.mjtObj.mjOBJ_SITE, objname="imu")


class Inertial:
    """Reset at a known starting orientation. Heading drifts without an external fix.

    Noise and constant rate bias are repeatable stress assumptions, not a board
    calibration. The filter has no access to the simulated pose after reset.
    """

    def __init__(self, start_wxyz, dt, noise=0.0, seed=0):
        self.q = np.array(start_wxyz, dtype=float)
        self.q /= np.linalg.norm(self.q)
        self.dt = dt
        self.rng = np.random.default_rng(seed)
        self.noise = noise
        self.bias = self.rng.uniform(-0.004, 0.004, 3) * noise  # rad/s
        self.rate = np.zeros(3)
        self.rot = np.empty(9)

    def after_step(self, model, data):
        """Refresh the end-of-step gyro used by semi-implicit integration.

        mj_step leaves velocity sensors at the previous instant. Keep the
        accelerometer sample from the start of this interval. Score contacts
        before this call since the refreshed velocities describe a new pose.
        """
        mj.mj_kinematics(model, data)
        mj.mj_comPos(model, data)
        mj.mj_comVel(model, data)
        mj.mj_sensorVel(model, data)
        self.update(data.sensor("rate").data, data.sensor("accel").data)

    def update(self, gyro, accel):
        sample = self.noise * self.rng.uniform(-1, 1, 6)
        self.rate = gyro + self.bias + 0.02 * sample[:3]
        a = accel + 0.2 * sample[3:]
        norm = np.linalg.norm(a)
        omega = self.rate
        if abs(norm - 9.81) < 0.5:
            # At rest the accelerometer sees world up in local axes. A slow
            # correction limits the effect of brief horizontal accelerations.
            mj.mju_quat2Mat(self.rot, self.q)
            omega = omega + 0.2 * np.cross(a / norm, self.rot[6:])
        mj.mju_quatIntegrate(self.q, omega, self.dt)
