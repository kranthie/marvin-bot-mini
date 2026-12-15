"""Per-joint drive measurements for the intervals leading up to each replay pose."""

import hashlib
import math
from pathlib import Path

import numpy as np


def physics_substeps(control_dt, physics_dt):
    """Keep simulated time aligned with the policy and recorded motion timestamps."""
    if not all(math.isfinite(t) and t > 0 for t in (control_dt, physics_dt)):
        raise ValueError("invalid replay timing")
    steps = round(control_dt / physics_dt)
    if steps < 1 or not math.isclose(steps * physics_dt, control_dt, rel_tol=1e-6):
        raise ValueError("control period must span a whole number of physics steps")
    return steps


def skill_name(path):
    """Share labels between pose filenames and review rows, retaining the index separately."""
    stem = Path(path).stem.split("__")[0]
    return stem.removeprefix("soma_").removeprefix("proto_").split("_keypoints")[0]


def library_rng(seed, reference, clip, control_dt, joints):
    """Seek the full-library sensor stream to the start of one packaged motion.

    MotionPlayer includes both endpoints and rounds each resampled clip length
    separately. Every frame, including the terminal one, draws float64 uniforms
    for position, velocity and three angular rates. Each consumes one PCG64 word.
    The IMU uses its own per-clip generator.
    """
    counts, periods = reference["motion_num_frames"], reference["motion_dt"]
    if not 0 <= clip < len(counts):
        raise ValueError("clip index outside motion library")
    frames = sum(
        max(1, round((int(n) - 1) * float(dt) / control_dt) + 1)
        for n, dt in zip(counts[:clip], periods[:clip], strict=True)
    )
    rng = np.random.default_rng(seed)
    rng.bit_generator.advance(frames * (2 * joints + 3))
    return rng


def file_sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


class TorqueBursts:
    """Measure continuous and total time above the moving torque rule, per joint."""

    def __init__(self, thresholds_nm, timestep):
        self.limit = np.asarray(thresholds_nm)
        self.timestep = timestep
        self.current = np.zeros(len(self.limit), dtype=int)
        self.longest = np.zeros_like(self.current)
        self.above = np.zeros_like(self.current)
        self.steps = 0

    def step(self, torque):
        over = np.abs(torque) > self.limit
        self.current = (self.current + 1) * over
        np.maximum(self.longest, self.current, out=self.longest)
        self.above += over
        self.steps += 1

    def summary(self):
        return self.longest * self.timestep, self.above / max(1, self.steps)


class DriveTrace:
    """Store one clip in replay joint order. Frame zero has no incoming command interval."""

    def __init__(self, frames, params, substeps):
        self.substeps = substeps
        self.duty_gain = np.array([p.firmware_kp * p.error_gain for p in params])
        self.max_pwm = np.array([p.max_pwm for p in params])
        shape = (frames, len(params))
        self.fields = {
            key: np.zeros(shape, dtype=np.float64)
            for key in (
                "reference_rad",
                "issued_rad",
                "applied_mean_rad",
                "applied_last_rad",
                "peak_abs_torque_nm",
                "pwm_saturated_fraction",
            )
        }
        for key, values in self.fields.items():
            if key != "reference_rad":
                values[0] = np.nan

    def step(self, arrival_frame, applied, position, torque):
        """Observe one physics step before integration. Bus delay is already included in applied."""
        i = arrival_frame
        self.fields["applied_mean_rad"][i] += applied / self.substeps
        self.fields["applied_last_rad"][i] = applied
        peak = self.fields["peak_abs_torque_nm"][i]
        np.maximum(peak, np.abs(torque), out=peak)
        at_pwm_cap = np.abs(self.duty_gain * (applied - position)) >= self.max_pwm
        self.fields["pwm_saturated_fraction"][i] += at_pwm_cap / self.substeps
