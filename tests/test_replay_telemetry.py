"""A delayed command can switch partway through the interval leading to a recorded pose."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.motion.replay_telemetry import DriveTrace  # noqa: E402
from sim.servo_model import ServoParams  # noqa: E402


def test_delayed_command_transition_and_initial_pose():
    servo = ServoParams(kt=1, R=1, firmware_kp=2, error_gain=1, max_pwm=0.5)
    trace = DriveTrace(frames=2, params=[servo], substeps=2)
    fields = trace.fields
    fields["reference_rad"][:] = [[0.0], [0.3]]
    fields["issued_rad"][1] = [0.4]
    trace.step(1, np.array([0.0]), np.array([0.0]), np.array([-0.06]))
    trace.step(1, np.array([0.4]), np.array([0.01]), np.array([0.05]))

    for key, values in fields.items():
        if key != "reference_rad":
            assert np.isnan(values[0]).all()
    np.testing.assert_allclose(fields["reference_rad"][:, 0], [0.0, 0.3])
    np.testing.assert_allclose(fields["issued_rad"][1], [0.4])
    np.testing.assert_allclose(fields["applied_mean_rad"][1], [0.2])
    np.testing.assert_allclose(fields["applied_last_rad"][1], [0.4])
    np.testing.assert_allclose(fields["pwm_saturated_fraction"][1], [0.5])
    np.testing.assert_allclose(fields["peak_abs_torque_nm"][1], [0.06])
