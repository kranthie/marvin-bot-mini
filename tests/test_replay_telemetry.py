"""A delayed command can switch partway through the interval leading to a recorded pose."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.motion.replay_telemetry import DriveTrace, TorqueBursts, library_rng, skill_name  # noqa: E402
from sim.servo_model import ServoParams  # noqa: E402


def test_replay_and_inspection_labels_for_custom_motion_files():
    assert skill_name("custom/sidestep.pt") == "sidestep"
    assert skill_name("proto_side_left__take2.pt") == "side_left"
    assert skill_name("folder/soma_wave_keypoints__5") == "wave"


def test_subset_noise_reproduces_full_stream_even_with_reversed_clip_order():
    # Resampled frame counts differ from source counts. Include a single pose
    # and both round-to-even cases to check the endpoint convention.
    source = {"motion_num_frames": [1, 6, 8, 285], "motion_dt": [0.02, 0.01, 0.01, 1 / 30]}
    seed, joints = 14, 27

    def frame(rng):
        return np.r_[rng.uniform(-1, 1, joints), rng.uniform(-1, 1, joints), rng.uniform(-1, 1, 3)]

    full = np.random.default_rng(seed)
    expected = [[frame(full) for _ in range(n)] for n in (1, 3, 5, 474)]
    for i in (3, 2, 0, 1, 3):
        rng = library_rng(seed, source, i, 0.02, joints)
        np.testing.assert_array_equal([frame(rng) for _ in expected[i]], expected[i])


def test_peak_limit_counts_both_directions_and_separate_bursts():
    bursts = TorqueBursts([1.0, 2.0], 0.002)
    for step in [[1.1, 2.0], [-1.2, 0.0], [1.0, 2.1], [1.2, 2.2], [1.3, -2.3]]:
        bursts.step(step)
    duration, share = bursts.summary()
    np.testing.assert_allclose(duration, [0.004, 0.006])
    np.testing.assert_allclose(share, [0.8, 0.6])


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
