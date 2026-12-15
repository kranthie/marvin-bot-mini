"""Check replay sensing and contact measurements on small MuJoCo scenes."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mj = pytest.importorskip("mujoco")

from sim.motion.contact_log import ContactLog  # noqa: E402
from sim.motion.inertial import IMU_OFFSET, Inertial, add_imu  # noqa: E402


@pytest.fixture
def supported():
    model = mj.MjModel.from_xml_string("""
    <mujoco>
      <default><geom type="box" size=".1 .1 .05" mass="1"/></default>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 .01"/>
        <body name="pelvis" pos="0 0 .05"><freejoint/><geom mass="2"/></body>
        <body name="left_foot_link" pos="1 0 .05"><freejoint name="left"/><geom/></body>
        <body name="right_foot_link" pos="-1 0 .05"><freejoint name="right"/><geom/></body>
      </worldbody>
    </mujoco>
    """)
    data = mj.MjData(model)
    mj.mj_step(model, data, nstep=400)
    return model, data


def test_peak_load_sums_points_within_each_step(supported):
    model, data = supported
    contacts = ContactLog(model)
    for _ in range(3):
        mj.mj_step(model, data)
        contacts.step(data)
    report = contacts.summary()
    # Each box rests on four contacts. Each step carries the same weight.
    assert data.ncon == 12
    assert report["other_peak_contact_n"] == pytest.approx({"pelvis / world": 19.62})
    assert report["peak_foot_force_n"] == pytest.approx([9.81, 9.81])
    assert report["double_support_fraction"] == 1
    assert report["longest_unsupported_s"] == 0
    assert report["sole_slip_mm"] == pytest.approx([0, 0], abs=1e-9)


def test_slip_uses_pre_step_contact_point_velocity(supported):
    model, data = supported
    contacts = ContactLog(model)
    # Left slides at 0.3 m/s. Right spins about a stationary centre, so all
    # four corners travel at the same radius times the angular speed.
    data.joint("left").qvel[0] = 0.3
    data.joint("right").qvel[5] = 2
    mj.mj_step(model, data)
    contacts.step(data)
    expected = np.array([0.3, 2 * np.hypot(0.1, 0.1)]) * model.opt.timestep * 1000
    np.testing.assert_allclose(contacts.summary()["sole_slip_mm"], expected)


def test_support_counts_only_loaded_feet(supported):
    model, data = supported
    contacts = ContactLog(model)
    for i in range(5):
        if i == 1:
            data.joint("left").qpos[2] += 0.2
        if i == 2:
            data.joint("right").qpos[2] += 0.2
        mj.mj_step(model, data)
        contacts.step(data)
    report = contacts.summary()
    assert report["double_support_fraction"] == pytest.approx(1 / 5)
    assert report["longest_unsupported_s"] == pytest.approx(3 * model.opt.timestep)


def test_after_step_refreshes_gyro_and_preserves_accelerometer():
    spec = mj.MjSpec.from_string("""
    <mujoco>
      <option integrator="implicitfast" timestep="0.002" gravity="0 0 0"/>
      <worldbody><body name="pelvis" quat="1 0 0 1">
        <freejoint/><geom type="sphere" size=".1" mass="1"/>
      </body></worldbody>
    </mujoco>
    """)
    add_imu(spec)
    model = spec.compile()
    np.testing.assert_allclose(model.site("imu").pos, IMU_OFFSET)
    data = mj.MjData(model)
    estimate = Inertial(data.qpos[3:7], model.opt.timestep)
    # Accelerate from rest about a local axis. Integrating the stale gyro
    # from the beginning of the interval would miss the first rotation.
    data.qfrc_applied[3] = 0.2
    for _ in range(10):
        mj.mj_step(model, data)
        accel = data.sensor("accel").data.copy()
        estimate.after_step(model, data)
        np.testing.assert_array_equal(data.sensor("accel").data, accel)
        np.testing.assert_allclose(estimate.rate, data.qvel[3:6], atol=1e-12)
        np.testing.assert_allclose(estimate.q, data.qpos[3:7], atol=1e-12)
    assert estimate.rate[0] > 0.5


def test_gravity_corrects_tilt_and_rejects_high_acceleration():
    start = np.array([np.cos(0.1), np.sin(0.1), 0, 0])
    estimate = Inertial(start, 0.002)
    estimate.update(np.zeros(3), np.array([0, 0, 20]))
    np.testing.assert_allclose(estimate.q, start)
    for _ in range(100):
        estimate.update(np.zeros(3), np.array([0, 0, 9.81]))
    assert 0 < estimate.q[1] < start[1]
    assert np.linalg.norm(estimate.q) == pytest.approx(1)


def test_noise_and_bias_use_a_repeatable_local_seed():
    def sample(seed):
        estimate = Inertial([1, 0, 0, 0], 0.002, noise=0.5, seed=seed)
        estimate.update(np.zeros(3), np.array([0, 0, 9.81]))
        return np.r_[estimate.bias, estimate.rate, estimate.q]

    np.testing.assert_array_equal(sample([1, 2]), sample([1, 2]))
    assert not np.array_equal(sample([1, 2]), sample([1, 3]))
