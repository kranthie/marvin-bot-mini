"""The prop starts free on a stand and cannot follow a missed grasp."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mj = pytest.importorskip("mujoco")
pytest.importorskip("manifold3d")
pytest.importorskip("scipy")
pytest.importorskip("trimesh")

from cad.check_pickup import PickupClearance  # noqa: E402
from sim.motion import pickup  # noqa: E402
from sim.motion.pickup import (  # noqa: E402
    SIZE,
    TOP,
    Trial,
    configure,
    holdout_trials,
    plan,
    run,
    stress_trials,
    suite,
)
from sim.mujoco.model import Robot  # noqa: E402


@pytest.mark.parametrize("trial", [Trial(dy_mm=33), Trial(friction=0)])
def test_miss_cannot_lift(trial):
    result = run(trial)
    assert not result["passed"]
    assert result["min_pad_force_n"] == 0
    assert result["min_lift_mm"] < 1


@pytest.fixture(scope="module")
def audit():
    return PickupClearance()


def test_lift_and_rigid_clearance(tmp_path, audit):
    result = run(Trial(), tmp_path)
    assert result["passed"], result
    with np.load(tmp_path / "poses.npz") as poses:
        assert np.all(poses["pad_force_n"][-1000:] > 0.05)
        assert np.all(poses["block_pose"][-1000:, 2] > TOP + SIZE[2] / 2 + 0.05)
        # Inject a collision between the initial pelvis and the prop in a
        # short second file to verify the geometric test.
        sample = {
            k: poses[k][[0, 3200, -1]]
            for k in ("joint_angles", "base_frame_pos", "base_frame_wxyz", "block_pose")
        }
    result = audit.scan(tmp_path / "poses.npz")
    assert not result.failed.any()
    assert result.closest > 0.75  # nominal, including the transient during closure
    path = tmp_path / "samples.npz"
    np.savez(path, **sample)
    assert not audit.scan(path).failed.any()
    assert audit.scan(path, min_gap_mm=1).failed[-1]
    sample["block_pose"][0, :3] = sample["base_frame_pos"][0]
    sample["block_pose"][0, 2] += 0.02
    np.savez(path, **sample)
    assert audit.scan(path).failed.tolist() == [True, False, False]
    sample["block_pose"][0, 3:] = 0
    np.savez(path, **sample)
    with pytest.raises(ValueError, match="unit quaternions"):
        audit.scan(path)
    sample["base_frame_pos"][0, 0] = np.nan
    np.savez(path, **sample)
    with pytest.raises(ValueError, match="finite base_frame_pos"):
        audit.scan(path)


@pytest.mark.parametrize("batch,case", [(0, "trial06"), (0, "trial23"), (1, "trial115")])
def test_near_block_stays_clear_of_rigid_jaw(batch, case, tmp_path, audit):
    # These placements used to lift successfully while a corner moved
    # past the compliant pad and within 0.5 mm of the hard jaw.
    result = run(holdout_trials(batch)[case], tmp_path)
    assert result["passed"], result
    clearance = audit.scan(tmp_path / "poses.npz")
    assert not clearance.failed.any(), clearance.summary()
    assert clearance.closest >= 0.5


@pytest.mark.parametrize("trial", [holdout_trials(1)["trial70"], Trial(dx_mm=3, dy_mm=-3)])
def test_far_placement_allows_time_to_close(trial):
    # The earlier lift started with the gripper still closing in these cases.
    result = run(trial)
    assert result["passed"], result
    assert result["min_pad_force_n"] > 0.5


def test_placement_grid_and_negative_controls():
    trials = set(suite().values())
    for x in range(-2, 3):
        for y in range(-2, 3):
            assert Trial(dx_mm=x, dy_mm=y) in trials
    stress = set(stress_trials().values())
    assert trials.isdisjoint(stress)
    assert {Trial(dy_mm=33), Trial(friction=0), Trial(dx_mm=3, dy_mm=-3)} <= stress


def test_holdout_repeats_the_same_combined_variations():
    cases = holdout_trials()
    assert cases == holdout_trials()
    assert len(cases) == 60
    assert {trial.seed for trial in cases.values()} == set(range(100, 160))
    assert cases["trial23"].dx_mm == pytest.approx(-1.93049)
    for trial in cases.values():
        assert abs(trial.dx_mm) <= 2 and abs(trial.dy_mm) <= 2
        assert 5 <= trial.delay_ms <= 20
        assert 0.5 <= trial.friction <= 0.85


def test_new_holdout_batch_varies_placement_and_imu():
    first, second = holdout_trials(), holdout_trials(1)
    assert first == holdout_trials(0)
    assert second == holdout_trials(1)
    assert set(first).isdisjoint(second)
    assert {t.seed for t in second.values()} == set(range(160, 220))
    assert {t.dx_mm for t in first.values()}.isdisjoint(t.dx_mm for t in second.values())
    with pytest.raises(ValueError, match="batch"):
        holdout_trials(-1)


@pytest.mark.parametrize("options,batch", [([], 0), (["1"], 1)])
def test_holdout_cli_with_and_without_batch(monkeypatch, options, batch):
    actual = []

    def record(trial, out, *, scene):
        assert not scene
        actual.append(trial)
        return {"passed": True}

    monkeypatch.setattr(pickup, "run", record)
    monkeypatch.setattr(sys, "argv", ["pickup", "--holdout", *options])
    assert pickup.main() == 0
    assert actual == list(holdout_trials(batch).values())


def test_fixed_reach_ignores_object_and_sensor_perturbations():
    start, goals = plan(Trial())
    shifted, other = plan(Trial(dx_mm=-2, dy_mm=1, yaw_deg=5, mass_g=16, seed=3))
    np.testing.assert_array_equal(shifted, start)
    np.testing.assert_array_equal(other, goals)


@pytest.mark.parametrize("trial", [Trial(dx_mm=2, dy_mm=2), Trial(10.5, 20, friction=0.5, seed=2)])
def test_perturbed_lift(trial):
    result = run(trial)
    assert result["passed"], result
    assert result["min_lift_mm"] > 55
    assert result["min_pad_force_n"] > 1
    assert result["max_pad_force_n"] < 5


def test_robot_reset_preserves_free_body_and_prop_mass():
    trial = Trial(mass_g=15, yaw_deg=5)
    robot = Robot(covers=True, scene_setup=lambda spec: configure(spec, trial))
    m = robot.model
    for name in ("rate", "accel"):
        assert m.sensor(name).objid[0] == m.site("imu").id
    assert m.body("block").mass[0] == pytest.approx(0.015)
    assert m.joint("free_block").type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.neq == 0
    robot.set_pose({})
    np.testing.assert_array_equal(robot.data.qpos[-7:], m.qpos0[-7:])
    a = np.deg2rad(5) / 2
    np.testing.assert_allclose(robot.data.qpos[-4:], [np.cos(a), 0, 0, np.sin(a)])


@pytest.mark.parametrize(
    "params",
    [
        dict(voltage=0),
        dict(delay_ms=-1),
        dict(friction=np.nan),
        dict(mass_g=-1),
        dict(delay_ms=1.2),
        dict(yaw_deg=np.inf),
        dict(imu_noise=-1),
        dict(seed=-1),
        dict(seed=0.5),
    ],
)
def test_bad_trial(params):
    with pytest.raises(ValueError):
        Trial(**params)
