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
from sim.motion.pickup import SIZE, TOP, Trial, configure, run  # noqa: E402
from sim.mujoco.model import Robot  # noqa: E402


@pytest.mark.parametrize("trial", [Trial(dy_mm=33), Trial(friction=0)])
def test_miss_cannot_lift(trial):
    result = run(trial)
    assert not result["passed"]
    assert result["min_pad_force_n"] == 0
    assert result["min_lift_mm"] < 1


def test_lift_and_rigid_clearance(tmp_path):
    result = run(Trial(), tmp_path)
    assert result["passed"], result
    with np.load(tmp_path / "poses.npz") as poses:
        assert np.all(poses["pad_force_n"][-1000:] > 0.05)
        assert np.all(poses["block_pose"][-1000:, 2] > TOP + SIZE[2] / 2 + 0.05)
        # Sample approach, hold and lift. Inject a collision between the initial
        # pelvis and the prop in a second file to verify the geometric test.
        sample = {
            k: poses[k][[0, 3200, -1]]
            for k in ("joint_angles", "base_frame_pos", "base_frame_wxyz", "block_pose")
        }
    audit = PickupClearance()
    path = tmp_path / "samples.npz"
    np.savez(path, **sample)
    assert not audit.scan(path).failed.any()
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


def test_robot_reset_preserves_free_body_and_prop_mass():
    robot = Robot(covers=True, scene_setup=lambda spec: configure(spec, Trial(mass_g=15)))
    m = robot.model
    assert m.body("block").mass[0] == pytest.approx(0.015)
    assert m.joint("free_block").type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.neq == 0
    robot.set_pose({})
    np.testing.assert_array_equal(robot.data.qpos[-7:], m.qpos0[-7:])
    assert robot.data.qpos[-4] == 1


@pytest.mark.parametrize(
    "params",
    [
        dict(voltage=0),
        dict(delay_ms=-1),
        dict(friction=np.nan),
        dict(mass_g=-1),
        dict(delay_ms=1.2),
    ],
)
def test_bad_trial(params):
    with pytest.raises(ValueError):
        Trial(**params)
