"""Test assisted foot correction on two hinged legs without generated meshes."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mujoco = pytest.importorskip("mujoco")

from sim.motion.foot_clearance import PAIRS, FootClearance  # noqa: E402


class Forecast:
    """Stand in for HandClearance with a known, moving pair of foot meshes."""

    def __init__(self, gap_mm, delay_s):
        self.delay = delay_s
        vertices = " ".join(str((i - 0.5) * 0.01) for xyz in np.ndindex(2, 2, 2) for i in xyz)
        meshes, legs = [], []
        for side, sign in [("left", 1), ("right", -1)]:
            geoms = []
            for i, part in enumerate(sorted({n for pair in PAIRS for n in pair})):
                if not part.startswith(side):
                    continue
                meshes.append(f'<mesh name="{part}" vertex="{vertices}"/>')
                x = 0 if part in ("left_heel_cover", "right_foot_sole") else 1 + i
                geoms.append(f'<geom type="mesh" mesh="{part}" pos="{x} 0 -0.2"/>')
            y = sign * (10 + gap_mm) / 2000
            legs.append(
                f'<body pos="0 {y} 0"><joint name="{side}_hip_roll" axis="{sign} 0 0"/>'
                f"{''.join(geoms)}</body>"
            )
        xml = (
            f"<mujoco><asset>{''.join(meshes)}</asset>"
            f"<worldbody>{''.join(legs)}</worldbody></mujoco>"
        )
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)

    def __call__(self, goal, pos, vel):
        self.d.qpos[:] = (pos + self.delay * vel + 0.55 * (goal - pos))[[3, 0]]
        mujoco.mj_fwdPosition(self.m, self.d)
        result = goal.copy()
        result[2] = 0.33
        return result


def guard(gap_mm=30, delay_s=0.01):
    # Deliberately use a different command order from the kinematic model.
    names = ["right_hip_roll", "left_ankle_roll", "elbow", "left_hip_roll", "right_ankle_roll"]
    bounds = np.deg2rad(np.tile([-15, 15], (len(names), 1)))
    return FootClearance(names, bounds, Forecast(gap_mm, delay_s))


@pytest.mark.parametrize("gap", [-2, 0, 3, 9, 15])
def test_both_hips_open_only_within_guard_distance(gap):
    avoid = guard(gap)
    q = np.zeros(5)
    result = avoid(q, q, q)
    assert not q.any()
    assert result[2] == 0.33
    assert not result[[1, 4]].any()
    hips = result[[3, 0]]
    if gap > 10:
        assert not hips.any()
        return
    assert np.all((0 < hips) & (hips <= np.deg2rad(1.5)))
    # Re-evaluate the next forecast to verify real separation has increased.
    hands = avoid.hands
    hands(result, q, q)
    a, b = avoid.pairs[PAIRS.index(("left_heel_cover", "right_foot_sole"))]
    assert mujoco.mj_geomDistance(hands.m, hands.d, a, b, 0.05, None) > gap / 1000


def test_closing_speed_moves_the_forecast_inside_the_margin():
    avoid = guard(gap_mm=13, delay_s=0.02)
    pose = np.zeros(5)
    closing = np.array([-1.0, 0, 0, -1.0, 0])
    assert (avoid(pose, pose, closing)[[0, 3]] > 0).all()
    assert not avoid(pose, pose, -closing)[[0, 3]].any()


def test_ankle_brake_is_symmetric_bounded_and_leaves_retreat_alone():
    avoid = guard()
    q = np.deg2rad([0, -14, 0, 0, 14])
    vel = np.array([0, -1, 0, 0, 1])
    goal = np.deg2rad([0, -15, 0, 0, 15])
    ankles = [1, 4]
    braking = avoid(goal, q, vel)
    np.testing.assert_allclose(np.rad2deg(braking[ankles]), [-10.5, 10.5])
    leaving = avoid(goal, q, -vel)
    np.testing.assert_allclose(np.rad2deg(leaving[ankles]), [-14.5, 14.5])
    retreat = goal * 0.8
    np.testing.assert_array_equal(avoid(retreat, q, vel)[ankles], retreat[ankles])
    assert not braking[[0, 3]].any()


def test_longer_delay_triggers_earlier_braking():
    goal = np.deg2rad([0, 14.5, 0, 0, 0])
    pos = np.deg2rad([0, 13, 0, 0, 0])
    vel = np.array([0, 0.4, 0, 0, 0])
    assert guard(delay_s=0)(goal, pos, vel)[1] == pytest.approx(goal[1])
    assert guard(delay_s=0.02)(goal, pos, vel)[1] < goal[1]
