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
    names.extend(["left_hip_pitch", "right_hip_pitch"])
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


class Sidestep:
    """The pelvis faces world +y. World -x points to its left."""

    total_frames = 3
    bodies = ["right_foot_link", "pelvis", "left_foot_link"]

    def __init__(self, travel=(-0.5, 0), width=0.04, turn=False):
        self.travel = np.array(travel)
        self.width = width
        self.turn = turn

    def get_state_at_frame(self, k):
        pos = np.zeros((3, 3))
        pos[:, :2] = self.travel * k / 2
        width = self.width if k == 1 else 0.10
        pos[[0, 2], 0] += [width / 2, -width / 2]
        rot = np.zeros((3, 4))
        rot[1, 2:] = [0, 1] if self.turn and k == 2 else np.sqrt(0.5)
        return {"body_pos": pos, "body_rot": rot}


@pytest.mark.parametrize("travel", [(-0.5, 0.1), (0.5, -0.1)])
def test_close_sidestep_keeps_weight_shift_and_bounds_correction(travel):
    avoid = guard(gap_mm=60)
    q = np.deg2rad([3, 0, 0, -3, 0])
    zero = np.zeros_like(q)
    hips = [0, 3]
    # The normal guard has no reason to act at this distance.
    np.testing.assert_array_equal(avoid(q, q, zero)[hips], q[hips])
    avoid.set_reference(Sidestep(travel), Sidestep.bodies)
    corrected = avoid(q, q, zero)
    np.testing.assert_allclose(np.rad2deg(corrected[hips]), [3.75, -2.25])
    assert corrected[2] == 0.33
    for angle, expected in [(-4, -1.5), (2, 2)]:
        q[hips] = np.deg2rad(angle)
        np.testing.assert_allclose(np.rad2deg(avoid(q, q, zero)[hips]), expected)


@pytest.mark.parametrize(
    "other",
    [
        Sidestep((0, 0.5)),
        Sidestep((-0.5, 0.35)),
        Sidestep((-0.1, 0)),
        Sidestep(width=0.09),
        Sidestep(turn=True),
    ],
)
def test_next_reference_resets_sidestep_control(other):
    avoid = guard()
    q = np.zeros(5)
    avoid.set_reference(Sidestep(width=-0.01), Sidestep.bodies)
    assert avoid.close_sidestep
    avoid.set_reference(other, Sidestep.bodies)
    assert not avoid.close_sidestep
    assert not avoid(q, q, q)[[0, 3]].any()


def test_sidestep_correction_does_not_stack_with_geometric_guard():
    avoid = guard(gap_mm=3)
    avoid.set_reference(Sidestep(), Sidestep.bodies)
    q = np.zeros(5)
    correction = np.rad2deg(avoid(q, q, q)[[0, 3]])
    np.testing.assert_allclose(correction, 1.5)


@pytest.mark.parametrize("sign, trailing", [(-1, 1), (1, 0)])
def test_sidestep_recovery_pushes_the_trailing_leg_in_the_start_heading(sign, trailing):
    # Here the initial forward direction is +Y, so leftward travel is -X.
    avoid = guard()
    avoid.set_reference(Sidestep((sign * 0.5, 0)), Sidestep.bodies)
    q = np.deg2rad([6, 2, 3, 6, 1, 0, 0])
    before = q.copy()
    result = avoid.recover_travel(q, np.array([sign * 0.4, 0.0]))
    change = np.rad2deg(result - q)
    expected = np.zeros(7)
    expected[[3, 0][trailing]] = 4.0
    expected[[5, 6]] = [1.5 * sign, -1.5 * sign]
    np.testing.assert_allclose(change, expected)
    np.testing.assert_array_equal(q, before)
    # Half the lag ramp and half the hip opening produce one quarter of the push.
    half = q / 2
    result = avoid.recover_travel(half, np.array([sign * 0.12, 0.0]))
    np.testing.assert_allclose(np.rad2deg(result - half), expected / 4)


def test_sidestep_recovery_ignores_cross_track_error_overshoot_and_closed_legs():
    avoid = guard()
    q = np.deg2rad([6, 0, 0, 6, 0, 0, 0])
    avoid.set_reference(Sidestep(), Sidestep.bodies)
    for error in ([0, 1], [0.25, 0], [-0.09, 1]):
        np.testing.assert_array_equal(avoid.recover_travel(q, np.array(error)), q)
    lag = np.array([-0.2, 0])
    np.testing.assert_array_equal(avoid.recover_travel(-q, lag), -q)
    avoid.set_reference(Sidestep(width=0.10), Sidestep.bodies)
    np.testing.assert_array_equal(avoid.recover_travel(q, lag), q)
