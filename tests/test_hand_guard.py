"""Exercise the geometry-only arm correction without generated STL files."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mujoco = pytest.importorskip("mujoco")
from sim.motion import hand_clearance as guard  # noqa: E402


def make_guard(monkeypatch, side, gap_mm):
    """One near pair with a real hinge Jacobian. All other boxes are distant."""
    names = [
        f"{s}_{joint}"
        for s in ("left", "right")
        for joint in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")
    ]
    vert = " ".join(str((i - 0.5) * 0.01) for xyz in np.ndindex(2, 2, 2) for i in xyz)
    meshes, static, moving = [], [], []
    for i, part in enumerate(sorted({n for pair in guard.PAIRS for n in pair})):
        meshes.append(f'<mesh name="{part}" vertex="{vert}"/>')
        geom = f'<geom type="mesh" mesh="{part}"'
        if part == f"{side}_jaw":
            moving.append(f'{geom} pos="0.2 0 0"/>')
        elif part == f"{side}_hip_roll_bracket":
            static.append(f'{geom} pos="0.2 {0.010 + gap_mm / 1000} 0"/>')
        else:
            static.append(f'{geom} pos="{1 + i} 0 0"/>')
    # As on the real arm, all four steering hinges are ancestors of the jaw.
    for arm in ("left", "right"):
        for name in names:
            if name.startswith(arm):
                static.append(
                    f'<body><joint name="{name}" axis="0 0 1"/>'
                    '<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>'
                )
        if side == arm:
            static.extend(moving)
        static.append("</body>" * 4)
    xml = (
        f"<mujoco><asset>{''.join(meshes)}</asset><worldbody>{''.join(static)}</worldbody></mujoco>"
    )
    model = mujoco.MjModel.from_xml_string(xml)
    robot = SimpleNamespace(model=model, data=mujoco.MjData(model))
    monkeypatch.setattr(guard, "Robot", lambda **kwargs: robot)
    return guard.HandClearance(names, 12, 0.01), names


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("gap", [-2, 0, 4, 25])
def test_only_threatened_arm_moves_away(monkeypatch, side, gap):
    avoid, names = make_guard(monkeypatch, side, gap)
    goal = np.zeros(len(names))
    result = avoid(goal, goal, goal)
    assert not goal.any()
    selected = np.array([n.startswith(side) for n in names])
    if gap > 12:
        np.testing.assert_array_equal(result, goal)
    else:
        assert np.all((-0.15 <= result[selected]) & (result[selected] < 0))
        assert not result[~selected].any()
        # Check the corrected forecast with a second distance query.
        avoid(result, goal, goal)
        pair = guard.PAIRS.index((f"{side}_jaw", f"{side}_hip_roll_bracket"))
        a, b = [p for _, _, pairs in avoid.sides for p in pairs][pair]
        assert mujoco.mj_geomDistance(avoid.m, avoid.d, a, b, 0.05, None) > 0.01


def test_velocity_toward_hip_triggers_early_correction(monkeypatch):
    avoid, names = make_guard(monkeypatch, "right", 15)
    goal = np.zeros(len(names))
    velocity = goal.copy()
    velocity[names.index("right_shoulder_pitch")] = 3.0
    assert not avoid(goal, goal, -velocity).any()
    assert avoid(goal, goal, velocity)[names.index("right_shoulder_pitch")] < 0


def test_degenerate_query_retries_without_moving_the_part(monkeypatch):
    data = SimpleNamespace(geom_xpos=np.ones((2, 3)))
    answers = iter([0, 0, 0.002])
    monkeypatch.setattr(mujoco, "mj_geomDistance", lambda *args: next(answers))
    assert guard._distance(None, data, 0, 1, 0.012, np.empty(6)) == 0.002
    np.testing.assert_array_equal(data.geom_xpos, np.ones((2, 3)))
