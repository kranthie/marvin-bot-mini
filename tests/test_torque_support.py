"""A quasi-static arm torque check must actually load the palms during its hold."""

import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip("mujoco")

from sim.mujoco import check_torques as check  # noqa: E402


def test_pushup_rejects_a_forearm_support_within_torque_limits():
    robot = check.Robot(v_supply=check.V_EMPTY, covers=True)
    robot.params = [
        replace(p, max_pwm=0.0) if "shoulder" in name or "elbow" in name else p
        for name, p in zip(robot.names, robot.params, strict=True)
    ]
    torque, support_error = check.case_pushup(robot)
    # The disabled arms settle onto the forearms and would pass a torque-only gate.
    servos = check.joint_servos()
    for i, name in enumerate(robot.names):
        actuator = servos[name][2]
        stall = actuator["stall_torque"] * check.V_EMPTY / actuator["v_rated"]
        assert torque[:, i].max() < stall * check.RULE["peak_share_of_stall"]
        assert np.mean(torque[:, i] ** 2) ** 0.5 < actuator["rated_torque"]
    assert support_error is not None and "forearm_link" in support_error


def test_deep_squat_needs_sustained_depth_within_joint_limits():
    robot = check.Robot(v_supply=check.V_EMPTY, covers=True)
    robot.set_pose(check.STANCE)
    robot.place_on_floor()
    probe = check.SquatProbe(robot)
    # Two short dips separated by a higher pose must not count as one hold.
    for step in range(301):
        robot.data.qpos[2] = 0.2 if step == 150 else 0.14
        probe(step)
    assert any("0.25 s" in message for message in probe.errors())
    for step in range(301, 401):
        probe(step)
    assert not list(probe.errors())
    knee = robot.names.index("left_knee")
    robot.data.qpos[robot.qadr[knee]] = robot.hi[knee] + np.radians(0.1)
    probe(401)
    assert any("joint range" in message for message in probe.errors())
