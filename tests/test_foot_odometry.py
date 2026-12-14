"""A planted sole moves opposite the torso. An elevated swing foot contributes negligibly."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
mujoco = pytest.importorskip("mujoco")

from sim.motion.foot_odometry import FootOdometry  # noqa: E402


@pytest.mark.parametrize("yaw", [0.0, np.pi / 2])
def test_relative_translation_and_stance_switch(yaw):
    model = mujoco.MjModel.from_xml_string("""
    <mujoco><worldbody><body name="torso" pos="3 4 5">
      <freejoint/><geom type="sphere" size=".1"/>
      <body name="left_foot_link" pos="0 .1 -.5">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 0 1"/>
        <geom type="box" size=".05 .02 .01"/>
      </body>
      <body name="right_foot_link" pos="0 -.1 -.5">
        <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 0 1"/>
        <geom type="box" size=".05 .02 .01"/>
      </body>
    </body></worldbody></mujoco>""")
    odom = FootOdometry(model, model.jnt_qposadr[1:], model.body("torso").id)
    quat = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    for joints, x in [
        ([0, 0, 0, 0.1], 0),
        ([-0.04, 0, 0.15, 0.1], 0.04),
        ([-0.04, 0, 0.15, 0], 0.04),
        ([0.20, 0.1, 0.12, 0], 0.07),
    ]:
        pos, rot = odom.update(quat, joints)
        np.testing.assert_allclose(pos, [x * np.cos(yaw), x * np.sin(yaw), 0.51], atol=1e-7)
        np.testing.assert_allclose(rot, quat)
