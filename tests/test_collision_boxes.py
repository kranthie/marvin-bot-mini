"""The collision boxes (description/skeleton.yaml) against the parts: in every pose the clearance
check accepts (cad/check.py, the left side moved), no two boxes of bodies that do not share a joint
may overlap, or the simulated robot could not reach a pose the real one can. Leg against leg is
the policies' own business, as is a hanging arm against a leg swung out under it."""

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("manifold3d")

from cad import check  # noqa: E402

DEPTH = 0.002  # m of overlap allowed
LEG = ("thigh", "shin", "foot")
# known and open: the thigh meets the belly's front shell past 110° of hip pitch (the parts do
# too; docs/roadmap.md)
KNOWN = {("left_thigh_link", "torso_link")}


def overlaps(urdf: Path) -> list[str]:
    m = mujoco.MjSpec.from_file(str(urdf)).compile()
    d = mujoco.MjData(m)
    leg_joints = {n for n, j in check.JOINTS.items() if check.group(j["child"]) == "leg"}
    out = []
    for label, q in check.poses():
        d.qpos[:] = 0
        for n, v in check.allowed(q).items():
            d.qpos[m.jnt_qposadr[m.joint(n).id]] = np.radians(v)
        mujoco.mj_forward(m, d)
        leg_moved = any(q.get(n) for n in leg_joints)
        for c in d.contact[: d.ncon]:
            if c.dist > -DEPTH:
                continue
            a, b = sorted(m.body(m.geom_bodyid[g]).name for g in (c.geom1, c.geom2))
            if a == b or "world" in (a, b) or (a, b) in KNOWN:
                continue
            legs = [any(k in x for k in LEG) for x in (a, b)]
            if all(legs) or (any(legs) and leg_moved):
                continue
            out.append(f"{label}: {a} x {b}, {-c.dist * 1000:.1f} mm")
    return out


@pytest.mark.parametrize("name", ["marvin_bot_mini", "marvin_bot_mini_covers"])
def test_boxes_clear_where_the_parts_do(name):
    assert overlaps(ROOT / "description" / "urdf" / f"{name}.urdf") == []
