"""The site should show the fitted harness on the links that actually carry it."""

import sys
from collections import Counter
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "site/scripts"))
pytest.importorskip("manifold3d")
pytest.importorskip("trimesh")
np = pytest.importorskip("numpy")

from build_model import parse_urdf, wiring_routes  # noqa: E402

from cad import electronics, harness, wiring  # noqa: E402
from cad.drawing import UPPER_OFFSET  # noqa: E402


def test_site_wiring_matches_cad_in_the_urdf_zero_pose():
    desc = ROOT / "description"
    cad = yaml.safe_load((desc / "cad_model.yaml").read_text())
    routes = wiring_routes(cad)
    assert Counter(r["kind"] for r in routes) == dict(servo=27, power=3, signal=5, ribbon=1)
    by_name = {r["name"]: r["points"] for r in routes}
    assert len(by_name) == len(routes)

    _, joints = parse_urdf(desc / "urdf/marvin_bot_mini_covers.urdf")
    parents = {j["child"]: j for j in joints}

    def world(points):
        result = []
        for point in points:
            xyz = np.array(point["xyz"])
            link = point["link"]
            while link != "pelvis":
                joint = parents[link]
                xyz += joint["xyz"]
                link = joint["parent"]
            result.append(xyz * 1000)
        return np.array(result)

    fitted = wiring.load()
    for lead in fitted["leads"]:
        name = f"{lead['frm']} → {lead['to']}".replace("_", " ")
        routed = world(by_name[name.capitalize()])
        np.testing.assert_allclose(routed[1:-1], lead["path"], atol=0.001)
        np.testing.assert_allclose(routed[-1], harness.connector(lead["to"]), atol=0.001)
        if lead["chain"].startswith("left "):
            right = world(by_name[name.replace("left ", "right ").capitalize()])
            expected = routed * [1, -1, 1]
            if lead["frm"] == "adapter":
                expected[0] = electronics.servo_socket("right leg") + UPPER_OFFSET
            elif lead["frm"] == "power board":
                expected[0] = harness.POWER_BOARD
            np.testing.assert_allclose(right, expected, atol=0.001)

    for run in fitted["runs"]:
        np.testing.assert_allclose(world(by_name[run["name"]])[1:-1], run["path"], atol=0.001)

    # Multiple joints can lie between the sockets. Check link order in both
    # directions, particularly where the saved crossing list runs backwards.
    def links(name):
        return list(dict.fromkeys(p["link"] for p in by_name[name]))

    assert links("camera ribbon") == ["head_link", "neck_link", "torso_link"]
    assert links("Neck yaw → neck pitch") == ["torso_link", "neck_link", "head_link"]
    assert links("IMU cable") == ["pelvis", "torso_link"]
    assert links("Right hip pitch → right hip yaw") == [
        "right_hip_roll_link",
        "right_hip_pitch_link",
        "right_thigh_link",
    ]
