"""Publishing a preview must be explicit, and the optional trim must stay on the moving link."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
np = pytest.importorskip("numpy")
mujoco = pytest.importorskip("mujoco")

from sim.mujoco.scene import Recorder, geometry  # noqa: E402
from tools import render_robot  # noqa: E402


def test_previews_do_not_overwrite_published_media(monkeypatch, tmp_path):
    assert render_robot.DEFAULT_OUT == render_robot.ROOT / "outputs" / "renders"
    monkeypatch.setattr(render_robot, "DEFAULT_OUT", tmp_path / "renders")
    written = []

    def record(case, out_dir, **options):
        written.append((case, out_dir, options))

    monkeypatch.setattr(render_robot, "animate", record)
    monkeypatch.setattr(sys, "argv", ["render_robot", "--case", "squat"])
    assert render_robot.main() == 0
    assert written == [("squat", tmp_path / "renders", {"scene": False, "two_colour": False})]

    for mode in ("--scene", "--out-dir"):
        monkeypatch.setattr(sys, "argv", ["render_robot", "--case", "squat", mode, str(tmp_path)])
        assert render_robot.main() == 0
        assert written[-1] == ("squat", tmp_path, {"scene": mode == "--scene", "two_colour": False})


@pytest.mark.parametrize(
    "argv",
    [
        ["--scene", "a", "--out-dir", "b"],
        ["--case", "squat", "--cad-stills", "a"],
        ["--two-colour"],
    ],
)
def test_invalid_render_modes_fail_before_writing(monkeypatch, argv):
    monkeypatch.setattr(sys, "argv", ["render_robot", *argv])
    with pytest.raises(SystemExit) as error:
        render_robot.main()
    assert error.value.code == 2


def test_trim_preserves_body_frame_volume_and_animation(tmp_path):
    pytest.importorskip("manifold3d")
    trimesh = pytest.importorskip("trimesh")
    # Small wall crossing the shoulder ring. No generated STL required on a clean checkout.
    mesh = trimesh.creation.box([0.006, 0.04, 0.04])
    points = " ".join(map(str, mesh.vertices.ravel()))
    faces = " ".join(map(str, mesh.faces.ravel()))
    model = mujoco.MjModel.from_xml_string(f"""
    <mujoco>
      <asset><mesh name="left_shoulder_cover" vertex="{points}" face="{faces}"/></asset>
      <worldbody><body pos="0.2 0.3 0.4"><joint axis="1 0 0"/>
        <geom type="mesh" mesh="left_shoulder_cover" pos="0.034 0.025 0"/>
        <geom type="box" size="0.001 0.002 0.003" group="3"/>
      </body></worldbody>
    </mujoco>""")
    single = geometry(model)
    assert single["ngeom"] == 1
    data = mujoco.MjData(model)
    rec = Recorder(model, 15, two_colour=True)
    for angle in (0.0, 0.5):
        data.qpos[0] = angle
        mujoco.mj_forward(model, data)
        rec.add(data)
    rec.save(tmp_path / "scene.npz")
    with np.load(tmp_path / "scene.npz") as scene:
        assert scene["ngeom"] == 2
        assert scene["b0"] == scene["b1"] == single["b0"]
        assert scene["c0"][0] > 0.9 and scene["c1"][0] < 0.1
        assert not np.allclose(scene["quat"][0, 1], scene["quat"][1, 1])
        regions = [trimesh.Trimesh(scene[f"v{i}"], scene[f"f{i}"]) for i in range(2)]
        assert all(part.volume > 0 for part in regions)
        assert sum(part.volume for part in regions) == pytest.approx(mesh.volume)
        expected = mesh.apply_translation([0.034, 0.025, 0]).bounds
        np.testing.assert_allclose(trimesh.util.concatenate(regions).bounds, expected, atol=1e-7)
