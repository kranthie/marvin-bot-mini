"""Calibrating the ONNX export must preserve the observations surrounding the commands."""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

onnx = pytest.importorskip("onnx")
ort = pytest.importorskip("onnxruntime")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.isaaclab.scale_walk_commands import scale_commands  # noqa: E402


def test_scaling_preserves_other_observations_and_original_export(tmp_path):
    terms = [
        {"name": "gravity", "dim": 2},
        {"name": "velocity_commands", "dim": 3},
        {"name": "actions", "dim": 1},
    ]
    original = tmp_path / "original"
    original.mkdir()
    (original / "policy.json").write_text(json.dumps({"observations": terms}))
    tensor = onnx.helper.make_tensor_value_info
    graph = onnx.helper.make_graph(
        [onnx.helper.make_node("Identity", ["obs"], ["out"])],
        "echo observations",
        [tensor("obs", onnx.TensorProto.FLOAT, [1, 6])],
        [tensor("out", onnx.TensorProto.FLOAT, [1, 6])],
    )
    model = onnx.helper.make_model(graph, opset_imports=[onnx.helper.make_opsetid("", 17)])
    model.ir_version = 9
    onnx.save(model, original / "policy.onnx")
    calibrated = tmp_path / "scaled"
    gains = [0.5, 2.0, 0.25]
    scale_commands(original, calibrated, gains)
    x = np.array([[1, 2, 3, 4, 5, 6]], dtype=np.float32)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    for folder, expected in ((original, x), (calibrated, [[1, 2, 1.5, 8, 1.25, 6]])):
        session = ort.InferenceSession(str(folder / "policy.onnx"), options)
        np.testing.assert_array_equal(session.run(None, {"obs": x})[0], expected)
    assert json.loads((calibrated / "policy.json").read_text())["velocity_command_gains"] == gains
    with pytest.raises(FileExistsError):
        scale_commands(original, original, gains)
    with pytest.raises(ValueError, match="original export"):
        scale_commands(calibrated, tmp_path / "again", gains)
