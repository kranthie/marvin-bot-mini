"""Write a walking policy with per-axis command gains baked into its ONNX input.

Run in the Isaac Lab environment or install numpy and onnx. The output takes the same
observations, in the same units, as the original. Calibrate on one operating condition and
check the new export on held-out seeds, supply voltages and servo delays.

  python sim/isaaclab/scale_walk_commands.py <exported dir> <new dir> --gains 0.90 0.85 1
"""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import onnx
from onnx import helper, numpy_helper


def scale_commands(source: Path, destination: Path, gains: list[float]) -> None:
    if destination.exists():
        raise FileExistsError(f"choose a new destination directory: {destination}")
    meta = json.loads((source / "policy.json").read_text())
    if "velocity_command_gains" in meta:
        raise ValueError("use the original export when calibrating command gains")
    if len(gains) != 3 or not np.all(np.isfinite(gains)) or min(gains) <= 0:
        raise ValueError("vx, vy and yaw gains must each be finite and positive")

    terms = meta["observations"]
    offset = 0
    for term in terms:
        if term["name"] == "velocity_commands" and term["dim"] == 3:
            break
        offset += term["dim"]
    else:
        raise ValueError("export needs a three-axis velocity_commands observation")
    scale = np.ones(sum(term["dim"] for term in terms), dtype=np.float32)
    scale[offset : offset + 3] = gains

    model = onnx.load(source / "policy.onnx")
    (observation,) = model.graph.input
    obs_type = observation.type.tensor_type
    if obs_type.elem_type != onnx.TensorProto.FLOAT or obs_type.shape.dim[-1].dim_value != len(
        scale
    ):
        raise ValueError("ONNX input does not match the float32 observation layout in policy.json")

    gain_name, scaled_obs = "velocity_command_scale", "scaled_walk_observation"
    for node in model.graph.node:
        for i, name in enumerate(node.input):
            if name == observation.name:
                node.input[i] = scaled_obs
    model.graph.initializer.append(numpy_helper.from_array(scale, name=gain_name))
    model.graph.node.insert(0, helper.make_node("Mul", [observation.name, gain_name], [scaled_obs]))
    onnx.checker.check_model(model)
    meta["velocity_command_gains"] = gains

    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination.parent) as tmp:
        export = Path(tmp) / "export"
        export.mkdir()
        onnx.save(model, export / "policy.onnx")
        (export / "policy.json").write_text(json.dumps(meta, indent=2) + "\n")
        export.rename(destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("source", type=Path, help="original walking policy export directory")
    parser.add_argument("destination", type=Path, help="new directory for the scaled policy")
    parser.add_argument("--gains", type=float, nargs=3, required=True, metavar=("VX", "VY", "YAW"))
    args = parser.parse_args()
    scale_commands(args.source, args.destination, args.gains)
