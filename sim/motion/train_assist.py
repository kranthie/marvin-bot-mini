"""Experimental CPU distillation of the deep stance servo correction.

Run as a module in the ProtoMotions environment with a recorded assisted
rollout. The normal replay continues to use analytical inverse dynamics.
"""

import argparse
from pathlib import Path

import numpy as np
import torch
from scipy.spatial.transform import Rotation
from torch import nn

from sim.motion.deep_tracking import servo_gains, stance_trajectory
from sim.motion.replay_telemetry import file_sha256


def features(q, dt, voltage, delay, names):
    """Use only one clip at a time. Central differences use up to two future frames."""
    stiffness, damping = servo_gains(names, voltage)
    lead = torch.as_tensor(damping / stiffness, dtype=q.dtype)
    speed = torch.gradient(q, spacing=dt, dim=0)[0]
    acceleration = torch.gradient(speed, spacing=dt, dim=0)[0]
    base = q + speed * (delay + dt / 2 + lead)
    return torch.cat((q, speed, acceleration), dim=1), base


def transitions(poses, requested, dt, voltage, delay, names):
    """The command recorded at k+1 was issued from the observation at k."""
    if len(poses) != len(requested) or len(poses) < 3:
        raise ValueError("one trace row per reference frame is required")
    x, base = features(poses, dt, voltage, delay, names)
    y = requested[1:] - base[:-1]
    if not torch.isfinite(x).all() or not torch.isfinite(y).all():
        raise ValueError("nonfinite transition")
    return x[:-1], y


def _angles(model, poses, names):
    indices = [model.joint(n).qposadr[0] for n in names]
    return torch.as_tensor(poses[:, indices], dtype=torch.float32)


def examples(trace_path, motions):
    """Load a matching unmodified reference and pre-guard requests from replay."""
    run = torch.load(trace_path, map_location="cpu", weights_only=True)
    trace = run.get("drive_trace", {})
    if not {"reference_sha256", "policy_rad", "requested_rad"}.issubset(trace):
        raise ValueError("missing teacher commands, record with --assist --record-drives")
    if run.get("precision") or run.get("learned_plan_sha256") or trace.get("learned_plan_sha256"):
        raise ValueError("use a trace from the default analytical planner")
    if trace["reference_sha256"] != file_sha256(motions):
        raise ValueError("motion library does not match recorded reference")
    if not (trace["covers"] and trace["assist"]) or trace["reference_grip"]:
        raise ValueError("use --covers --assist --record-drives without --reference-grip")
    from deployment.motion_utils import MotionPlayer

    from sim.motion.replay_mujoco import build

    ref = torch.load(motions, map_location="cpu", weights_only=True)
    indices = {name: i for i, name in enumerate(ref["motion_files"])}
    dt = run["control_dt"]
    names, bodies = trace["joint_names"], trace["body_names"]
    model = build(covers=True)
    pairs = []
    bypass = 0
    for clip, offset, count, controller in zip(
        run["motion_files"],
        run["length_starts"],
        run["motion_num_frames"],
        run["clip_controllers"],
        strict=True,
    ):
        rows = slice(int(offset), int(offset + count))
        requested = trace["requested_rad"][rows]
        if controller != "deep_stance":
            if not torch.equal(requested[1:], trace["policy_rad"][rows][1:]):
                raise ValueError("regular clip has a modified policy request")
            bypass += len(requested) - 1
            continue
        player = MotionPlayer(str(motions), motion_index=indices[clip], control_dt=dt)
        fitted = stance_trajectory(model, names, bodies, player, dt)
        if fitted is None:
            raise ValueError(f"stance selection changed for {clip}")
        q = _angles(model, fitted[0], names)
        pairs.append(transitions(q, requested, dt, trace["voltage"], trace["delay_s"], names))
    if not pairs:
        raise ValueError("no deep stance transitions in the trace")
    x = torch.cat([pair[0] for pair in pairs])
    y = torch.cat([pair[1] for pair in pairs])
    print(f"{len(x)} fitted transitions, {bypass} unmodified policy transitions bypassed")
    return x, y, names, dt


def _network(n):
    return nn.Sequential(
        nn.Linear(3 * n, 128), nn.SiLU(), nn.Linear(128, 128), nn.SiLU(), nn.Linear(128, n)
    )


def train(x, y, names, dt, steps=2500, seed=123):
    if steps < 1:
        raise ValueError("steps must be positive")
    torch.manual_seed(seed)
    mu, scale = x.mean(0), x.std(0).clamp(min=0.004)
    bias, spread = y.mean(0), y.std(0).clamp(min=0.025)
    x, y = (x - mu) / scale, (y - bias) / spread
    model = _network(len(names))
    opt = torch.optim.AdamW(model.parameters(), lr=0.003, weight_decay=1e-4)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=steps, eta_min=3e-5)
    for _ in range(steps):
        index = torch.randint(len(x), (256,))
        loss = (model(x[index]) - y[index]).square().mean()
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
        schedule.step()
    return dict(
        format="stance-residual-v1",
        model=model.state_dict(),
        joint_names=list(names),
        dt=dt,
        mu=mu,
        scale=scale,
        bias=bias,
        spread=spread,
        steps=steps,
        seed=seed,
    )


class LearnedPlanner:
    """An opt-in planner for DeepTracking. Retains its pitch feedback and joint bounds."""

    def __init__(self, path):
        self.state = torch.load(path, map_location="cpu", weights_only=True)
        if not isinstance(self.state, dict) or self.state.get("format") != "stance-residual-v1":
            raise ValueError("expected a stance-residual-v1 checkpoint")
        n = len(self.state["joint_names"])
        for field, size in (("mu", 3 * n), ("scale", 3 * n), ("bias", n), ("spread", n)):
            value = self.state[field]
            if value.shape != (size,) or not torch.isfinite(value).all():
                raise ValueError(f"invalid planner normalization {field}")
        if (self.state["scale"] <= 0).any() or (self.state["spread"] <= 0).any():
            raise ValueError("normalization scales must be positive")
        self.model = _network(n)
        self.model.load_state_dict(self.state["model"])
        self.model.eval()

    def validate(self, names, dt):
        s = self.state
        if list(names) != s["joint_names"] or not np.isclose(dt, s["dt"]):
            raise ValueError("joint order or control step differs from training")

    @torch.inference_mode()
    def residual(self, x, names, dt):
        self.validate(names, dt)
        s = self.state
        if x.ndim != 2 or x.shape[1] != len(s["mu"]) or not torch.isfinite(x).all():
            raise ValueError("expected finite angle, velocity and acceleration features")
        scaled = ((x - s["mu"]) / s["scale"]).clamp(-6, 6)
        correction = self.model(scaled) * s["spread"] + s["bias"]
        if not torch.isfinite(correction).all():
            raise ValueError("nonfinite learned correction")
        return correction

    def __call__(self, model, poses, feet, control_dt, voltage, delay_s, names):
        q = _angles(model, poses, names)
        x, base = features(q, control_dt, voltage, delay_s, names)
        goals = base + self.residual(x, names, control_dt)
        rotation = Rotation.from_quat(poses[:, [4, 5, 6, 3]])
        k = np.arange(len(poses))
        a, b = np.maximum(0, k - 1), np.minimum(len(k) - 1, k + 1)
        omega = (rotation[a].inv() * rotation[b]).as_rotvec() / ((b - a) * control_dt)[:, None]
        return goals.numpy(), omega


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("motions", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--out", type=Path)
    group.add_argument("--evaluate", type=Path)
    parser.add_argument("--steps", type=int, default=2500)
    args = parser.parse_args()
    torch.set_num_threads(1)
    x, y, names, dt = examples(args.trace, args.motions)
    if args.out:
        state = train(x, y, names, dt, steps=args.steps)
        state["trace_sha256"] = file_sha256(args.trace)
        with args.out.open("xb") as f:
            torch.save(state, f)
    planner = LearnedPlanner(args.out or args.evaluate)
    error = torch.rad2deg((planner.residual(x, names, dt) - y).abs())
    print(f"Open-loop MAE {error.mean():.3f}°, p99 {error.quantile(0.99):.3f}°")


if __name__ == "__main__":
    main()
