"""Run an exported get-up policy in plain MuJoCo: dropped face down and face up, does it stand?

Loads policy.onnx and policy.json from sim/isaaclab/export_policy.py (task
MarvinBotMini-GetUp-Flat) and drives each joint with the servo model, as sim/mujoco/check_policy.py
does for walking, at a fixed pack voltage (--voltage) and command delay (--delay-ms). Each trial
drops the robot from 15 cm on its front or its back, tilted and turned at random (--seed), with
its joints in the default pose, and runs the policy for --seconds. A trial gets up if the pelvis is
above 90% of its standing height and within 18 degrees of upright for the last second. Fails
unless --trials of each way get up at least 8 times in 10 (requirement R13), or if any joint
breaks robot.yaml's torque rule in a trial (above 60% of stall at the empty pack for longer than
its max_burst_s at a stretch or more than its max_share of the trial) or its RMS torque over the
trial exceeds its continuous rating. Prints, per trial, the time to stand and the worst joint.

Usage:
  python sim/mujoco/check_getup.py <dir with policy.onnx and policy.json> [--covers]
  MUJOCO_GL=egl python sim/mujoco/check_getup.py <dir> --render docs/media/getup.webp

Needs: pip install -e ".[sim]" onnxruntime
"""

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from sim.mujoco.check_policy import _ROBOT, PHYSICS_DT, SENSOR_NOISE, build  # noqa: E402
from sim.servo_model import joint_servos, servo_torque  # noqa: E402

STANCE_Z = _ROBOT["stance_pelvis_height"]
UP_Z = 0.9 * STANCE_Z  # m, the pelvis above the floor, as the training's "stood" test
UP_TILT = 0.95  # cos of the pelvis's tilt from upright (18 degrees)
TILT = 0.3  # rad, the start's random tilt about each axis, as in training
DROP = 0.15  # m, the pelvis's start height


def quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """wxyz from extrinsic x-y-z angles, as Isaac Lab's quat_from_euler_xyz."""
    q = np.zeros(4)
    mujoco.mju_euler2Quat(q, [roll, pitch, yaw], "XYZ")
    return q


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("policy_dir", type=Path)
    ap.add_argument("--trials", type=int, default=10, help="per way, face down and face up")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--covers", action="store_true", help="with the clip-on shells")
    ap.add_argument(
        "--voltage", type=float, default=_ROBOT["power"]["pack"]["v_nominal"], help="pack, V"
    )
    ap.add_argument("--delay-ms", type=float, default=10.0, help="servo command delay")
    ap.add_argument("--noise", type=float, default=0.5, help="fraction of the training noise")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--render", type=Path, help="save a clip of the first trial each way")
    args = ap.parse_args()

    meta = json.loads((args.policy_dir / "policy.json").read_text())
    session = ort.InferenceSession(str(args.policy_dir / "policy.onnx"))
    in_name = session.get_inputs()[0].name
    servos = joint_servos()
    model = build(servos, covers=args.covers)
    data = mujoco.MjData(model)
    rng = np.random.default_rng(args.seed)

    names = meta["joint_names"]
    qadr = np.array([model.jnt_qposadr[model.joint(n).id] for n in names])
    vadr = np.array([model.jnt_dofadr[model.joint(n).id] for n in names])
    aid = np.array([model.actuator(n).id for n in names])
    default = np.array(meta["default_joint_pos"])
    act_idx = np.array([names.index(n) for n in meta["action_joint_names"]])
    scale = meta["action_scale"]
    params = [servos[n][1] for n in names]
    rated = np.array([servos[n][2]["rated_torque"] for n in names])
    rule = _ROBOT["torque_rule"]
    v_rule = _ROBOT["power"]["pack"][rule["at"]]
    rule_peak = np.array(
        [
            servos[n][2]["stall_torque"]
            * v_rule
            / servos[n][2]["v_rated"]
            * rule["peak_share_of_stall"]
            for n in names
        ]
    )
    burst_steps = rule["moving"]["max_burst_s"] / PHYSICS_DT
    substeps = round(meta["control_dt"] / PHYSICS_DT)
    lag = max(0, round(args.delay_ms / 1000 / PHYSICS_DT))
    pelvis = model.body("pelvis").id

    renderer = None
    if args.render:
        from PIL import Image

        renderer = mujoco.Renderer(model, 540, 960)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = pelvis
        cam.distance, cam.azimuth, cam.elevation = 1.3, 135, -15
        frames = []

    print(f"policy: {args.policy_dir}, {args.voltage} V, {args.delay_ms:.0f} ms delay")
    failures, ups = [], {}
    for way, pitch in (("face down", np.pi / 2), ("face up", -np.pi / 2)):
        ups[way] = 0
        for trial in range(args.trials):
            mujoco.mj_resetData(model, data)
            data.qpos[:3] = [0.0, 0.0, DROP]
            data.qpos[3:7] = quat(
                rng.uniform(-TILT, TILT),
                pitch + rng.uniform(-TILT, TILT),
                rng.uniform(-np.pi, np.pi),
            )
            data.qpos[qadr] = default
            mujoco.mj_forward(model, data)
            pending = [default.copy()] * (lag + 1)
            last_action = np.zeros(len(act_idx))
            steps = round(args.seconds / meta["control_dt"])
            up_since, stood_at = None, None
            heat, n_heat = np.zeros(len(names)), 0
            above, run, run_max = np.zeros(len(names)), np.zeros(len(names)), np.zeros(len(names))
            for k in range(steps):
                rot = data.xmat[pelvis].reshape(3, 3)
                parts = {
                    "base_ang_vel": data.qvel[3:6],
                    "projected_gravity": rot.T @ np.array([0.0, 0.0, -1.0]),
                    "joint_pos": data.qpos[qadr] - default,
                    "joint_vel": data.qvel[vadr],
                    "actions": last_action,
                }
                for key, amp in SENSOR_NOISE.items():
                    parts[key] = parts[key] + args.noise * amp * rng.uniform(-1, 1, len(parts[key]))
                obs = np.concatenate(
                    [np.asarray(parts[o["name"]], dtype=np.float32) for o in meta["observations"]]
                )[None, :]
                last_action = session.run(None, {in_name: obs})[0][0]
                target = default.copy()
                target[act_idx] = default[act_idx] + scale * last_action
                for _ in range(substeps):
                    pending.append(target)
                    goal = pending.pop(0)
                    data.ctrl[aid] = [
                        servo_torque(p, g, qi, di, args.voltage)
                        for p, g, qi, di in zip(
                            params, goal, data.qpos[qadr], data.qvel[vadr], strict=True
                        )
                    ]
                    hot = np.abs(data.ctrl[aid]) > rule_peak
                    above += hot
                    run = np.where(hot, run + 1, 0)
                    run_max = np.maximum(run_max, run)
                    heat += np.square(data.ctrl[aid] / rated)
                    n_heat += 1
                    mujoco.mj_step(model, data)
                if renderer is not None and trial == 0:
                    renderer.update_scene(data, cam)
                    frames.append(Image.fromarray(renderer.render()))
                rot = data.xmat[pelvis].reshape(3, 3)
                up = data.qpos[2] > UP_Z and rot[2, 2] > UP_TILT
                if up and up_since is None:
                    up_since = k
                elif not up:
                    up_since = None
                if up and stood_at is None:
                    stood_at = k * meta["control_dt"]
            held = up_since is not None and (steps - up_since) * meta["control_dt"] >= 1.0
            ups[way] += held
            rms = np.sqrt(heat / n_heat)
            share = above / n_heat
            j = int(np.argmax(run_max))
            burst_ms = run_max[j] * PHYSICS_DT * 1000
            line = (
                f"{way:9s} {trial}: {'up' if held else 'down':4s} "
                f"{'' if stood_at is None else f'stood at {stood_at:.1f} s'}"
            )
            line += f"  longest over the rule: {names[j]} {burst_ms:.0f} ms"
            line += f", most of the time: {names[int(np.argmax(share))]} {share.max():.0%}"
            line += f", hottest: {names[int(np.argmax(rms))]} {rms.max():.0%} of rated"
            print(line)
            if run_max.max() > burst_steps:
                failures.append(f"{way} {trial}: {names[j]} over the torque rule {burst_ms:.0f} ms")
            if share.max() > rule["moving"]["max_share"]:
                k_ = int(np.argmax(share))
                failures.append(f"{way} {trial}: {names[k_]} over the rule {share.max():.0%}")
            if rms.max() > 1.0:
                failures.append(f"{way} {trial}: {names[int(np.argmax(rms))]} RMS above rated")
        if ups[way] < 0.8 * args.trials:
            failures.append(f"{way}: up {ups[way]} of {args.trials} (needs 8 in 10)")
    print(", ".join(f"{w}: up {n} of {args.trials}" for w, n in ups.items()))
    if renderer is not None:
        args.render.parent.mkdir(parents=True, exist_ok=True)
        step = max(1, round(1 / (meta["control_dt"] * 25)))  # 25 frames/s
        frames[0].save(
            args.render, save_all=True, append_images=frames[step::step], duration=40, loop=0
        )
        print(f"wrote {args.render}")
    if failures:
        print("FAIL:\n  " + "\n  ".join(failures))
        sys.exit(1)
    print("PASS")


if __name__ == "__main__":
    main()
