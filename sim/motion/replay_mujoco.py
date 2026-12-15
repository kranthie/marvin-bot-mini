"""Replay an exported motion tracker in plain MuJoCo, clip by clip: the tracker's sim-to-sim check.

The tracker is trained in Newton (ProtoMotions). This runs the same policy, exported to ONNX by
ProtoMotions' deployment/export_bm_tracker_onnx.py, in MuJoCo on the model setup_protomotions.py
writes (the same links, collision boxes and arm collisions), with each joint driven by the servo
model (sim/servo_model.py, as the walking policies' MuJoCo check drives it) at a fixed pack
voltage (--voltage) and command delay (--delay-ms): the servo's firmware loop and its back-EMF,
which Newton's built-in PD only approximates. Adapted from Marvin Bot's replay. The
observations are built as ProtoMotions' deployment/test_tracker_mujoco.py builds them (its
deployment helpers are imported from the checkout), plus the torso's position in the world,
which this tracker reads (EXPERIMENT_ALL in setup_protomotions.py). The default uses ground
truth. With --odometry feet the policy gets a flat-ground estimate from the simulated pelvis
orientation and joint encoders. Ground-truth translation scores the estimate. Sensor noise
(--noise, a fraction of the walking check's level) goes on the joint angles and speeds and
the pelvis rate.

With --record-drives, the rollout includes a drive_trace in joint order. Each row describes
the command and physics interval that led to that recorded pose. It includes the issued joint
goal (after optional mirroring and reference grip), the mean and final goal after bus delay,
the maximum absolute torque and the fraction of physics steps at the PWM limit. These
interval fields are NaN at the starting pose. reference_rad is the player's joint reference
at the pose timestamp. dps is the measured joint angle at the same timestamp.

With --command-margin-deg, the guard clips the policy request to joint ranges, then
enforces the shoulder-roll floor plus the selected margin through the pitch sweep.
Drive traces retain requested_rad before limiting and issued_rad after limiting.
The previous action and delayed bus both use the issued command.

With --covers --assist, protect hand clearance on all clips and switch to a planned
stance controller for deep two-footed crouches. The learned policy is still logged
for comparison. Also check the entire pelvis trajectory, depth and hold for those
crouches. Send --physics-poses output to cad.check_rollout_clearance for an
independent check of the printed parts through the actual delayed motion.

Each clip starts on its reference's first frame and plays to its end. The rollout is written in
ProtoMotions' motion-library format, so sim/motion/check_tracking.py scores it as it scores a
Newton rollout, and sim/motion/render_tracking.py draws it. Per clip this prints whether the
robot fell (its pelvis 10 cm below the reference's; staying high in a squat is not a fall), the
body furthest from its reference (relative to the pelvis, each in its own heading), each joint's
peak torque against its servo's stall at that voltage, and the hottest joint's RMS torque
against its rated torque. It fails (exit status 1) if any clip falls or a body strays more than
20 cm, the distance at which the training evaluation fails a clip (setup_protomotions.py): a
robot that stands through a clip with its arms down has not tracked it.

Usage (in the ProtoMotions environment, from its checkout, with onnx and onnxruntime):
  python deployment/export_bm_tracker_onnx.py --checkpoint results/<run>/last.ckpt --output <dir>
  python sim/motion/replay_mujoco.py <dir>/unified_pipeline.onnx <motions.pt> <out.pt> [--covers]
  python sim/motion/check_tracking.py <out.pt> <motions.pt>
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort
import torch
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "mujoco"))
sys.path.insert(0, str(Path.cwd()))  # the ProtoMotions checkout, for deployment/
sys.path.insert(0, str(HERE.parents[1]))
from check_policy import PHYSICS_DT, SENSOR_NOISE  # noqa: E402
from deployment.motion_utils import MotionPlayer  # noqa: E402
from deployment.state_utils import quat_rotate_np  # noqa: E402
from deployment.tracker_inputs import (  # noqa: E402
    align_future_motion_refs,
    build_tracker_onnx_inputs,
    get_tracker_input_requirements,
    init_tracker_alignment,
)
from mirror_skills import JointMirror, SagittalPlane, mirror_policy_inputs  # noqa: E402
from setup_protomotions import NAME, URDF, V_NOMINAL, joint_specs, mjcf  # noqa: E402

from sim.motion.command_limits import CommandLimits  # noqa: E402
from sim.motion.foot_odometry import FootOdometry  # noqa: E402
from sim.motion.frame_diagnostics import follows_depth, pelvis_depth  # noqa: E402
from sim.motion.hand_clearance import HandClearance  # noqa: E402
from sim.motion.replay_telemetry import DriveTrace, TorqueBursts, file_sha256  # noqa: E402
from sim.mujoco.model import ROBOT  # noqa: E402
from sim.servo_model import joint_servos, servo_torque  # noqa: E402

FELL = 0.10  # m below the reference's pelvis height: fallen (ProtoMotions' 0.25 m, scaled)
OFF = 0.20  # m, a body from its reference relative to the pelvis: not tracked (as in training)


def build(covers: bool = False) -> mujoco.MjModel:
    """The training MJCF with a floor, at the walking check's physics step."""
    xml, _ = mjcf(joint_specs(), URDF.with_name(f"{NAME}_covers.urdf") if covers else URDF)
    spec = mujoco.MjSpec.from_string(xml)
    for act in spec.actuators:  # the servo model sets the torque; its stall is the only cap
        act.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE
    for j in spec.joints:  # nor the joint's force range: braking, a servo gives more than stall
        j.actfrclimited = mujoco.mjtLimited.mjLIMITED_FALSE
    spec.option.timestep = PHYSICS_DT
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.worldbody.add_geom(
        name="floor",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[50, 50, 0.05],
        friction=[1, 0.005, 1e-4],
    )
    return spec.compile()


def xyzw(q: np.ndarray) -> np.ndarray:
    return np.asarray(q)[..., [1, 2, 3, 0]]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("onnx")
    ap.add_argument("motions")
    ap.add_argument("out")
    ap.add_argument("--noise", type=float, default=0.5, help="fraction of the walking check's")
    ap.add_argument("--odometry", choices=("truth", "feet"), default="truth")
    ap.add_argument(
        "--record-drives",
        action="store_true",
        help="include per-frame servo measurements in the rollout",
    )
    ap.add_argument(
        "--mirror-policy",
        action="store_true",
        help="track opposite-hand references using a reflected v8b policy",
    )
    ap.add_argument(
        "--reference-grip",
        action="store_true",
        help="command both grippers from the clip's aperture schedule",
    )
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--clips", nargs="*", help="clip indices (default: all)")
    ap.add_argument("--voltage", type=float, default=V_NOMINAL, help="pack voltage, V")
    ap.add_argument("--delay-ms", type=float, default=10.0, help="servo command delay")
    ap.add_argument(
        "--covers", action="store_true", help="the shells' mass, as setup_protomotions.py --covers"
    )
    ap.add_argument(
        "--command-margin-deg",
        type=float,
        metavar="DEGREES",
        help="bound joint commands and add this margin to the coupled shoulder-roll floor",
    )
    ap.add_argument(
        "--max-rms-rated",
        type=float,
        metavar="RATIO",
        help="fail above this joint RMS / rated torque",
    )
    ap.add_argument(
        "--hand-clearance-mm",
        type=float,
        help="steer arm commands away from the covered hip meshes",
    )
    ap.add_argument(
        "--physics-poses",
        type=Path,
        help="new directory for one CAD joint trajectory per clip at the physics rate",
    )
    ap.add_argument(
        "--assist",
        action="store_true",
        help="follow deep planted motions with stance control and protect hand clearance",
    )
    args = ap.parse_args()
    if args.assist:
        if args.hand_clearance_mm is None:
            args.hand_clearance_mm = 12.0
        if args.max_rms_rated is None:
            args.max_rms_rated = 1.0
        from sim.motion.deep_tracking import DeepTracking
    if (
        args.delay_ms < 0
        or not np.isfinite(args.delay_ms)
        or not np.isfinite(args.voltage)
        or args.voltage <= 0
    ):
        ap.error("expected a finite nonnegative delay and positive voltage")
    if args.hand_clearance_mm is not None:
        if not args.covers:
            ap.error("--hand-clearance-mm requires --covers and the CAD meshes")
        if args.command_margin_deg is None:
            args.command_margin_deg = 0.0
    if args.max_rms_rated is not None and (
        not np.isfinite(args.max_rms_rated) or args.max_rms_rated <= 0
    ):
        ap.error("--max-rms-rated must be positive and finite")

    meta = yaml.safe_load(Path(args.onnx).with_suffix(".yaml").read_text())
    names, bodies = meta["robot"]["joint_names"], meta["robot"]["body_names"]
    anchor = meta["robot"]["anchor_body_index"]
    control_dt = meta["timing"]["control_dt"]
    future = meta["motion"]["future_step_indices"]
    to_key = meta["_runtime"]["onnx_name_to_in_key"]
    needs = get_tracker_input_requirements(to_key)
    options = ort.SessionOptions()
    if args.assist:
        # One observation per step. Avoid waking a whole CPU pool for each frame.
        options.intra_op_num_threads = 1
    session = ort.InferenceSession(
        args.onnx, sess_options=options, providers=["CPUExecutionProvider"]
    )
    in_names = [i.name for i in session.get_inputs()]
    out_names = [o.name for o in session.get_outputs()]

    model = build(args.covers)
    bounds = np.array([model.jnt_range[model.joint(n).id] for n in names])
    guard = None
    if args.command_margin_deg is not None:
        guard = CommandLimits(names, bounds, args.command_margin_deg)
    data = mujoco.MjData(model)
    substeps = round(control_dt / model.opt.timestep)
    specs = joint_specs()
    servos = joint_servos()
    params = [servos[n][1] for n in names]
    effort = np.array(
        [servos[n][2]["stall_torque"] * args.voltage / servos[n][2]["v_rated"] for n in names]
    )
    rated = np.array([specs[n]["rated"] for n in names])
    rule = ROBOT["torque_rule"]
    rule_voltage = ROBOT["power"]["pack"][rule["at"]]
    threshold = effort * (rule_voltage / args.voltage) * rule["peak_share_of_stall"]
    lag = max(0, round(args.delay_ms / 1000 / model.opt.timestep))
    avoid = None
    if args.hand_clearance_mm is not None:
        avoid = HandClearance(names, args.hand_clearance_mm, lag * model.opt.timestep)
    if args.physics_poses:
        args.physics_poses.mkdir(parents=True, exist_ok=False)
        _, order = mjcf(specs, URDF)
        cad_adr = [model.joint(n).qposadr[0] for n in order]
    qadr = np.array([model.jnt_qposadr[model.joint(n).id] for n in names])
    vadr = np.array([model.jnt_dofadr[model.joint(n).id] for n in names])
    aid = np.array([model.actuator(n).id for n in names])
    bid = np.array([model.body(b).id for b in bodies])
    joint_map = (
        JointMirror(names, np.array([model.joint(n).axis for n in names]))
        if args.mirror_policy
        else None
    )
    grippers = (
        [names.index(f"{side}_gripper") for side in ("left", "right")]
        if args.reference_grip
        else []
    )
    torso = bid[anchor]
    rng = np.random.default_rng(args.seed)

    ref = torch.load(args.motions, weights_only=False, map_location="cpu")
    clips = [int(c) for c in args.clips] if args.clips else range(len(ref["motion_files"]))
    gts, grs, dps, starts, lengths, files, falls, strays = [], [], [], [], [], [], [], []
    traces, overloads, rms_loads, controllers = [], [], [], []
    depth_failures = []
    burst_stats, burst_failures = [], []
    print(
        f"{'clip':16} {'fell':>5} {'furthest body':>24} {'peak torque':>22} "
        f"{'hottest (RMS / rated)':>28}"
    )

    def local(p, xyzw_root):
        """Body positions relative to the pelvis, in its heading's frame."""
        x, y, z, w = xyzw_root
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        c, s_ = np.cos(yaw), np.sin(yaw)
        d = p - p[0]
        return np.stack([c * d[:, 0] + s_ * d[:, 1], -s_ * d[:, 0] + c * d[:, 1], d[:, 2]], 1)

    for ci in clips:
        player = MotionPlayer(args.motions, motion_index=ci, control_dt=control_dt)
        deep = None
        if args.assist:
            deep = DeepTracking(
                model,
                names,
                player,
                control_dt,
                args.voltage,
                lag * model.opt.timestep,
                bodies=bodies,
            )
        controlled = deep is not None and deep.active
        controllers.append("deep_stance" if controlled else "guarded_policy" if avoid else "policy")
        trace = DriveTrace(player.total_frames, params, substeps) if args.record_drives else None
        bursts = TorqueBursts(threshold, model.opt.timestep) if args.assist else None
        if trace is not None and guard is not None:
            if args.assist:
                trace.fields["policy_rad"] = np.full_like(trace.fields["issued_rad"], np.nan)
            trace.fields["requested_rad"] = np.full_like(trace.fields["issued_rad"], np.nan)
        f0 = player.get_state_at_frame(0)
        mujoco.mj_resetData(model, data)
        data.qpos[:3] = f0["body_pos"][0]
        data.qpos[3:7] = f0["body_rot"][0][[3, 0, 1, 2]]
        data.qpos[qadr] = f0["dof_pos"]
        mujoco.mj_forward(model, data)
        odom = FootOdometry(model, qadr, torso) if args.odometry == "feet" else None
        if odom:
            anchor_pos, anchor_quat = odom.update(data.qpos[3:7], data.qpos[qadr])
            origin_delta = anchor_pos - data.xpos[torso]
            max_xy_error = 0.0
        else:
            anchor_pos, anchor_quat = data.xpos[torso], data.xquat[torso]
        align = init_tracker_alignment(
            robot_anchor_pos=anchor_pos,
            robot_anchor_rot=xyzw(anchor_quat),
            motion_anchor_pos=f0["body_pos"][anchor],
            motion_anchor_rot=f0["body_rot"][anchor],
        )
        if joint_map:
            plane = SagittalPlane(anchor_pos, xyzw(data.qpos[3:7]))
        prev = None
        pending = [data.qpos[qadr].copy()] * lag  # servo targets in flight on the bus
        peak, heat, fell = np.zeros(len(names)), np.zeros(len(names)), None
        off = np.zeros(len(bid))  # each body's largest distance from its reference
        pos, rot, q, heights = [], [], [], []
        if args.physics_poses:
            poses = [data.qpos.copy()]
        for k in range(player.total_frames):
            # mj_step integrates qpos after updating xpos. Refresh both at time k * control_dt.
            mujoco.mj_kinematics(model, data)
            now = player.get_state_at_frame(k)
            heights.append(now["body_pos"][0][2])
            if trace is not None:
                trace.fields["reference_rad"][k] = now["dof_pos"]
            pos.append(data.xpos[bid].copy())
            rot.append(xyzw(data.xquat[bid]))
            q.append(data.qpos[qadr].copy())
            if fell is None and now["body_pos"][0][2] - data.qpos[2] > FELL:
                fell = k * control_dt
            gap = local(pos[-1], rot[-1][0]) - local(
                np.asarray(now["body_pos"]), np.asarray(now["body_rot"])[0]
            )
            off = np.maximum(off, np.linalg.norm(gap, axis=1))
            noise = args.noise
            nj = len(names)
            dof_pos = data.qpos[qadr] + noise * SENSOR_NOISE["joint_pos"] * rng.uniform(-1, 1, nj)
            dof_vel = data.qvel[vadr] + noise * SENSOR_NOISE["joint_vel"] * rng.uniform(-1, 1, nj)
            ang = data.qvel[3:6] + noise * SENSOR_NOISE["base_ang_vel"] * rng.uniform(-1, 1, 3)
            if odom:
                anchor_pos, anchor_quat = odom.update(data.qpos[3:7], dof_pos)
                xy_error = np.linalg.norm((anchor_pos - data.xpos[torso] - origin_delta)[:2])
                max_xy_error = max(max_xy_error, xy_error)
            else:
                anchor_pos, anchor_quat = data.xpos[torso], data.xquat[torso]
            if k == player.total_frames - 1:
                break
            refs = align_future_motion_refs(player.get_future_references(k, future), align)
            cur = now["body_pos"][anchor] - align.motion_anchor_start_pos
            ref_anchor = align.robot_anchor_start_pos + quat_rotate_np(align.heading_offset, cur)
            inputs = build_tracker_onnx_inputs(
                onnx_input_names=[n for n in in_names if to_key[n] != "current.anchor_pos"],
                onnx_name_to_key=to_key,
                dof_pos=dof_pos.astype(np.float32),
                dof_vel=dof_vel.astype(np.float32),
                anchor_rot=xyzw(anchor_quat).astype(np.float32),
                root_local_ang_vel=ang.astype(np.float32),
                future_refs=refs,
                anchor_body_index=anchor,
                num_dofs=len(names),
                prev_actions=prev,
                ref_anchor_pos=ref_anchor.astype(np.float32) if needs.ref_anchor_pos else None,
            )
            for n in in_names:
                if to_key[n] == "current.anchor_pos":
                    inputs[n] = anchor_pos[None].astype(np.float32)
            if joint_map:
                inputs = mirror_policy_inputs(inputs, to_key, joint_map, plane)
            target = session.run(out_names, inputs)[1][0]
            if joint_map:
                target = joint_map(target)
            if args.assist and trace is not None:
                trace.fields["policy_rad"][k + 1] = target
            if controlled:
                target = deep.command(k, target, data.qpos[3:7], ang)
            if grippers:
                target[grippers] = now["dof_pos"][grippers]
            if guard is not None:
                if trace is not None:
                    trace.fields["requested_rad"][k + 1] = target
                target = guard(target, dof_pos if args.assist else data.qpos[qadr])
                if avoid is not None:
                    target = guard(avoid(target, dof_pos, dof_vel), dof_pos)
            prev = target.copy()
            if trace is not None:
                trace.fields["issued_rad"][k + 1] = target
            for _ in range(substeps):
                pending.append(target)
                goal = pending.pop(0)
                qq, qd = data.qpos[qadr], data.qvel[vadr]
                data.ctrl[aid] = [
                    servo_torque(p, g, qi, di, args.voltage)
                    for p, g, qi, di in zip(params, goal, qq, qd, strict=True)
                ]
                peak = np.maximum(peak, np.abs(data.ctrl[aid]) / effort)
                heat += np.square(data.ctrl[aid] / rated) / substeps
                if bursts is not None:
                    bursts.step(data.ctrl[aid])
                if trace is not None:
                    trace.step(k + 1, goal, qq, data.ctrl[aid])
                mujoco.mj_step(model, data)
                if args.physics_poses:
                    poses.append(data.qpos.copy())
        heat = np.sqrt(heat / max(player.total_frames - 1, 1))
        hot, top = int(np.argmax(heat)), int(np.argmax(peak))
        label = Path(ref["motion_files"][ci]).name.split("__")[0]
        label = label.removeprefix("soma_").removeprefix("proto_").split("_keypoints")[0]
        if args.physics_poses:
            poses = np.asarray(poses)
            np.savez(
                args.physics_poses / f"{ci:03d}-{label}.npz",
                joint_angles=poses[:, cad_adr],
                base_frame_pos=poses[:, :3],
                base_frame_wxyz=poses[:, 3:7],
                fps=1 / model.opt.timestep,
            )
        far = int(np.argmax(off))
        print(
            f"{label:16} {f'{fell:.1f}s' if fell is not None else 'no':>5} "
            f"{bodies[far].removesuffix('_link'):>18} {100 * off[far]:3.0f}cm "
            f"{names[top]:>16} {peak[top]:4.0%} {names[hot]:>20} {heat[hot]:5.0%}",
            flush=True,
        )
        if odom:
            print(
                f"  odometry XY error: max {100 * max_xy_error:.1f} cm, end {100 * xy_error:.1f} cm"
            )
        if controlled:
            depth = pelvis_depth(
                np.asarray(pos)[:, 0, 2] * 100, np.asarray(heights) * 100, control_dt
            )
            print(
                f"  deep stance: {depth['actual_min_cm']:.2f} cm vs "
                f"{depth['reference_min_cm']:.2f} cm, peak error {depth['peak_error_cm']:.2f} cm, "
                f"hold {depth['simultaneous_hold_s']:.2f}/{depth['reference_hold_s']:.2f} s"
            )
            if not follows_depth(depth):
                depth_failures.append(label)
        if bursts is not None:
            duration, fraction = bursts.summary()
            burst_stats.append((duration, fraction))
            if (
                duration.max() > rule["moving"]["max_burst_s"]
                or fraction.max() > rule["moving"]["max_share"]
            ):
                burst_failures.append(label)
            if controlled or label in burst_failures:
                print(
                    f"  longest burst {1000 * duration.max():.0f} ms "
                    f"({names[duration.argmax()]}), largest share {fraction.max():.2%} "
                    f"({names[fraction.argmax()]})"
                )
        rms_loads.append(heat)
        if args.max_rms_rated is not None and heat[hot] > args.max_rms_rated:
            overloads.append(f"{label} {names[hot]} {heat[hot]:.0%}")
        if fell is not None:
            falls.append(label)
        elif off[far] > OFF:
            strays.append(label)
        starts.append(sum(lengths))
        lengths.append(len(pos))
        files.append(ref["motion_files"][ci])
        gts.append(np.array(pos))
        grs.append(np.array(rot))
        dps.append(np.array(q))
        if trace is not None:
            traces.append(trace.fields)
    rollout = {
        "gts": torch.tensor(np.concatenate(gts), dtype=torch.float32),
        "grs": torch.tensor(np.concatenate(grs), dtype=torch.float32),
        "dps": torch.tensor(np.concatenate(dps), dtype=torch.float32),
        "length_starts": torch.tensor(starts),
        "motion_num_frames": torch.tensor(lengths),
        "motion_dt": torch.full((len(lengths),), control_dt),
        "motion_files": files,
        "reference_sampling": "motion_player",
        # Keep the player's original precision when rounding half-step clip lengths.
        "control_dt": control_dt,
        "command_margin_deg": args.command_margin_deg,
        "hand_clearance_mm": args.hand_clearance_mm,
        "clip_controllers": controllers,
        "rms_over_rated": torch.tensor(np.asarray(rms_loads), dtype=torch.float32),
    }
    if burst_stats:
        rollout["longest_burst_s"], rollout["above_limit_fraction"] = (
            torch.tensor(np.asarray(values), dtype=torch.float32)
            for values in zip(*burst_stats, strict=True)
        )
    if traces:
        rollout["drive_trace"] = {
            key: torch.from_numpy(np.concatenate([t[key] for t in traces]).astype(np.float32))
            for key in traces[0]
        }
        rollout["drive_trace"].update(
            joint_names=names,
            body_names=bodies,
            reference_sha256=file_sha256(args.motions),
            joint_limits_rad=torch.tensor(bounds, dtype=torch.float32),
            physics_dt=model.opt.timestep,
            delay_s=lag * model.opt.timestep,
            voltage=args.voltage,
            noise=args.noise,
            seed=args.seed,
            odometry=args.odometry,
            covers=args.covers,
            mirror_policy=args.mirror_policy,
            reference_grip=args.reference_grip,
            assist=args.assist,
            hand_clearance_mm=args.hand_clearance_mm,
        )
    torch.save(rollout, args.out)
    print(f"wrote {args.out}")
    if overloads:
        print(f"RMS above {args.max_rms_rated:.0%} of rated: {', '.join(overloads)}")
    if falls or strays or overloads or depth_failures or burst_failures:
        sys.exit(
            f"FAIL of {len(lengths)} clips: fell in {len(falls)} ({', '.join(falls) or '-'}); a "
            f"body over {100 * OFF:.0f} cm off in {len(strays)} ({', '.join(strays) or '-'}), "
            f"RMS failures in {len(overloads)}, "
            f"depth failures: {', '.join(depth_failures) or '-'}, "
            f"torque burst failures: {', '.join(burst_failures) or '-'}"
        )
    print(f"PASS: all {len(lengths)} clips upright and within {100 * OFF:.0f} cm")


if __name__ == "__main__":
    main()
