"""Grasp and lift a free block from a stand using the covered Mini's right pincer.

Run with the sim and cad extras. The object is placed before the first step. Only
servo commands can move the robot, and only contacts and gravity move the block.

    python -m sim.motion.pickup --suite --out outputs/pickup --scene

Use --holdout to combine perturbations, --holdout 1 for a fresh batch or
--stress for harder placements and negative controls. Misses return a
nonzero exit status. Check hard prints
separately with python -m cad.check_pickup outputs/pickup/*/poses.npz.
"""

import argparse
import json
from collections import deque
from dataclasses import asdict, dataclass
from itertools import product
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from cad.frame import finger_pad, to_link
from sim.motion.command_limits import CommandLimits
from sim.motion.deep_tracking import servo_plan
from sim.motion.inertial import Inertial, add_imu
from sim.motion.replay_telemetry import TorqueBursts
from sim.motion.setup_protomotions import URDF, joint_specs, mjcf
from sim.mujoco.model import ROBOT, Robot
from sim.mujoco.scene import Recorder, View
from sim.servo_model import joint_servos

DT = 0.001
CONTROL = 0.02
DURATION = 7.1
TOP = 0.364
CENTER = (0.178, -0.087)
SIZE = (0.016, 0.010, 0.044)
PADS = ("fixed_pad", "moving_pad")


@dataclass(frozen=True)
class Trial:
    voltage: float = 11.1
    delay_ms: int = 10
    mass_g: float = 12
    friction: float = 0.85
    dx_mm: float = 0
    dy_mm: float = 0
    yaw_deg: float = 0
    imu_noise: float = 0.5
    seed: int = 1

    def __post_init__(self):
        if not isinstance(self.seed, int) or self.seed < 0:
            raise ValueError("expected a nonnegative integer IMU seed")
        if not all(np.isfinite(list(asdict(self).values()))):
            raise ValueError("expected finite trial parameters")
        if (
            min(self.voltage, self.mass_g) <= 0
            or min(self.friction, self.delay_ms, self.imu_noise) < 0
        ):
            raise ValueError("invalid trial parameters")
        if not isinstance(self.delay_ms, int):
            raise ValueError("expected a whole number of milliseconds")


def configure(spec, trial):
    """Split the hand's solid collision box so a prop fits between the actual pads."""
    add_imu(spec)
    spec.compiler.fusestatic = False  # keep the fixed stand in the recorded scene
    spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10

    def box(body, name, center, size, mu=0.4, color=(0.09, 0.13, 0.15, 1), **kw):
        return body.add_geom(
            name=name,
            type=mj.mjtGeom.mjGEOM_BOX,
            size=np.asarray(size) / 2,
            pos=center,
            friction=[mu, 0.001, 0.0001],
            rgba=color,
            solref=[0.004, 1],
            solimp=[0.95, 0.99, 0.001, 0.5, 2],
            **kw,
        )

    fixed = spec.body("right_palm_link")
    moving = spec.body("right_jaw_link")
    palm = next(g for g in fixed.geoms if g.contype)
    palm.size[2], palm.pos[2] = 0.027, -0.027
    # The backs of the fingers are collision proxies. Mass and inertia remain
    # those of the covered URDF. Only the contact pads use the higher friction.
    box(fixed, "fixed_tip", [-0.004, 0, -0.067], [0.006, 0.015, 0.026], group=3)
    box(moving, "moving_tip", [0.004, 0, -0.033], [0.006, 0.015, 0.014], group=3)
    box(moving, "bridge", [0.009, 0, -0.0155], [0.016, 0.016, 0.009], group=3)
    for i, body in enumerate((fixed, moving)):
        link = "left_jaw_link" if i else "left_palm_link"
        bounds = np.array(to_link(finger_pad(bool(i)), link).bounding_box()).reshape(2, 3)
        center = bounds.mean(axis=0)
        center[1] *= -1  # right hand mirrors the left across the sagittal plane
        box(body, PADS[i], center / 1000, (bounds[1] - bounds[0]) / 1000, trial.friction, condim=4)

    x, y = CENTER
    base = spec.worldbody.add_body(name="plinth")
    box(base, "top", [x, y, TOP - 0.006], [0.063, 0.08, 0.012], color=[0.32, 0.33, 0.37, 1])
    box(
        base,
        "stand",
        [x, y, (TOP - 0.012) / 2],
        [0.03, 0.046, TOP - 0.012],
        color=[0.20, 0.22, 0.25, 1],
    )
    block = spec.worldbody.add_body(
        name="block",
        pos=[x + trial.dx_mm / 1000, y + trial.dy_mm / 1000, TOP + SIZE[2] / 2],
        quat=Rotation.from_euler("z", trial.yaw_deg, degrees=True).as_quat()[[3, 0, 1, 2]],
    )
    block.add_freejoint(name="free_block")
    # MuJoCo takes the larger sliding coefficient in each pair. Let the
    # opposing surface supply it, including when testing a slippery pad.
    box(
        block,
        "object",
        [0, 0, 0],
        SIZE,
        mu=0,
        color=[0.96, 0.39, 0.06, 1],
        mass=trial.mass_g / 1000,
    )


def _ramp(t, start, end):
    f = np.clip((t - start) / (end - start), 0, 1)
    return f**3 * (10 - 15 * f + 6 * f * f)


def plan(trial):
    """Plan with the unloaded robot, without looking at the prop or its displacement."""
    robot = Robot(covers=True, timestep=DT)
    poses = []
    for t in np.arange(0, DURATION, CONTROL):
        ready = _ramp(t, 0.4, 1.7)
        extend = _ramp(t, 1.7, 2.6)
        close = _ramp(t, 2.65, 3.25)
        # The encoder cap slows closure. Give the delayed servo time to
        # seat both pads at the far placements before the lift accelerates.
        lift = _ramp(t, 4.9, 6.0)
        # Shorten the reach without changing the horizontal forearm angle.
        # Keep the fixed pad clear on approach and bring it in as the moving
        # pad closes. Early contact can pivot a block corner past the pad.
        pose = dict(
            ROBOT["stance"],
            right_shoulder_pitch=(-12 + 31 * extend + 18 * lift) * ready,
            right_shoulder_roll=8 - 6.5 * extend - 1.5 * close,
            right_elbow=20 + (95 - 44 * extend) * ready,
            right_wrist_yaw=90 * ready,
            right_gripper=42 * ready - 24 * close,
            neck_pitch=10 * ready,
        )
        robot.set_pose(pose)
        robot.place_on_floor(0)
        poses.append(robot.data.qpos.copy())
    feet = [robot.model.body(s + "_foot_link").id for s in ("left", "right")]
    goals, _ = servo_plan(
        robot.model,
        np.array(poses),
        feet,
        CONTROL,
        trial.voltage,
        trial.delay_ms / 1000,
        robot.names,
    )
    return poses[0], goals


def run(trial, out=None, *, scene=False):
    start, goals = plan(trial)
    r = Robot(
        covers=True,
        timestep=DT,
        v_supply=trial.voltage,
        scene_setup=lambda spec: configure(spec, trial),
    )
    m, d = r.model, r.data
    d.qpos[: len(start)] = start
    mj.mj_forward(m, d)
    command = CommandLimits(r.names, np.c_[r.lo, r.hi], 0)
    imu = Inertial(start[3:7], DT, trial.imu_noise, trial.seed)
    queue = deque([d.qpos[r.qadr].copy()] * trial.delay_ms)
    jaw = r.names.index("right_gripper")
    ankles = [r.names.index(s + "_ankle_pitch") for s in ("left", "right")]
    pad_ids = [m.geom(n).id for n in PADS]
    obj = m.geom("object").id
    floor = m.geom("floor").id
    feet = [m.body(s + "_foot_link").id for s in ("left", "right")]
    servo = joint_servos()
    rule = ROBOT["torque_rule"]
    pack = ROBOT["power"]["pack"][rule["at"]]
    motors = [servo[n][2] for n in r.names]
    ticks = 2 * np.pi / np.array([p["encoder_steps"] for p in motors])
    rated = np.array([p["rated_torque"] for p in motors])
    bursts = TorqueBursts(
        [p["stall_torque"] * pack / p["v_rated"] * rule["peak_share_of_stall"] for p in motors], DT
    )
    loads = np.zeros(len(r.names))
    states = [d.qpos.copy()]
    forces = []
    contacts = set()
    supported = []
    force = np.empty(6)
    for i, goal in enumerate(goals):
        # The controller only sees the board estimate, gyro and encoder counts.
        measured = np.rint(d.qpos[r.qadr] / ticks) * ticks
        target = goal.copy()
        pitch = Rotation.from_quat(imu.q[[1, 2, 3, 0]]).as_rotvec()[1]
        target[ankles] -= 0.8 * pitch + 0.06 * imu.rate[1]
        # During the slow approach, limit squeeze to three encoder counts
        # (~0.26 degrees) past the measured jaw. No contact or force feedback.
        if i * CONTROL >= 2.95:
            target[jaw] = max(target[jaw], measured[jaw] - 3 * ticks[jaw])
        target = command(target, measured)
        for _ in range(round(CONTROL / DT)):
            queue.append(target)
            tau = r.step(queue.popleft())
            loads += (tau / rated) ** 2
            bursts.step(tau)
            pads = np.zeros(2)
            support = np.zeros(2)
            for j, contact in enumerate(d.contact):
                a, b = contact.geom
                mj.mj_contactForce(m, d, j, force)
                if obj in (a, b):
                    other = a if b == obj else b
                    if other in pad_ids:
                        pads[pad_ids.index(other)] += force[0]
                    elif m.geom(other).name != "top":
                        contacts.add("block against " + m.body(m.geom_bodyid[other]).name)
                elif floor in (a, b):
                    body = m.geom_bodyid[b if a == floor else a]
                    if body in feet:
                        support[feet.index(body)] += force[0]
                    else:
                        contacts.add("floor against " + m.body(body).name)
                else:
                    contacts.add(" / ".join(m.body(m.geom_bodyid[g]).name for g in (a, b)))
            supported.append(support)
            forces.append(pads)
            states.append(d.qpos.copy())
            imu.after_step(m, d)

    states = np.array(states)
    forces = np.array(forces)
    z = m.joint("free_block").qposadr[0] + 2
    lift = (states[1:, z] - states[0, z]) * 1000
    # Require the last second, with both pads actually carrying contact force.
    final = slice(-round(1 / DT), None)
    duration, share = bursts.summary()
    rms = np.sqrt(loads / len(lift))
    overshoot = np.maximum(states[:, r.qadr] - r.hi, r.lo - states[:, r.qadr])
    stats = dict(
        trial=asdict(trial),
        min_lift_mm=float(lift[final].min()),
        min_pad_force_n=float(forces[final].min()),
        max_pad_force_n=float(forces.max()),
        min_foot_force_n=float(np.min(supported[round(0.05 / DT) :])),
        joint_over_deg=float(np.rad2deg(overshoot.max()).clip(min=0)),
        max_rms_rated=float(rms.max()),
        longest_burst_s=float(duration.max()),
        above_limit_fraction=float(share.max()),
        unexpected_contacts=sorted(contacts),
    )
    stats["passed"] = bool(
        stats["min_lift_mm"] >= 50
        and stats["min_pad_force_n"] > 0.05
        and stats["min_foot_force_n"] > 0.5
        and not contacts
        and stats["joint_over_deg"] <= 0.01
        and rms.max() <= 1
        and duration.max() <= rule["moving"]["max_burst_s"]
        and share.max() <= rule["moving"]["max_share"]
    )
    if out:
        out.mkdir(exist_ok=True, parents=True)
        _, order = mjcf(joint_specs(), URDF)
        addr = [m.joint(n).qposadr[0] for n in order]
        np.savez_compressed(
            out / "poses.npz",
            joint_angles=states[:, addr],
            base_frame_pos=states[:, :3],
            base_frame_wxyz=states[:, 3:7],
            fps=1 / DT,
            block_pose=states[:, z - 2 : z + 5],
            pad_force_n=forces,
            foot_force_n=supported,
        )
        (out / "result.json").write_text(json.dumps(stats, indent=2, allow_nan=False) + "\n")
        if scene:
            visual = Robot(
                covers=True, visual=True, scene_setup=lambda spec: configure(spec, trial)
            )
            rec = Recorder(
                visual.model,
                20,
                View(azimuth=132, elevation=-8, distance=1.54, aim_z=0.31),
                two_colour=True,
            )
            for k in range(0, len(states) - 1, round(1 / (DT * 20))):
                visual.data.qpos[:] = states[k]
                mj.mj_forward(visual.model, visual.data)
                rec.add(visual.data)
            rec.save(out / "pickup.npz")
            rec.view = View(
                azimuth=173, elevation=-15, distance=0.39, aim_z=0.414, aim_xy=(0.181, -0.087)
            )
            rec.save(out / "grasp.npz")
    return stats


def suite():
    """Resolve the placement grid at 1 mm and vary other factors in isolation."""
    trials = dict(
        nominal=Trial(),
        low=Trial(10.5, 20),
        high=Trial(12.6, 5),
        less_friction=Trial(friction=0.5),
        left=Trial(dy_mm=1),
        right=Trial(dy_mm=-1),
        near=Trial(dx_mm=-1),
        far=Trial(dx_mm=1),
        clockwise=Trial(yaw_deg=-5),
        anticlockwise=Trial(yaw_deg=5),
        lighter=Trial(mass_g=8),
        heavier=Trial(mass_g=16),
        imu2=Trial(imu_noise=1, seed=2),
        imu3=Trial(imu_noise=1, seed=3),
    )
    for x, y in product(range(-2, 3), repeat=2):
        if abs(x) + abs(y) > 1:  # center and original four axis cases named above
            trials[f"x{x:+d}_y{y:+d}"] = Trial(dx_mm=x, dy_mm=y)
    return trials


def stress_trials():
    """Compound errors, probe beyond the normal grid and include known misses."""
    trials = {}
    for x, y in product((-2, 2), repeat=2):
        for name, voltage, delay, seed in (("low", 10.5, 20, 2), ("high", 12.6, 5, 3)):
            trials[f"{name}_x{x:+d}_y{y:+d}"] = Trial(
                voltage, delay, friction=0.5, dx_mm=x, dy_mm=y, seed=seed
            )
    for x, y in product((-3, 0, 3), repeat=2):
        if x or y:
            trials[f"x{x:+d}_y{y:+d}"] = Trial(dx_mm=x, dy_mm=y)
    trials.update(miss=Trial(dy_mm=33), slippery=Trial(friction=0))
    return trials


def holdout_trials(batch=0):
    """Draw 60 repeatable variations with disjoint IMU seeds for each batch."""
    if not isinstance(batch, int) or batch < 0:
        raise ValueError("expected a nonnegative holdout batch number")
    rng = np.random.default_rng(20261215 + batch)
    trials = {}
    for i in range(60):
        index = 60 * batch + i
        trials[f"trial{index:02d}"] = Trial(
            voltage=rng.uniform(10.5, 12.6),
            delay_ms=int(rng.integers(5, 21)),
            mass_g=rng.uniform(8, 16),
            friction=rng.uniform(0.5, 0.85),
            dx_mm=rng.uniform(-2, 2),
            dy_mm=rng.uniform(-2, 2),
            yaw_deg=rng.uniform(-5, 5),
            imu_noise=rng.uniform(0.5, 1),
            seed=100 + index,
        )
    return trials


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path)
    cases = ap.add_mutually_exclusive_group()
    cases.add_argument("--suite", action="store_true", help="run the standard grid and variations")
    cases.add_argument("--stress", action="store_true", help="probe limits, failures expected")
    cases.add_argument(
        "--holdout",
        nargs="?",
        type=int,
        const=0,
        metavar="BATCH",
        help="run 60 seeded mixed cases (default batch 0)",
    )
    ap.add_argument("--scene", action="store_true")
    args = ap.parse_args()
    if args.holdout is not None and args.holdout < 0:
        ap.error("holdout batch must be nonnegative")
    if args.scene and (not args.out or args.stress or args.holdout is not None):
        ap.error("--scene requires --out and a nominal trial")
    trials = {"nominal": Trial()}
    if args.suite:
        trials = suite()
    elif args.stress:
        trials = stress_trials()
    elif args.holdout is not None:
        trials = holdout_trials(args.holdout)
    ok = True
    for name, trial in trials.items():
        result = run(
            trial, args.out / name if args.out else None, scene=args.scene and name == "nominal"
        )
        print(name, json.dumps(result, allow_nan=False), flush=True)
        ok &= result["passed"]
    return int(not ok)


if __name__ == "__main__":
    raise SystemExit(main())
