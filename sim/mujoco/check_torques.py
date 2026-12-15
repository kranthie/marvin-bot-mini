"""Torque check in MuJoCo against robot.yaml's servo torque rule: the phase 1 order gate.

The robot is held by its simulated servos (sim/servo_model.py) on a pack at its empty voltage,
through cases that load the joints hardest short of walking:

- stand: robot.yaml's stance, held for 3 s;
- squat: from the stance down to a deep squat (knee 120°) and back up over 8 s, the hips
  chosen at each depth to keep the centre of mass over the feet;
- deep-squat: the same motion to 130° knee flexion, checking measured depth, joint
  travel and self-contact through the whole movement;
- push-up: lying face down on the hands and toes, elbows bent 55°, as when getting up from the
  front (at 60° the elbows' RMS goes past rated with the shells on, so a get-up keeps them
  straighter);
- sit-up: leaning back on straight arms with both heels down, as when getting up from the back
  (base pitched back 50°; at 55° and past it the shoulders' and elbows' RMS goes past rated
  with the shells on, so a get-up from the back must not lean that far onto its hands);
- crouch-rise: from a feet-supported crouch (knee 130°) up to the stance over 3 s.

Each case reports per joint the peak and RMS torque, against the rule's peak limit (60% of
stall at the empty voltage) and the servo's rated torque. These are quasi-static holds and slow
moves without a balance controller; the dynamic peaks of a trained get-up policy are checked
again when it exists. Each hold must load its intended supports. Stand, squat and crouch-rise
must finish standing.

Usage:
  python sim/mujoco/check_torques.py
  python sim/mujoco/check_torques.py --case squat --verbose
  python sim/mujoco/check_torques.py --covers   # with the add-on shells

Needs: pip install -e ".[sim]" and the URDF (python tools/build_urdf.py).
"""

import argparse
import math
import sys
from functools import partial
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from sim.mujoco.model import ROBOT, Robot  # noqa: E402
from sim.servo_model import joint_servos  # noqa: E402

RULE = ROBOT["torque_rule"]
V_EMPTY = ROBOT["power"]["pack"][RULE["at"]]
STANCE = ROBOT["stance"]
FEET = {"left_foot_link", "right_foot_link"}
HANDS_AND_FEET = FEET | {"left_palm_link", "right_palm_link"}


def foot_flat_quat(r: Robot) -> np.ndarray:
    """The base orientation that puts the left foot flat on the floor, for the current joints."""
    mujoco.mj_kinematics(r.model, r.data)
    foot = r.data.xquat[r.model.body("left_foot_link").id].copy()
    base = r.data.qpos[3:7].copy()
    inv = np.zeros(4)
    mujoco.mju_negQuat(inv, foot)
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, inv, base)
    return q


def balanced_squat(r: Robot, knee: float) -> dict:
    """A squat pose at this knee angle (deg) with the feet flat and the centre of mass over the
    middle of the feet. The trunk stays upright (ankle = knee - hip) while the ankle's range
    allows; deeper, the ankle stays at its range (less 3°) and the trunk leans forward. The hip
    pitch is scanned in 0.5° steps for the centre of mass crossing the middle of the foot."""
    ankle_max = next(j["range"][1] for j in ROBOT["joints"] if j["name"].endswith("ankle_pitch"))
    ankle_max -= 3

    def com_offset(hip, ankle):
        pose = {**STANCE, "knee": knee, "hip_pitch": hip, "ankle_pitch": ankle}
        r.set_pose(pose)
        r.data.qpos[3:7] = foot_flat_quat(r)
        mujoco.mj_forward(r.model, r.data)
        foot = r.data.geom_xpos[foot_geom(r)]
        return r.com()[0] - foot[0], pose

    for upright in (True, False):
        best = None
        for hip in np.arange(0.0, 115.5, 0.5):
            ankle = knee - hip if upright else ankle_max
            if upright and not -ankle_max <= ankle <= ankle_max:
                continue
            f, pose = com_offset(hip, ankle)
            if best is None or abs(f) < best[0]:
                best = (abs(f), pose)
        if best[0] < 0.004:
            return best[1]
    raise ValueError(f"no balanced squat at knee {knee}°")


def foot_geom(r: Robot) -> int:
    body = r.model.body("left_foot_link").id
    return next(
        g
        for g in range(r.model.ngeom)
        if r.model.geom_bodyid[g] == body and r.model.geom_contype[g]
    )


def floor_loads(r: Robot) -> dict[str, float]:
    """Sum floor-normal contact forces (N) per link on the torque check's horizontal plane."""
    m, d = r.model, r.data
    floor = m.geom("floor").id
    loads = {}
    force = np.empty(6)
    for i, contact in enumerate(d.contact):
        if floor not in (contact.geom1, contact.geom2):
            continue
        other = contact.geom2 if contact.geom1 == floor else contact.geom1
        link = m.body(m.geom_bodyid[other]).name
        mujoco.mj_contactForce(m, d, i, force)
        loads[link] = loads.get(link, 0.0) + force[0]
    return loads


def run(r: Robot, goals_at, duration: float, supports: set[str], *, on_step=None):
    """Measure torque after settling and check load-bearing contacts throughout the hold."""
    n = int(duration / r.model.opt.timestep)
    taus = []
    support_error = None
    # Ignore grazing contacts bearing under 1% of body weight.
    min_load = 0.01 * r.mass * abs(r.model.opt.gravity[2])
    for i in range(n):
        t = i * r.model.opt.timestep
        tau = r.step(goals_at(t))
        if on_step is not None:
            on_step(i)
        if t < 0.5:
            continue
        taus.append(tau)
        if support_error is None:
            loads = floor_loads(r)
            loaded = {name for name, load in loads.items() if load >= min_load}
            if loaded != supports:
                observed = ", ".join(f"{name} {loads[name]:.1f} N" for name in sorted(loaded))
                support_error = (
                    f"at {t:.3f} s expected {', '.join(sorted(supports))} on the floor; "
                    f"loaded: {observed or 'none'}"
                )
    return np.abs(np.array(taus)), support_error


def case_stand(r: Robot, *, on_step=None):
    g = r.set_pose(STANCE)
    r.place_on_floor()
    return run(r, lambda t: g, 3.0, FEET, on_step=on_step)


def case_squat(r: Robot, depth: float = 120.0, *, on_step=None):
    knees = np.linspace(STANCE["knee"], depth, 21)
    poses = [r.pose_vector(balanced_squat(r, k)) for k in knees]
    start = poses[0]
    r.set_pose(balanced_squat(r, knees[0]))
    r.data.qpos[3:7] = foot_flat_quat(r)
    mujoco.mj_forward(r.model, r.data)
    r.place_on_floor()
    path = np.array(poses + poses[::-1])

    def goals(t):
        if t < 0.5:
            return start
        s = min((t - 0.5) / 8.0, 1.0) * (len(path) - 1)
        i = min(int(s), len(path) - 2)
        return path[i] + (s - i) * (path[i + 1] - path[i])

    return run(r, goals, 9.0, FEET, on_step=on_step)


def quat_pitch(deg: float) -> np.ndarray:
    a = math.radians(deg) / 2
    return np.array([math.cos(a), 0.0, math.sin(a), 0.0])


def case_pushup(r: Robot, *, on_step=None):
    # face down, the body tilted onto the hands (base pitched forward past horizontal), the arms
    # reaching down to the floor: shoulder pitch 90° is the arm forward, here towards the floor
    pose = {"shoulder_pitch": 70, "elbow": 55, "shoulder_roll": 10, "ankle_pitch": 30}
    g = r.set_pose(pose, root_quat=quat_pitch(75))
    r.place_on_floor()
    return run(r, lambda t: g, 2.0, HANDS_AND_FEET, on_step=on_step)


def case_situp(r: Robot, *, on_step=None):
    # leaning back on the hands, arms 30° behind the trunk: the base
    # pitched back 50°, the deepest lean the arms hold within rated (decisions, 2026-12-03)
    pose = {"hip_pitch": 30, "shoulder_pitch": -30, "shoulder_roll": 10}
    g = r.set_pose(pose, root_quat=quat_pitch(-50))
    r.place_on_floor()
    return run(r, lambda t: g, 2.0, HANDS_AND_FEET, on_step=on_step)


def case_crouch_rise(r: Robot, *, on_step=None):
    crouch = {**balanced_squat(r, 130.0), "shoulder_pitch": 40, "elbow": 10}
    start = r.set_pose(crouch)
    r.data.qpos[3:7] = foot_flat_quat(r)
    mujoco.mj_forward(r.model, r.data)
    r.place_on_floor()
    end = r.pose_vector(STANCE)

    def goals(t):
        s = min(max(t - 0.5, 0.0) / 3.0, 1.0)
        return start + s * (end - start)

    return run(r, goals, 4.0, FEET, on_step=on_step)


class SquatProbe:
    """Verify the simulated motion, independent of the commanded knee angle."""

    def __init__(self, robot: Robot):
        self.robot = robot
        self.floor = robot.model.geom("floor").id
        self.lowest = math.inf
        self.consecutive = self.longest = 0
        self.min_margin = math.inf
        self.contact = None

    def __call__(self, step):
        r = self.robot
        height = r.data.qpos[2]
        self.lowest = min(self.lowest, height)
        self.consecutive = self.consecutive + 1 if height <= 0.145 else 0
        self.longest = max(self.longest, self.consecutive)
        q = r.data.qpos[r.qadr]
        self.min_margin = min(self.min_margin, float(np.minimum(q - r.lo, r.hi - q).min()))
        if self.contact is None:
            for c in r.data.contact:
                if c.dist < 0 and self.floor not in c.geom:
                    pair = [r.model.body(r.model.geom_bodyid[g]).name for g in c.geom]
                    self.contact = f"{pair[0]} x {pair[1]} at step {step}"
                    break

    def errors(self):
        # A single frame touching the target height could be a bounce.
        duration = self.longest * self.robot.model.opt.timestep
        print(
            f"deep-squat: minimum pelvis {self.lowest:.4f} m, {duration:.3f} s at or below 145 mm"
        )
        if duration < 0.25:
            yield "pelvis did not stay at or below 145 mm for 0.25 s"
        # Allow numerical compliance of MuJoCo's soft joint stops.
        if self.min_margin < -math.radians(0.01):
            yield f"joint range exceeded by {math.degrees(-self.min_margin):.3f}°"
        if self.contact:
            yield f"self-contact {self.contact}"


CASES = {
    "stand": case_stand,
    "squat": case_squat,
    "deep-squat": partial(case_squat, depth=130.0),
    "push-up": case_pushup,
    "sit-up": case_situp,
    "crouch-rise": case_crouch_rise,
}
FINISH_TILT = {"stand": 15.0, "squat": 20.0, "deep-squat": 20.0, "crouch-rise": 20.0}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--case", choices=sorted(CASES), action="append")
    ap.add_argument("--verbose", action="store_true", help="every joint, not only the worst")
    ap.add_argument("--covers", action="store_true", help="with the add-on shells")
    args = ap.parse_args()
    servos = joint_servos()
    errors = []
    for name in args.case or CASES:
        r = Robot(v_supply=V_EMPTY, covers=args.covers)
        probe = SquatProbe(r) if name == "deep-squat" else None
        taus, support_error = CASES[name](r, on_step=probe)
        if probe is not None:
            errors.extend(f"{name}: {fault}" for fault in probe.errors())
        if support_error:
            errors.append(f"{name}: {support_error}")
        tilt, height = r.tilt_deg(), r.data.qpos[2]
        # Same minimum standing height as the trained get-up check.
        if name in FINISH_TILT and (
            tilt >= FINISH_TILT[name] or height < 0.9 * ROBOT["stance_pelvis_height"]
        ):
            errors.append(
                f"{name}: did not finish standing (tilt {tilt:.1f}°, pelvis {height:.3f} m)"
            )
        peak, rms = taus.max(axis=0), np.sqrt((taus**2).mean(axis=0))
        limit = np.array(
            [
                servos[n][2]["stall_torque"]
                * V_EMPTY
                / servos[n][2]["v_rated"]
                * RULE["peak_share_of_stall"]
                for n in r.names
            ]
        )
        rated = np.array([servos[n][2]["rated_torque"] for n in r.names])
        use = peak / limit
        print(
            f"\n{name}: tilt {tilt:.0f}°, pelvis {height:.3f} m, "
            f"floor support {'failed' if support_error else 'verified'}"
        )
        print(f"  {'joint':22} {'peak':>5} {'limit':>5} {'use':>5} {'rms':>5} {'rated':>5}")
        order = np.argsort(-use)
        shown = order if args.verbose else order[:6]
        for i in shown:
            flag = "  <--" if peak[i] > limit[i] or rms[i] > rated[i] else ""
            print(
                f"  {r.names[i]:22} {peak[i]:5.2f} {limit[i]:5.2f} {use[i]:5.0%} "
                f"{rms[i]:5.2f} {rated[i]:5.2f}{flag}"
            )
        for i in range(len(r.names)):
            if peak[i] > limit[i]:
                errors.append(f"{name}: {r.names[i]} peaks {peak[i]:.2f} > {limit[i]:.2f} N·m")
            if RULE["rms_within_rated"] and rms[i] > rated[i]:
                errors.append(f"{name}: {r.names[i]} RMS {rms[i]:.2f} > rated {rated[i]:.2f} N·m")
    mass = Robot(covers=args.covers).mass
    print(f"\nservos at {V_EMPTY} V (the pack's {RULE['at']}), mass {mass:.2f} kg")
    for e in errors:
        print(f"ERROR: {e}")
    if errors:
        return 1
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
