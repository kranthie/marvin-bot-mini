"""A scripted get-up: the servos driven open-loop through keyframed poses, checked in MuJoCo.

Small servo humanoids commonly get up with a scripted motion rather than a learned one. This
drops the robot face down or face up, then sends every servo a goal that moves smoothly
(smoothstep) from one keyframe to the next over its duration, on the servo model
(sim/servo_model.py) at a given pack voltage and command delay, with no feedback. It reports
after each keyframe the pelvis height and tilt and what touches the floor, and at the end whether
the robot stands (pelvis above STOOD m, tilt under 15°) and each joint's torque against
robot.yaml's rule for moving: peak against 60% of stall at the empty pack, the longest stretch
above it (max_burst_s) and the share of time above it (max_share), and RMS against rated.

A keyframe is (seconds, pose): the pose in degrees, by joint name or by the name without its
side for both sides (robot.yaml names; joints left out stay at zero, the pincers closed).

Usage:
  python sim/mujoco/keyframe_getup.py                        # both, 11.1 V / 10 ms
  python sim/mujoco/keyframe_getup.py --side front --voltage 12.6 --delay-ms 5 --verbose
  MUJOCO_GL=egl python sim/mujoco/keyframe_getup.py --side back --render getup_back.mp4

Untested on hardware; the keyframes are drafts while this is developed.
"""

import argparse
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from sim.mujoco.model import ROBOT, Robot  # noqa: E402
from sim.servo_model import joint_servos  # noqa: E402

STOOD = 0.25  # m, pelvis height standing
RULE = ROBOT["torque_rule"]
MOVING = RULE["moving"]
STANCE = ROBOT["stance"]

# (seconds to reach it, pose). Face down: the body horizontal, so an arm at 90° of shoulder pitch
# (forward when standing) points at the floor.
FRONT = [
    (0.6, {"shoulder_pitch": 150, "elbow": 90, "shoulder_roll": 10}),  # hands up by the head
    (0.8, {"shoulder_pitch": 100, "elbow": 20, "shoulder_roll": 10}),  # push the chest up
    (
        1.2,
        {
            "shoulder_pitch": 80,
            "elbow": 0,
            "shoulder_roll": 10,
            "hip_pitch": 115,
            "knee": 130,
            "ankle_pitch": 40,
        },
    ),  # knees under the body
    (
        1.0,
        {
            "shoulder_pitch": 40,
            "elbow": 0,
            "shoulder_roll": 10,
            "hip_pitch": 110,
            "knee": 130,
            "ankle_pitch": 40,
        },
    ),  # sit back onto the feet
    (2.0, {**STANCE}),  # stand
]
# Face up: sit up on the hands behind, fold the legs, roll forward over the feet.
BACK = [
    (0.6, {"shoulder_pitch": -50, "elbow": 0, "shoulder_roll": 10, "hip_pitch": 60}),
    (1.0, {"shoulder_pitch": -60, "elbow": 0, "shoulder_roll": 10, "hip_pitch": 100, "knee": 100}),
    (
        1.2,
        {
            "shoulder_pitch": -20,
            "elbow": 0,
            "shoulder_roll": 10,
            "hip_pitch": 115,
            "knee": 130,
            "ankle_pitch": 40,
        },
    ),
    (
        1.0,
        {
            "shoulder_pitch": 60,
            "elbow": 0,
            "shoulder_roll": 10,
            "hip_pitch": 110,
            "knee": 130,
            "ankle_pitch": 40,
        },
    ),
    (2.0, {**STANCE}),
]
SCRIPTS = {"front": FRONT, "back": BACK}


def quat_pitch(deg: float) -> np.ndarray:
    a = math.radians(deg) / 2
    return np.array([math.cos(a), 0.0, math.sin(a), 0.0])


def run(
    side: str,
    keys,
    voltage: float,
    delay_ms: float,
    covers: bool,
    verbose: bool,
    render,
    quiet: bool = False,
):
    """Play the script; returns (passed, measures)."""
    r = Robot(v_supply=voltage, timestep=0.002, covers=covers, visual=bool(render))
    m, d = r.model, r.data
    goal0 = r.set_pose({}, root_quat=quat_pitch(90 if side == "front" else -90))
    r.place_on_floor(0.01)
    servos = joint_servos()
    stall = np.array([servos[n][2]["stall_torque"] for n in r.names])
    v_rule = ROBOT["power"]["pack"][RULE["at"]]
    peak_rule = (
        np.array([servos[n][2]["stall_torque"] * v_rule / servos[n][2]["v_rated"] for n in r.names])
        * RULE["peak_share_of_stall"]
    )
    rated = np.array([servos[n][2]["rated_torque"] for n in r.names])
    lag = round(delay_ms / 1000 / m.opt.timestep)
    pending = [goal0] * lag
    goals = [goal0] + [r.pose_vector(p) for _, p in keys]
    times = np.cumsum([0.8] + [t for t, _ in keys])  # 0.8 s lying still first
    total = times[-1] + 1.5
    n = round(total / m.opt.timestep)
    above, run_now, run_max = np.zeros(m.nu), np.zeros(m.nu), np.zeros(m.nu)
    heat, over = np.zeros(m.nu), np.zeros(m.nu)
    frames, renderer, cam, k_next = [], None, None, 0
    if render:
        renderer = mujoco.Renderer(m, 480, 640)
        cam = mujoco.MjvCamera()
        cam.distance, cam.azimuth, cam.elevation = 1.0, 120, -15
    torso = m.body("torso_link").id
    world = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0}
    for i in range(n):
        t = i * m.opt.timestep
        k = int(np.searchsorted(times, t, side="right"))
        if k == 0:
            g = goals[0]
        elif k >= len(times):
            g = goals[-1]
        else:
            u = (t - times[k - 1]) / (times[k] - times[k - 1])
            u = u * u * (3 - 2 * u)
            g = goals[k - 1] + u * (goals[k] - goals[k - 1])
        pending.append(g)
        tau = r.step(pending.pop(0))
        a = np.abs(tau)
        over = np.maximum(over, a / peak_rule)
        hot = a > peak_rule
        above += hot
        run_now = np.where(hot, run_now + 1, 0)
        run_max = np.maximum(run_max, run_now)
        heat += (a / rated) ** 2
        if verbose and k_next < len(times) and t >= times[k_next] - 1e-9:
            touching = sorted(
                {
                    m.body(m.geom_bodyid[c.geom1 if c.geom2 in world else c.geom2]).name
                    for c in d.contact[: d.ncon]
                    if c.geom1 in world or c.geom2 in world
                }
            )
            print(
                f"  key {k_next} at {t:4.1f}s: pelvis {d.qpos[2]:.3f} m, torso up "
                f"{np.degrees(np.arccos(np.clip(d.xmat[torso][8], -1, 1))):3.0f}° from vertical,"
                f" on {', '.join(s.replace('_link', '') for s in touching)}"
            )
            k_next += 1
        if renderer is not None and i % 10 == 0:
            cam.lookat[:] = d.qpos[:3]
            renderer.update_scene(d, cam)
            frames.append(renderer.render())
    tilt = r.tilt_deg()
    stood = d.qpos[2] > STOOD and tilt < 15
    rms = np.sqrt(heat / n)
    w, b, s = int(over.argmax()), int(run_max.argmax()), int(above.argmax())
    burst = run_max[b] * m.opt.timestep
    share = above[s] / n
    ok_rule = burst <= MOVING["max_burst_s"] and share <= MOVING["max_share"] and rms.max() <= 1
    measures = dict(
        height=float(d.qpos[2]), tilt=tilt, burst=burst, share=share, rms=float(rms.max())
    )
    if quiet:
        return stood and ok_rule, measures
    print(
        f"{side:5} {voltage:4.1f} V / {delay_ms:2.0f} ms: "
        f"{'STANDS' if stood else 'does not stand'} (pelvis {d.qpos[2]:.3f} m, tilt {tilt:.0f}°); "
        f"peak {r.names[w]} {over[w]:.0%} of the rule, longest above {burst * 1000:.0f} ms "
        f"({r.names[b]}), {share:.1%} of the time ({r.names[s]}), RMS {r.names[int(rms.argmax())]} "
        f"{rms.max():.0%} of rated; stall share {np.max(over * peak_rule / stall):.0%}"
    )
    if renderer is not None and frames:
        import imageio.v2 as imageio  # noqa: PLC0415

        imageio.mimsave(render, frames, fps=round(1 / (10 * m.opt.timestep)))
        print(f"saved {render}")
    return stood and ok_rule, measures


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--side", choices=["front", "back", "both"], default="both")
    ap.add_argument("--voltage", type=float, default=ROBOT["power"]["pack"]["v_nominal"])
    ap.add_argument("--delay-ms", type=float, default=10.0)
    ap.add_argument("--covers", action="store_true")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--render", type=Path)
    args = ap.parse_args()
    sides = ["front", "back"] if args.side == "both" else [args.side]
    ok = [
        run(s, SCRIPTS[s], args.voltage, args.delay_ms, args.covers, args.verbose, args.render)[0]
        for s in sides
    ]
    print("PASS" if all(ok) else "FAIL")
    return 0 if all(ok) else 1


if __name__ == "__main__":
    sys.exit(main())
