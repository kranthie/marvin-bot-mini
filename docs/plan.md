# Plan

Marvin Bot Mini is built in stages. Each stage ends with a pass check that decides whether to move on.
The default [Reframe design](reframe.md) uses the original purchase list.
Hold the standard frame print run. Start with the [unpowered knee trial](fit-kit.md)
and resolve the [assembly blockers](build-readiness.md) before progressing.

## Principles

1. **Simulation before hardware.** Before ordering the kit, the chosen servos must pass load checks in standing, squatting, supported push-up and sit-up poses, and a rise from a crouch. Full recovery from a fall is a separate phase 4 goal.
2. **Model the servos, don't guess them.** The servos are position-controlled with no torque mode, so the simulation copies their firmware loop, and the model is fitted from bench measurements before training for the real robot.
3. **One order, after the check.** One priced order list once phase 1's torque checks pass; nothing is bought without the owner's OK.
4. **Measure, then update the model.** Every hardware stage measures the real thing (servo response, heat, bus timing, mass) and feeds it back into `description/` and the simulation.

## Phases

| # | Phase | Work | Pass check | Indicative time (part-time) |
|---|---|---|---|---|
| 0 | Foundations | Repo, licences, plan, decisions, requirements, safety; description v0.1; mass budget; draft BOM; licence check of the open-source references | Layout and v0 numbers agreed | days |
| 1 | Robot in simulation | Model the frame, electronics bays, arms, wrists, pincers, head and clip-on shells in code. Generate the URDF from CAD masses. Check [servo loads](../sim/mujoco/check_torques.py) in MuJoCo. Train a walking policy in Isaac Lab and cross-check it in MuJoCo. | The **order gate** requires passing torque checks and a priced order list for the owner's approval. To **pass the phase**, walk, turn and stop in MuJoCo with the provisional servo model. | 2–3 weeks |
| 2 | Servo bench | Fit the servo model from pendulum tests (BAM method) on an STS3250 and an STS3215; bus timing with three buses and 27 servos on the Orin Nano; knee servo heating at its walking RMS torque; retrain walking with the fitted model | Model matches logged motion; 50 Hz loop with under 5 ms jitter; no thermal cutoff at walking load | 1–2 weeks after delivery |
| 3 | Print and build | Print and assemble, zero calibration, harness, power and e-stop; hang the robot on a stand and replay simulated trajectories in the air | Every joint tracks its simulated trajectory in the air; mass within 10% of the budget | 2–3 weeks |
| 4 | Walking | Stand, walk on a tether, walk free, push recovery; train and test get-up face up and face down | Walks at about 0.3 m/s, turns, stops, recovers from light pushes; gets up 8 of 10 times each way | 2–4 weeks |
| 5 | Skills | Motion-tracking clips on the robot; walk to and kick a ball and follow with the camera; skills page and website | Clips play upright on the robot; kicks a ball from 1 m 7 of 10 times | ongoing |

## Spend

The [purchase workbook](../bom/bom.xlsx) totals $1,786 at the listed prices from
2026-11-10 to 2026-11-28, including the computer, SSD, camera and IMU.
See the [cost breakdown](../bom/README.md#cost) for exclusions.

## Repository growth

Phase 1 added `cad/` (the frame, shells, harness and stress check), the generated URDF, `sim/mujoco/`, `sim/isaaclab/`, `sim/motion/`, `electrical/` (the power wiring) and the website with its 3-D viewer. Still to come, as phases reach them: `bench/` and `robot/` (Feetech driver, control loop, safety; phase 2) and build guides in `docs/build/` (phase 3). Trained policies are not committed.
