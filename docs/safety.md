# Safety

Marvin Bot Mini weighs about 4.2 kg and runs on a 3S lithium battery. It is far less dangerous than a full-size humanoid, but its servos can pinch fingers, it can fall onto things or off a table, and a damaged or mischarged lithium pack can start a fire. These rules apply from the first servo bench test onward and will grow with each phase.

> [!WARNING]
> **Hold powered assembly.** The [build audit](build-readiness.md#hold-points-before-power-and-motion)
> lists open electrical and mechanical checks. The [onboard controller](../README.md#build-status)
> and its safety features are still planned. Nothing below has been validated on hardware.
> These notes cannot replace the component makers' instructions or your own risk assessment.
> You build and run the robot at your own risk. See the licences' warranty disclaimers.

## Servos

- Clamp a servo or limb to the bench before powering it. Keep fingers out of the range of motion while torque is enabled.
- Start with low torque limits and low firmware gains, and raise them only after the motion has been checked.
- Set each servo's angle limits and temperature limit in its memory before it goes into the robot.
- The bench scripts and the driver are untested until marked otherwise: check every command at low limits first.

## E-stop and power

- The e-stop cuts power to every servo; the computer stays powered so logs and state survive.
- The servo rail has its own fuse.
- The planned watchdog must handle stale commands and controller failure as described in [Software safety layers](#software-safety-layers).
- On a bench supply, set a current limit.

## Battery

- Charge only with a balance charger, attended, on a non-flammable surface, in a charging bag.
- Store packs at about 50% charge in a fire-resistant container.
- Never use a pack that is swollen, punctured or has been in a hard fall until it has been inspected.
- The planned control loop must monitor pack voltage and sit the robot down below the empty voltage in `description/robot.yaml`.

## Walking tests

- Early standing and walking happens on a tether or a hand-held lifting strap that catches the robot before it hits the floor.
- Test on the floor, never on a table, in a clear area.
- Policies run in simulation first (Isaac Lab and the MuJoCo cross-check) with the same limits, rates and latency as the robot.

## Software safety layers

These are requirements for the [phase 2 controller](plan.md#repository-growth). Implementation and verification are pending.

- Clamp commands from policies and teleoperation to joint and speed limits.
- Hold the pose if no new command arrives within the timeout. Disable servo torque if the controller itself stops.
- Switch to a low-torque mode when a fall is detected.
- Log servo temperature, overload and voltage faults and stop the robot on a fault.
