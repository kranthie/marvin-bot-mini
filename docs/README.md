# Documentation

[Reframe](reframe.md) is the default Mini design. Hold the standard frame print run
and powered assembly. Review the [assembly blockers](build-readiness.md) and
[first fit checks](reframe.md#what-to-prototype-first) before the unpowered knee trial.

| Document | What it is |
|---|---|
| [reframe.md](reframe.md) | Current CAD, material estimates, simulation results and open checks |
| [build-readiness.md](build-readiness.md) | What to dry-fit first, tool access, wiring and open hardware checks |
| [fit-kit.md](fit-kit.md) | Five alternate prints for one unpowered knee fit trial |
| [precision.md](precision.md) | Optional tracking corrections, frame comparisons and remaining errors |
| [assist-training.md](assist-training.md) | Training and testing an optional learned stance planner |
| [plan.md](plan.md) | Phases, their pass checks and the repository's planned layout |
| [roadmap.md](roadmap.md) | Where each phase stands and the open items |
| [requirements.md](requirements.md) | What the robot must and should do |
| [decisions.md](decisions.md) | Every design decision, newest first, with reasons and alternatives |
| [skills.md](skills.md) | Reframe skill gallery with human motion, the original Mini targets and assisted replays |
| [assembly.md](assembly.md) | The build order, materials, hardware and wiring |
| [safety.md](safety.md) | Safety rules for servos, batteries and walking tests |
| [../sim/isaaclab/README.md](../sim/isaaclab/README.md) | The servo actuator, the walking tasks and every run's results |
| [../sim/motion/README.md](../sim/motion/README.md) | The motion-tracking pipeline |
| [../bom/README.md](../bom/README.md) | Bill of materials and how its prices are sourced |
| [../electrical/README.md](../electrical/README.md) | The power wiring: pack, BMS, fuses, e-stop, the servo rail and the computer's supply |

## Glossary

- **DOF:** degree of freedom, one powered joint axis. Marvin Bot Mini has 27.
- **Bus servo:** a servo with its own controller, addressed by id on a shared serial bus; the Feetech STS3250 and STS3215 used here read back position, speed, load, voltage and temperature.
- **Position control, firmware loop:** the servo takes a goal angle and its own firmware turns the error into a PWM duty cycle; there is no torque mode. The simulations model that loop (`sim/servo_model.py`).
- **Stall torque, rated torque:** the torque at full duty and no speed, and the torque the servo can hold continuously. Both scale roughly with the supply voltage.
- **Torque rule** limits each servo to 60% of empty-pack stall torque in held poses. [R43](requirements.md#power-cost-build) describes the limits on brief excursions during motion and on RMS torque.
- **BAM:** Better Actuator Models (Rhoban), the open servo-model project whose model structure is used here.
- **URDF, MJCF, USD:** robot description formats: URDF is generated here from `description/`; MuJoCo reads URDF or MJCF; Isaac Sim uses USD.
- **Code-CAD:** parts written as Python code (`cad/`) instead of drawn in a CAD program, so they regenerate from the description.
- **CoM:** centre of mass.
- **IMU:** inertial measurement unit (gyro and accelerometer) in the pelvis.
- **BMS:** battery management system (protection board).
- **PPO:** the reinforcement-learning algorithm used to train the walking policies.
- **Policy:** the trained neural network that turns sensor readings into joint targets.
- **Flat v6, rough v1:** the 6th flat-ground and the 1st rough-ground training run; each run resumed or replaced the one before after a change.
- **Sim-to-real:** making a policy trained in simulation work on the real robot.
- **Cross-check:** replaying a policy trained in Isaac Lab in a second simulator (MuJoCo) to catch simulator-specific tricks.
- **Motion tracking (BeyondMimic):** training a policy to follow a reference motion, such as a retargeted human walk.
- **Retargeting:** converting a human motion to the robot's body and joints.
