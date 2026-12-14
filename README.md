# Marvin Bot Mini

[![CI](https://github.com/kranthie/marvin-bot-mini/actions/workflows/ci.yml/badge.svg)](https://github.com/kranthie/marvin-bot-mini/actions/workflows/ci.yml) ![Software: Apache-2.0](https://img.shields.io/badge/software-Apache--2.0-blue) ![Hardware: CERN-OHL-S-2.0](https://img.shields.io/badge/hardware-CERN--OHL--S--2.0-blue) ![Stage: simulation](https://img.shields.io/badge/stage-simulation%20only-orange)

A small, low-cost open humanoid for trying locomotion and skills: about 0.6 m tall, weighing 4.23 kg with shells, with 27 powered joints on Feetech serial-bus servos (wrists and pincer grippers included), a fully printed frame with clip-on shells (a wide chest plate over a dark banded abdomen, smooth box-section limbs), and an NVIDIA Jetson Orin Nano Super 8 GB onboard, for about $1.7k in parts. It is the miniature of [Marvin Bot](https://github.com/kranthie/marvin-bot), the 1.41 m open humanoid, and keeps its architecture: one description drives everything else, the frame is drawn in code, every change is checked in MuJoCo, walking and skills are trained in Isaac Lab and ProtoMotions, and the servos' own firmware loop is modelled in every simulation so the policies are trained on the servo the robot will have.

**Status:** phase 1, robot in simulation. The [bill of materials](bom/README.md) lists the parts and their estimated cost. The whole frame and its clip-on shells are drawn in code-CAD, ready to assemble: screw holes, snap hooks, cable passages and service-loop gaps, checked clear through every joint's range and stress-checked for landings, falls and the servos' stall torques ([assembly](docs/assembly.md)); the URDF is generated from them. In MuJoCo the simulated servos hold the robot through standing, squatting and the poses of getting up, within their torque limits on an empty battery. A walking policy trained in Isaac Lab on the current model walks, turns and stops in a MuJoCo cross-check on the servo model, with its shells on or off, and one motion-tracking policy plays 30 skills from human motion, five of them for the wrists and pincers (pouring, drinking, a door knob, a light bulb, handing over), upright in all 30 in MuJoCo on the servo model (see the [skills page](docs/skills.md)). See [docs/roadmap.md](docs/roadmap.md).

**Website:** <https://kranthie.github.io/marvin-bot-mini/>, with the robot in 3-D, a 3-D model page (layers, assembly order, skills with live servo loads) and these docs.

**Start here:** this README, then [docs/plan.md](docs/plan.md) (phases), [docs/roadmap.md](docs/roadmap.md) (where things stand), [docs/decisions.md](docs/decisions.md) (why things are the way they are) and the [glossary](docs/README.md#glossary). To try it: `pip install -e ".[dev,sim,cad]" && tools/check_all.sh`.

> [!WARNING]
> **Work in progress, not yet built or tested on hardware.** The designs, policies and scripts
> here are shared for reference, research and learning, and have only run in simulation. Even a
> 4 kg robot on a lithium battery can pinch fingers, fall onto things or start a battery fire.
> Build or power any part of it only at your own risk, following [docs/safety.md](docs/safety.md):
> everything is provided as is, without warranty, under the licences below. Report safety issues
> privately ([SECURITY.md](SECURITY.md)).

![Marvin Bot Mini: the printed frame, servos and wiring harness (left), and with its clip-on shells (right)](docs/media/robot.png)

<sub>The CAD assembly in its zero pose, with fasteners, servo cases and cable routes. Exported with `tools/render_robot.py --cad-stills` and path traced in Isaac Sim with `tools/render_isaac.py`.</sub>

## In simulation

![Walking from the human source to the robot target and trained policy](docs/media/skills/walk.webp)

<details>
<summary>See the bow and kick</summary>

**Bowing**

![Bowing from the human source to the robot target and trained policy](docs/media/skills/bow.webp)

**Kicking**

![Kicking from the human source to the robot target and trained policy](docs/media/skills/kick.webp)

</details>

Each skill shows three synchronized views. The human on the left performs the original Kimodo motion, the teal robot in the middle shows the retargeted goal, and the white robot on the right shows the tracking policy running in MuJoCo. It is trained on Newton in ProtoMotions and replayed in MuJoCo on the full servo model and the current 4.23 kg robot, where all 30 clips stay upright; the wrists turn with the person's hand and the pincer opens and closes on the object, the squat and pick-up stop 9-10 cm higher than the reference, and the two-hand wave is the least accurate. The two robot panels are path traced in Isaac Sim. All of them, with their tracking errors, are on the [skills page](docs/skills.md), and the pipeline is in [sim/motion/README.md](sim/motion/README.md).

![Flat walking v9c in the MuJoCo cross-check on the current model with the shells (4.23 kg), path traced in Isaac Sim: stand, walk 0.2 m/s, turn, walk while turning, sidestep, stop](docs/media/flat_walk.webp)

A separate walking policy (flat v9c) is trained in Isaac Lab and replayed in MuJoCo with the servo model, sensor noise and a command delay: it walks at 0.2-0.3 m/s, turns and stops on an empty, a nominal or a full pack, with and without the shells, on the current 4.23 kg robot as on the 4.06 kg one it was trained on: walking, the knees work at 50-66% of their rated torque, and the hip rolls at up to 67% in a sidestep. Its training and results are in [sim/isaaclab/README.md](sim/isaaclab/README.md).

| Squat | Rising from a crouch |
|---|---|
| ![Squat](docs/media/squat.webp) | ![Rising from a crouch](docs/media/crouch-rise.webp) |

| Sitting up on the hands | Push-up |
|---|---|
| ![Sitting up](docs/media/sit-up.webp) | ![Push-up](docs/media/push-up.webp) |

<sub>The torque check's cases (`sim/mujoco/check_torques.py`), held by the simulated servos on an empty pack, path traced in Isaac Sim: the check that settled the servo choice before the parts were priced.</sub>

## Goals

- Walk, turn and stop on flat ground; recover from light pushes; get up after a fall, face up and face down.
- Play skills learned by tracking human motion (gestures, squats, a kick, a dance), with Marvin Bot's pipeline: text-to-motion with Kimodo, retargeting, a ProtoMotions tracker.
- See with a head camera: walk to and kick a ball, follow a person or a tag.
- Run its policies onboard on the Orin Nano at 50 Hz; train on a desktop GPU.
- Stay cheap and quick to build: about $1.7k in parts (`bom/bom.xlsx`, totalled by `tools/bom/summary.py`), a desktop 3D printer and no machining.
- Be fully open: CAD, electronics, firmware, simulation and training code.

The full list is in [docs/requirements.md](docs/requirements.md).

## Built on

Marvin Bot Mini is a new design, but it stands on open work by others:

- **Architecture and tools:** [Marvin Bot](https://github.com/kranthie/marvin-bot), by the same contributors: the description format, URDF builder, checks, BOM workbook, walking tasks, motion pipeline and website, adapted.
- **Small open humanoids and servo models:** [ToddlerBot](https://github.com/hshi74/toddlerbot), [Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini) and the [Zeroth bot](https://github.com/zeroth-robotics/zeroth-bot) (ideas and reference figures), and [BAM](https://github.com/Rhoban/bam) by Rhoban, whose servo model structure the simulations use.
- **Training and simulation:** NVIDIA [Isaac Lab](https://github.com/isaac-sim/IsaacLab) and Newton, [ProtoMotions](https://github.com/NVlabs/ProtoMotions) with [PyRoki](https://github.com/chungmin99/pyroki) for motion tracking on human motion generated with [Kimodo](https://github.com/nv-tlabs/kimodo), and [MuJoCo](https://github.com/google-deepmind/mujoco) for the cross-checks.
- **Servos:** Feetech's published STS3250 datasheet and STS3215 listings.
- **Built with [Claude](https://claude.ai) and [Claude Code](https://claude.com/claude-code)** (Anthropic): the design, CAD, simulation, training code and documentation were developed with them; commits they contributed to are marked `Co-Authored-By: Claude`.

Every source, with its licence and what was used from it, is in [ACKNOWLEDGMENTS.md](ACKNOWLEDGMENTS.md).

## Design at a glance

| | |
|---|---|
| Height, mass | ~0.60 m; 3.88 kg bare, 4.23 kg with the clip-on shells (`tools/check_description.py`; the printed parts from the CAD, the servos weighed, the computer from its datasheet, the other bought parts estimates); 3.6 kg target, 4.3 kg limit |
| Joints | 6 per leg (hip roll, pitch and yaw, knee, ankle pitch and roll), 6 per arm (shoulder pitch, roll and yaw, elbow, wrist yaw, a one-servo pincer), waist yaw, 2 neck; Marvin Bot's joint names |
| Servos | Feetech STS3250 (4.9 N·m stall) on the legs and shoulder pitch, STS3215 12 V (2.9 N·m stall) on the rest of the arms, the wrists, grippers, waist and neck; magnetic 12-bit encoders, position control |
| Buses | three Feetech serial buses at 1 Mbit/s (each leg, the upper body), 50 Hz control |
| Compute | Jetson Orin Nano Super 8 GB onboard: control loop, policies, light vision; desktop GPU for training |
| Sensing | pelvis IMU, wide-angle head camera, the servos' position, load, voltage and temperature |
| Power | 3S Li-ion, 3.3 Ah (37 Wh), straight to the 12 V servos through a fuse and the e-stop relay; a boost regulator for the computer ([electrical/README.md](electrical/README.md)) |
| Frame | printed (nylon-carbon legs and pelvis, PETG arms, torso and head): every joint a sleeve screwed to its servo's faces and a plate on its horn, the loaded ones also carried on the servo's second (follower) horn on the far side; clip-on PETG or PLA shells, hooked and screwed |
| Software | Isaac Lab for training with the servo model, MuJoCo as a cross-check, ProtoMotions for motion tracking |

The joint list, ranges and servos are defined in [description/robot.yaml](description/robot.yaml), the single source of truth for everything else.

## Repository layout

```
docs/          plan, requirements, roadmap, safety, decisions, skills, media (renders, clips)
description/   robot.yaml (joints, sizes, servos, buses, power, torque rule), actuators.yaml
               (servos and their simulation model), mass_budget.yaml, skeleton.yaml (frames, mass
               placement), cad_model.yaml and urdf/ (generated)
cad/           code-CAD (manifold3d): the frame, the clip-on shells, the clearance check, the
               stress check, the harness, the mass build and the export
bom/           bill of materials workbook (bom.xlsx): bought parts by group, sourcing, totals, and
               the CAD's list of made parts
sim/           the servo model; mujoco/: the robot in MuJoCo, the torque, symmetry and policy
               checks; isaaclab/: the Isaac Lab package (servo actuator, walking tasks);
               motion/: the motion pipeline (retargeting, tracking, MuJoCo replay, clips)
tools/         description check, URDF builder, BOM workbook and summary, renders, check_all.sh
electrical/    the power wiring: pack, BMS, fuses, e-stop and relay, the servo rail and the
               computer's boost regulator
tests/         unit tests
site/          the documentation website (Astro Starlight): 3-D home page, 3-D model page, docs
               synced from this repository's Markdown (site/README.md)
```

Still to come, as phases reach them: `bench/` and `robot/` (phase 2), and the power board's
layout in `electrical/`.

## Checks

```bash
python3.12 -m venv .venv && . .venv/bin/activate   # CI uses Python 3.12; 3.10 or later works
pip install -e ".[dev,sim,cad]"
tools/check_all.sh                  # every check CI runs, in CI's order
```

Or one at a time:

```bash
python tools/check_description.py   # joints, servos, bus timing, torque budget, mass, BOM counts
python tools/bom/summary.py         # BOM totals by group; quantity of each servo model
python tools/bom/book.py --check    # BOM workbook valid and tidy (python tools/bom/book.py tidies it)
python tools/build_urdf.py --check  # URDF matches the description files
python -m cad.build                 # part meshes, masses and sizes (cad_model.yaml)
python -m cad.export                # STL per part (outputs/), the workbook's made-parts sheet
python sim/mujoco/check_torques.py  # held poses on the servo model, against the torque rule
python sim/mujoco/check_symmetry.py # the training's left-right mirror rule against the model
python -m cad.check                 # no part, shell or screw meets another through the joints' ranges
python -m cad.wiring                # route the leads, place their clips and slots
python -m cad.harness               # the servo buses' lead lengths
pytest -q tests
MUJOCO_GL=egl python tools/render_robot.py   # MuJoCo renders; MUJOCO_GL=egl without a display
python tools/render_robot.py --scene scenes   # the renders above: scenes for tools/render_isaac.py
MUJOCO_GL=egl python tools/render_assembly.py   # a picture of each build step (docs/assembly.md)
```

The stress check is not in CI (it takes minutes per part and up to about 200 GB of memory, so
run it a part at a time): `pip install -e ".[cad,fea]"`, then `python -m cad.fea --link <link>`,
and the torso with `--size 3`.

CI (`.github/workflows/ci.yml`) runs `tools/check_all.sh` on every push and pull request; the
website is built and deployed by `.github/workflows/pages.yml`.

## Build status

Nothing here is ready to build from yet. What exists, and what a builder would still need:

| Area | Status |
|---|---|
| Frame | every part drawn in code-CAD round the servo as built (Feetech's drawings: `cad/sts.py`), with its fasteners, snap hooks and cable slots, and every screw and insert drawn in place; STL per part, laid for printing; each limb clear through every joint's range against itself and the body it hangs from, the hardware and the servos' plugs included (`python -m cad.check`; one leg against the other is left to the simulators' collisions), and stress-checked (`python -m cad.fea`); the servo's heights off its drawing and its plugs' reach are to measure first |
| Printed parts | STL; materials and print orientation in [assembly](docs/assembly.md); no slicer profiles |
| Electronics | power topology and bus layout in `description/robot.yaml`; the power wiring in [electrical/README.md](electrical/README.md); servo bus chains and lead lengths (`python -m cad.harness`); no power board layout |
| Battery | parts chosen (a 3S pack and a separate 3S BMS board); not built |
| Servo model | from datasheets and BAM's STS3215 figures; to be fitted on the bench (phase 2) |
| Software on the robot | not written yet (phase 2) |

## Licences

Copyright 2026 The Marvin Bot contributors.

| Path | Licence |
|---|---|
| `cad/` (part generators), `description/` (robot description, URDF), `electrical/`, `bom/` | [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt) (hardware) |
| Everything else: `tools/`, `sim/`, `robot/`, `bench/`, `tests/`, `site/` (the website), the documentation and media | [Apache-2.0](LICENSE) |
| The website's 3-D model data (generated from `description/` and `cad/` when the site is built) | [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt) |
| Portions of `sim/isaaclab/` marked in their headers | also BSD-3-Clause, © The Isaac Lab Project Developers ([text](LICENSES/BSD-3-Clause-IsaacLab.txt)) |

[NOTICE](NOTICE) lists the third-party material and the hardware licence's source location. Vendor CAD models and motion data are not redistributed here; see [CONTRIBUTING.md](CONTRIBUTING.md). Credits for the projects and products this design learns from are in [ACKNOWLEDGMENTS.md](ACKNOWLEDGMENTS.md). Everything is provided as is, without warranty, as these licences state.

## Safety

Even a small robot on a lithium battery can hurt people or start a fire. Read [docs/safety.md](docs/safety.md) before powering any servo. Report safety or security issues privately, as described in [SECURITY.md](SECURITY.md).

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md). Everyone taking part is expected to follow the [code of conduct](CODE_OF_CONDUCT.md).
