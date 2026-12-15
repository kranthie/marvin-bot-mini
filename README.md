# Marvin Bot Mini

[![CI](https://github.com/kranthie/marvin-bot-mini/actions/workflows/ci.yml/badge.svg)](https://github.com/kranthie/marvin-bot-mini/actions/workflows/ci.yml) ![Software: Apache-2.0](https://img.shields.io/badge/software-Apache--2.0-blue) ![Hardware: CERN-OHL-S-2.0](https://img.shields.io/badge/hardware-CERN--OHL--S--2.0-blue) ![Stage: simulation](https://img.shields.io/badge/stage-simulation%20only-orange)

Marvin Bot Mini is a 620 mm open humanoid with 27 Feetech servos. **Reframe is the
default design.** Its white panels clip onto a black frame, leaving the pelvis and
hip brackets exposed. The raised waist gives the thighs room to fold. The estimated
mass with covers is **4.213 kg**, about 87 g below the 4.3 kg limit.

[Explore the 3D model](https://kranthie.github.io/marvin-bot-mini/model/) ·
[Review the design](docs/reframe.md) · [Check the fit](docs/assembly.md#before-printing) ·
[Track your parts](bom/README.md#track-your-build)

**Hold the standard frame print run and powered assembly.** The [build audit](docs/build-readiness.md)
found that 21 of 27 servo cases cannot enter their one-piece mounts. The experimental
mounts clear the individual insertions and [six torso screws](docs/assembly.md#torso-fit-trial)
in CAD. Their strength depends on how the servos fit. Measure the actual parts before
trying the [unpowered knee set](docs/fit-kit.md). The [purchase list](bom/bom.xlsx) is unchanged.

**Start here:** this README, then [docs/plan.md](docs/plan.md) (phases), [docs/roadmap.md](docs/roadmap.md) (where things stand), [docs/decisions.md](docs/decisions.md) (why things are the way they are) and the [glossary](docs/README.md#glossary). To try it: `pip install -e ".[dev,sim,cad]" && tools/check_all.sh`.

> [!WARNING]
> **Work in progress, not yet built or tested on hardware.** The designs, policies and scripts
> here are shared for reference, research and learning, and have only run in simulation. Even a
> 4 kg robot on a lithium battery can pinch fingers, fall onto things or start a battery fire.
> Build or power any part of it only at your own risk, following [docs/safety.md](docs/safety.md):
> everything is provided as is, without warranty, under the licences below. Report safety issues
> privately ([SECURITY.md](SECURITY.md)).

![Mini with the Max V2 style panels, front and rear three-quarter views](docs/media/reframe.png)

<sub>CAD assembly with 10° shoulder roll and the optional two-colour prints. The visor brow and
chest stripe use white and black PETG from the kit. Both are passive. See the
[front, side and rear views](docs/media/robot.png), [bare black frame](docs/media/reframe-frame.png), [head and chest](docs/media/reframe-detail.png), [open hips and wrists](docs/media/reframe-hips.png)
and [printing options](docs/assembly.md#printing).</sub>

## In simulation

[Watch Reframe perform a deep squat](docs/media/deep-squat.webp) and
[review the measurements](docs/reframe.md#motion-tests). Its slow balance test reaches
136 mm pelvis height. The assisted replay of the human squat reaches 134 mm.

![Current Mini in the slow, balanced squat test](docs/media/deep-squat.webp)

### Skill library on Reframe

The [30 skills](docs/skills.md) use the original Mini’s targets. Both robot panels
use the current 4.213 kg model with the hips exposed. From left to right, each
animation shows the Kimodo human motion, the robot target and the simulated replay.

![Walking from the human source to the robot target and assisted replay](docs/media/skills/walk.webp)

<details>
<summary>See the squat, pick-up, bow and kick</summary>

**Squat**

![Squat from the human source to the robot target and assisted replay](docs/media/skills/squat.webp)

**Pick-up**

![Pick-up from the human source to the robot target and assisted replay](docs/media/skills/pick_up.webp)

**Bowing**

![Bowing from the human source to the robot target and assisted replay](docs/media/skills/bow.webp)

**Kicking**

![Kicking from the human source to the robot target and assisted replay](docs/media/skills/kick.webp)

</details>

The white robot uses the v8b policy for 28 clips and a two-foot stance controller for
the squat and pick-up. Both deep motions reach within 2 mm of the target pelvis height.
All 30 stay upright. The [CAD replay check](docs/skills.md#hand-clearance-in-the-replay)
found at least 6.35 mm between the selected hand and hip parts at nominal voltage.
The manipulation clips use no objects or payloads. See the [motion tests](docs/reframe.md#will-the-existing-policies-work)
and [training and rendering pipeline](sim/motion/README.md).

[Optional precision replay](docs/precision.md) reduces the number of skills
with sustained tracking errors from 27 to 13 in the nominal test. It also
clears the rebuilt left sidestep. Some walking errors remain, so the gallery
still shows the original assisted replay.

### Lifting a free object

In a separate [tabletop simulation](docs/skills.md#tabletop-pick-up), the existing
right pincer lifted a 12 g block 60 mm and held it for the last second.
All 290 intended lifts passed the lift and clearance checks. Two deliberate
misses failed to lift as expected. The smallest rigid gap was 0.58 mm. The
grasp uses joint encoders and a simulated pelvis IMU. The robot cannot see the block.

| Whole robot | Pincer detail |
|---|---|
| ![Tabletop lift with the covered robot](docs/media/table-pickup.webp) | ![Fingers closing and lifting the orange block](docs/media/table-grasp.webp) |

### Walking and strength checks

![Calibrated flat v9c walking on Reframe with the covers, including turns and a sidestep](docs/media/flat_walk.webp)

The separate walking policy passed [28 MuJoCo trials](docs/reframe.md#will-the-existing-policies-work)
on the bare and covered frame at three battery voltages. The animation shows the nominal
11.1 V run with a 10 ms command delay. See [walking policy training](sim/isaaclab/README.md).

| Squat | Rising from a crouch |
|---|---|
| ![Squat](docs/media/squat.webp) | ![Rising from a crouch](docs/media/crouch-rise.webp) |

| Sitting up on the hands | Push-up |
|---|---|
| ![Sitting up](docs/media/sit-up.webp) | ![Push-up](docs/media/push-up.webp) |

<sub>Four scripted [torque checks](sim/mujoco/check_torques.py) on the covered robot
at 10.5 V, rendered in Isaac Sim. These use different commands from the learned skills.</sub>

## Goals

- Walk, turn and stop on flat ground; recover from light pushes; get up after a fall, face up and face down.
- Play skills learned by tracking human motion (gestures, squats, a kick, a dance), with Marvin Bot's pipeline: text-to-motion with Kimodo, retargeting, a ProtoMotions tracker.
- See with a head camera: walk to and kick a ball, follow a person or a tag.
- Run its policies onboard on the Orin Nano at 50 Hz; train on a desktop GPU.
- Stay cheap and quick to build: about $1.8k in parts (`bom/bom.xlsx`, totalled by `tools/bom/summary.py`), a desktop 3D printer and no machining.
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
| Height, mass | 620 mm, 3.859 kg bare, 4.213 kg with the clip-on shells (`tools/check_description.py`; the printed parts from the CAD, the servos weighed, the computer from its datasheet, the other bought parts estimates); 3.6 kg target, 4.3 kg limit |
| Joints | 6 per leg (hip roll, pitch and yaw, knee, ankle pitch and roll), 6 per arm (shoulder pitch, roll and yaw, elbow, wrist yaw, a one-servo pincer), waist yaw, 2 neck; Marvin Bot's joint names |
| Servos | Feetech STS3250 (4.9 N·m stall) on the legs and shoulder pitch, STS3215 12 V (2.9 N·m stall) on the rest of the arms, the wrists, grippers, waist and neck; magnetic 12-bit encoders, position control |
| Buses | three Feetech serial buses at 1 Mbit/s (each leg, the upper body), 50 Hz control |
| Compute | Jetson Orin Nano Super 8 GB onboard: control loop, policies, light vision; desktop GPU for training |
| Sensing | pelvis IMU, wide-angle head camera, the servos' position, load, voltage and temperature |
| Power | 3S Li-ion, 3.3 Ah (37 Wh), straight to the 12 V servos through a fuse and the e-stop relay; a boost regulator for the computer ([electrical/README.md](electrical/README.md)) |
| Frame | Black PAHT-CF for the legs, pelvis, torso and shoulder yokes. Black PETG for the shoulder brackets, arms, neck and head. The servos carry each joint on a sleeve and horn plate, with a second horn for the higher loads. The PETG shells clip and screw on. |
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
               the original print list. Generate the current list with python -m cad.export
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
python -m cad.export                # slicer STLs and workbook copy in outputs/reframe/
python sim/mujoco/check_torques.py  # held poses on the servo model, against the torque rule
python sim/mujoco/check_symmetry.py # the training's left-right mirror rule against the model
python -m cad.check                 # check sampled poses for part, shell and screw interference
python -m cad.harness --check       # verify the fitted routes against the available leads
python -m cad.harness               # the servo buses' lead lengths
pytest -q tests
MUJOCO_GL=egl python tools/render_robot.py   # MuJoCo previews in outputs/renders/
python tools/render_robot.py --scene outputs/scenes --two-colour   # for tools/render_isaac.py
MUJOCO_GL=egl python tools/render_assembly.py   # build steps in outputs/renders/
```

The stress check is not in CI (it takes minutes per part and up to about 200 GB of memory, so
run it a part at a time): `pip install -e ".[cad,fea]"`, then `python -m cad.fea --link <link>`,
and the torso with `--size 3`.

CI (`.github/workflows/ci.yml`) runs `tools/check_all.sh` on every push and pull request; the
website is built and deployed by `.github/workflows/pages.yml`.

## Build status

This is a simulation prototype. First fit checks, structural testing and bench calibration are still outstanding.

| Area | Status |
|---|---|
| Frame | Generated from the servo drawings. See [clearance, strength and fit checks](docs/reframe.md) for the limits of the simulations and outstanding bench work. |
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
