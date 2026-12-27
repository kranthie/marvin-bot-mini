---
title: Getting started
description: Explore the robot, wiring and simulated skills in your browser, then run the project checks locally.
---

Marvin Bot Mini is in **phase 1**. You can explore the simulated robot in your browser
without installing any tools or buying parts.

- [Inspect the 3-D model](/marvin-bot-mini/model/). Remove the covers, highlight the servos or pose individual joints.
- [Open the 3D assembly guide](/marvin-bot-mini/build/guide/). Rehearse the unpowered knee and torso trials, then inspect the 18 full-frame drawings in 3D.
- [Trace the wiring](/marvin-bot-mini/model/#view=wiring). Compare the modeled cable paths with the [assembly guide](/marvin-bot-mini/build/assembly/#wiring).
- [Choose a skill](/marvin-bot-mini/simulation/skills/#skill-index). Compare a human motion, the robot target and the assisted replay side by side. Try the [squat](/marvin-bot-mini/simulation/skills/#skill-squat) or [pick-up](/marvin-bot-mini/simulation/skills/#skill-pick-up).

:::caution[Hold the standard print run and powered assembly]
The [assembly audit](/marvin-bot-mini/build/readiness/) found 21 trapped servo cases.
Check the [safety notes](/marvin-bot-mini/build/safety/) and measure the actual servos
before trying the [unpowered knee set](/marvin-bot-mini/build/fit-kit/).
The robot has only been tested in simulation.
:::

## 1. Get the code and run the checks

You need Git and Python 3.10 or later. The example uses Python 3.12, the same version
as continuous integration. The checks run on a CPU. Training the walking and tracking
policies requires an NVIDIA GPU, Isaac Lab and ProtoMotions.

```bash
git clone https://github.com/kranthie/marvin-bot-mini.git
cd marvin-bot-mini
python3.12 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev,cad,sim]"
tools/check_all.sh          # every check CI runs, in CI's order
```

`check_all.sh` lints the code, runs the tests and checks that the CAD, robot description,
bill of materials and URDF agree. MuJoCo checks servo loads during standing, squatting,
supported push-up and sit-up poses, and a rise from a crouch. The robot still needs to
learn [how to get up from the floor](/marvin-bot-mini/simulation/isaac-lab/#getting-up).

## 2. Render the robot locally

```bash
python -m cad.build                          # local meshes and tracked description/cad_model.yaml
MUJOCO_GL=egl python tools/render_robot.py   # MuJoCo renders in outputs/renders/
```

Reframe is the default model. The [design review](/marvin-bot-mini/reframe/) includes
the studio renders, material choices, simulation results and first fit checks.
You can run the checks and preview the robot without training a policy. To reproduce
the learned motions, follow the [walking](/marvin-bot-mini/simulation/isaac-lab/)
or [motion tracking](/marvin-bot-mini/simulation/motion-tracking/) instructions.
Trained policies and motion data are separate from the repository.

## 3. Find your way around

| If you want to… | Read |
|---|---|
| understand the project in ten minutes | the [overview](/marvin-bot-mini/overview/) |
| know what is planned and what is done | the [plan](/marvin-bot-mini/plan/) and the [roadmap](/marvin-bot-mini/roadmap/) |
| know why something is the way it is | the [decision log](/marvin-bot-mini/decisions/), newest first |
| check tracking accuracy and clearance across all skills | the [precision replay results](/marvin-bot-mini/simulation/precision/#full-library-results) |
| understand electrical connections | the [power and wiring guide](/marvin-bot-mini/build/power/) |
| train or check the walking policies | [walking in Isaac Lab](/marvin-bot-mini/simulation/isaac-lab/) |
| work on motion tracking | the [motion tracking pipeline](/marvin-bot-mini/simulation/motion-tracking/) |
| price or buy parts | the [bill of materials](/marvin-bot-mini/build/bom/) |
| track orders and deliveries | the [parts checklist](/marvin-bot-mini/build/checklist/) |
| learn humanoid robotics from first principles | [Marvin Bot's interactive guide](https://kranthie.github.io/marvin-bot/guide/) |
| contribute | [contributing](/marvin-bot-mini/project/contributing/) and the [code of conduct](/marvin-bot-mini/project/code-of-conduct/) |

## How the repository is organised

`description/robot.yaml` is the single source of truth for the joints, ranges, sizes, servos, buses
and power. The code-CAD in `cad/` builds the printed parts, `tools/build_urdf.py` generates the robot
model (URDF) that the simulators use, and the checks keep everything consistent. The
[documentation index](/marvin-bot-mini/glossary/) lists every document, with a short glossary.

## Building this site

The site lives in `site/` and is built with [Astro Starlight](https://starlight.astro.build). Its
pages are copied from the repository's Markdown at build time. Use **Edit source on GitHub** to find
each source file. The [site README](https://github.com/kranthie/marvin-bot-mini/blob/main/site/README.md)
explains how to preview it locally.
