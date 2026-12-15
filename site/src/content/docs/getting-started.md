---
title: Getting started
description: Clone the repository, run the checks, build the robot model and find your way around the documentation.
---

Marvin Bot Mini is in **phase 1: the robot exists only in simulation**. Everything here runs on an
ordinary computer; nothing needs hardware. Training the walking and tracking policies needs an
NVIDIA GPU, Isaac Lab and ProtoMotions, but the checks below do not.

:::caution[Not built or tested on hardware]
The designs, policies and scripts have only run in simulation. Even a 4 kg robot can pinch, fall
onto things or damage its battery. Read the [safety notes](/marvin-bot-mini/build/safety/) before
powering any part of it.
:::

## 1. Get the code and run the checks

You need Git and Python 3.10 or later (continuous integration uses 3.12).

```bash
git clone https://github.com/kranthie/marvin-bot-mini.git
cd marvin-bot-mini
python3.12 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev,cad,sim]"
tools/check_all.sh          # every check CI runs, in CI's order
```

`check_all.sh` lints the code, runs the unit tests, checks the code-CAD, the description, the bill
of materials and the URDF against each other, and holds the robot through standing, squatting and
getting up in MuJoCo with its servos modelled.

## 2. Look at the robot

```bash
python -m cad.build                          # part meshes and masses (git-ignored outputs)
MUJOCO_GL=egl python tools/render_robot.py   # MuJoCo renders in outputs/renders/
```

Or open the [3-D model](/marvin-bot-mini/model/) in your browser: it is generated from the same
files, and you can X-ray the servos, follow the assembly order and play scripted poses.

Reframe is the default model. The [design review](/marvin-bot-mini/reframe/) includes
the studio renders, material choices, simulation results and first fit checks.
**Hold the standard frame print run.** The [assembly audit](/marvin-bot-mini/build/readiness/)
found 21 trapped servo cases. Check the actual servo dimensions before trying
the [unpowered knee set](/marvin-bot-mini/build/fit-kit/).

## 3. Find your way around

| If you want to… | Read |
|---|---|
| understand the project in ten minutes | the [overview](/marvin-bot-mini/overview/) |
| know what is planned and what is done | the [plan](/marvin-bot-mini/plan/) and the [roadmap](/marvin-bot-mini/roadmap/) |
| know why something is the way it is | the [decision log](/marvin-bot-mini/decisions/), newest first |
| compare Reframe targets with the trained controller’s replay | the [skills page](/marvin-bot-mini/simulation/skills/) |
| train or check the walking policies | [walking in Isaac Lab](/marvin-bot-mini/simulation/isaac-lab/) |
| work on motion tracking | the [motion tracking pipeline](/marvin-bot-mini/simulation/motion-tracking/) |
| price or buy parts | the [bill of materials](/marvin-bot-mini/build/bom/) |
| learn humanoid robotics from first principles | [Marvin Bot's interactive guide](https://kranthie.github.io/marvin-bot/guide/) |
| contribute | [contributing](/marvin-bot-mini/project/contributing/) and the [code of conduct](/marvin-bot-mini/project/code-of-conduct/) |

## How the repository is organised

`description/robot.yaml` is the single source of truth for the joints, ranges, sizes, servos, buses
and power. The code-CAD in `cad/` builds the printed parts, `tools/build_urdf.py` generates the robot
model (URDF) that the simulators use, and the checks keep everything consistent. The
[documentation index](/marvin-bot-mini/glossary/) lists every document, with a short glossary.

## Building this site

The site lives in `site/` and is built with [Astro Starlight](https://starlight.astro.build). Its
pages are copied from the repository's Markdown at build time, so edit the Markdown files, not the
site. `site/README.md` explains how to preview it locally.
