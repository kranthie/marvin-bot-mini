# Reframe · a new frame for the same Mini kit

**Prototype for a first fit check.** The biggest geometric constraint in the original Mini was
the space between the belly and the thighs during deep flexion. Moving the waist pivot gives
the servo cases room too. The cost is a higher centre of mass. The main remaining motion
problem is squat depth under the existing controller.

![Reframe assembly with the frame exposed, then front and rear views with covers](media/reframe.png)

## What changes

The comparison uses the original Mini at `f6feb47`. Masses include the battery and estimates
for the harness and bought hardware. The centre of mass uses the covered URDF standing at
zero joint angles with the soles on the floor.

| Measure | Original | Reframe |
|---|---:|---:|
| Waist yaw axis relative to the pelvis, forward / up | 0 / 45 mm | −8 / 59 mm |
| Hip spacing and thigh / shin lengths | 90 and 120 / 120 mm | unchanged |
| Shoulder pitch above floor | 480 mm | 494 mm |
| Sole footprint | 100 × 55 mm | 100 × 60 mm |
| Bare mass | 3.880 kg | 3.857 kg |
| Covers | 346 g | 272 g |
| Running mass | 4.226 kg | 4.129 kg |
| Margin to 4.3 kg limit | 74 g | 171 g |
| Centre of mass above floor | 317 mm | 324 mm |
| Centre of mass behind pelvis origin | 1.3 mm | 6.1 mm |

The standing assembly is about **611 mm tall** including the screw heads. It still exceeds
the 3.6 kg bare target by about 257 g. Weigh a printed set and the bought parts before
relying on the 171 g margin.

- **Pelvis and waist.** A crossmember and paired side webs carry the raised waist. A continuous
  flange joins the servo tabs while preserving screw engagement. The new hip opening, swept
  underside of the belly and latch recess make space for the folding legs. The IMU moves aft
  with the mounting wall. MuJoCo and Isaac Lab read its location from the mass layout.
- **Torso.** The computer enters from the front. The rear window exposes the power board,
  adapters and switch. The model now leaves a straight 5 mm diameter tool path to all 20
  computer and board screw axes. Fit the detached switch contact block first, then the upper
  and lower boards, then the switch base. See the [bay sequence](assembly.md#build-order).
  The header rows are nine perfboard pitches apart. The tightest modeled gap to a fuse
  holder is only 0.12 mm. Real component footprints, connectors and the latch need a dry fit.
- **Legs and feet.** The shins have diagonal windows. Wider soles add 2.5 mm of support
  on each side. The foot has a tapered bridge, reinforced heel webs and a slotted TPU pad.
  A preliminary simulation held the old inertias fixed and tried widths of 55, 58, 60, 62
  and 64 mm. At 64 mm the right sidestep reached only 0.05 m/s against a 0.10 m/s command.
  The 60 mm version passed that trial and leaves more room between the feet than 62 mm.
- **Covers and head.** Vented arm and leg covers, a shorter camera housing and a recessed
  dark visor use the existing mounts and materials. Verify the camera view with the actual
  lens. Ventilation and cooling performance remain unmeasured.

## Same purchase list

The [purchase workbook](../bom/bom.xlsx) is unchanged. It still has 34 lines. The assignment
is 14 STS3250s and 13 STS3215-C018s, with the same IDs, three buses, joint limits, controller,
sensors, pack, fasteners and materials. The [print comparison](../description/print_changes.csv)
lists changes in rounded dimensions or weight. A matching size alone cannot establish that
an old part will fit. Use a complete set from one revision.

| Print stock | Estimated material in finished parts | BOM stock |
|---|---:|---:|
| White PETG | 723 g | 2,000 g |
| Black PETG | 97 g | 500 g |
| Nylon–carbon | 537 g | 1,000 g |
| TPU, including four finger pads | 25 g | 500 g |

These estimates exclude supports, purging and failed prints. The per-part hardware counts
match the original CAD for all 62 parts. The print export also checks that every part keeps
its quantity, material and process. It reopens each binary STL to check for a closed volume,
degenerate triangles, volume drift above 5 parts per million or a bounds change above 0.001 mm.

The [local checklist](../bom/README.md) shares purchase progress with the original Mini.
Reframe has its own check marks for printed parts. The original marks remain in the same
ignored local JSON file. The generated print workbook is disposable.

The first leg leads need about 269 mm on the left and 279 mm on the right including loops.
The leg adapters sit at different heights. The harness estimate allows for the 9 mm socket
offset, the distance to the power board terminals and the different starting points of the
two arm leads. The five 300 mm and five 400 mm leads in the kit cover the longer runs.
The included 215 mm leads cover the other 17. The [wiring table](assembly.md#wiring)
lists the remaining cable allowances. These are centreline estimates with loops. Check
both legs, the IMU cable and the camera ribbon through the full motion before trimming
or securing anything.

## Motion tests

### Can the legs reach the poses?

The original printed thigh and torso exceeded 0.05 cm³ of overlap in 74 of 285 squat
frames and 46 of 285 pick-up frames. On Reframe, the clearance check includes the
printed parts, covers, servo cases, modeled hardware and computer envelope on the
thigh and torso links. It uses the original target joint angles to make the comparison.

| Test | Samples | Below 2 mm | Closest pair on Reframe |
|---|---:|---:|---|
| Neutral hip pitch from −30° to 120° | 151 | 0 | Hip yaw servo to torso, 4.30 mm |
| Squat | 285 | 0 | Right hip yaw servo to torso, 3.07 mm at frame 85 |
| Pick-up | 285 | 0 | Left hip yaw servo to torso, 5.32 mm at frame 84 |
| Other 28 skills | 7,890 | 0 | At least 10 mm, the search limit |

Frame indices start at zero. The 8,460 motion samples and the neutral sweep test a specific
interface. They do not prove clearance between every pair of links or between samples.
Flexible wires, tolerances and deformation are outside this check. The separate CAD check
found no interference above its tolerances in 75 poses. A separate MuJoCo check of the
covered collision shapes found no penetrating self-contacts in the 8,460 target frames.
The regression tests include the neutral sweep and a deliberately obstructed pose to
verify detection on both sides. Reframe also checks each cover against the prints on
its own link with a tighter 0.3 mm³ volume tolerance. This exposed small interferences
at the girdle latch, the toe cap and the shoulder openings that the 50 mm³ general
tolerance missed. The corresponding surfaces have been relieved.

### Will the existing policies work?

- **Walking.** The calibrated v9c policy passed 28 all-direction MuJoCo trials with the
  servo model. Both covered and bare variants ran at 10.5 V / 20 ms, 11.1 V / 10 ms and
  12.6 V / 5 ms. Seeds 0, 3, 4 and 5 ran at every setting, with 1 and 2 added at nominal
  voltage. The low-voltage trials included a 0.30 m/s fast command. These are simulation
  checks with the existing policy, without retraining.
- **Strength in motion.** The standing, squat, push-up, sit-up and crouch-rise checks
  confirmed the intended floor contacts and passed the torque rule at 10.5 V in both
  configurations. The scripted squat here is separate from tracking a human reference.
- **Skills.** In the covered v8b replay all 30 clips stayed upright and within the coarse
  20 cm tracking bound. This masks a substantial depth error. The squat target reaches
  133 mm pelvis height and the robot reaches 240 mm. Pick-up reaches 248 mm against a
  140 mm target. Both frames come within 1 mm of each other at these minima using the same
  weights and original target library.

### How deep can it squat under servo control?

![The covered Reframe model performs a slow squat to 130 degrees knee command and stands up again](media/deep-squat.webp)

A separate MuJoCo test moves through 21 balanced poses and back, with a 130° knee
command at the bottom. The shoulders are relaxed. Both feet have to carry load, the
pelvis has to stay at or below 145 mm for a continuous quarter second, and the robot
has to stand back up. The check also rejects penetrating self-contacts and joint travel
beyond 0.01° of numerical tolerance.

| At 10.5 V | Bare | With covers |
|---|---:|---:|
| Lowest pelvis height | 136.5 mm | 136.1 mm |
| Continuous time at or below 145 mm | 0.454 s | 0.466 s |
| Smallest remaining knee travel | 1.73° | 1.52° |
| Final pelvis height | 285 mm | 285 mm |

The covered model used at most 64% of the project's peak torque allowance and 71% of
rated torque over the cycle by RMS. At 30 ms intervals the installed thigh and torso
geometry had at least 8.89 mm between them on the covered run. The deeper motion is
possible along this slow, symmetric path. The human clip asks for a different arm pose,
balance and timing, so this test cannot establish that the controller can follow it.

The next training experiment should rebuild the body targets from the new pivot, screen
joint travel and support contacts, then train on short windows around the lowest poses.
Score pelvis depth and duration near the bottom separately from the upright check. Retain
the other 28 clips and the walking trials as regression tests.

## Structural screening

The project compares smoothed von Mises stress with an assumed 25 MPa yield strength and
a target safety factor of 2.2. The first raised waist scored 1.6 and the first wider foot
2.1 under the landing case. Joining the waist tabs and reinforcing the heel increased the
margin in the development solves.

| Part | Nominal mesh | Worst case | Modeled factor |
|---|---:|---|---:|
| Pelvis | 2 mm | Landing | 2.8 |
| Foot | 1.5 mm | Landing | 2.8 |
| Shin | 1.5 mm | Ankle pitch torque | 2.7 |
| Torso, later routing trial | 3 mm | Shoulder stall | 2.38 |

The original torso reached 3.1 in the 3 mm comparison. The first lighter torso reached
2.64 at the original 4.23 kg load. With revised anchor locations and a new mesh at
4.125 kg, the lowest factor was 2.38, at the front floor rim beside the left port opening.
The smoothed stress there was 10.51 MPa and the unsmoothed peak was 14.89 MPa.
The neck stall case had a higher local peak of 23.25 MPa before smoothing. The project
uses smoothed stress for its threshold. The rim and the neck mount deserve closer
mesh and physical checks given the small reserve at individual corners.

These screens predate the last clip and latch adjustments. Repeat with the final geometry
and measured masses before fabrication. A full qualification would also require
mesh convergence, print-specific strength data, checks of the hardware and physical tests.

## Reproduce the checks

From the repository root with the development, CAD and simulation extras installed, run

```sh
python -m cad.build
python tools/build_urdf.py
python -m cad.export
tools/check_all.sh
python -m cad.check_thigh_clearance --sweep --installed --min-gap-mm 2
python -m cad.harness
python sim/mujoco/check_torques.py --case deep-squat --covers
MUJOCO_GL=egl python tools/render_robot.py --case deep-squat
```

The exports go to `outputs/reframe/stl/` and `outputs/reframe/reframe.xlsx`. There are
63 distinct STLs. Print four copies of the finger pad. The CAD build regenerates the
shared simulation meshes, so rerun it after switching between frame revisions.
After changing the layout, run `python -m cad.wiring` before rebuilding.

With local motion clips, the walking export and the optional FEA dependencies, examples are

```sh
python -m cad.check_thigh_clearance --installed --min-gap-mm 2 "$CLIPS"/*_retargeted.npz
python sim/mujoco/check_policy.py "$WALK" --all-directions --covers --voltage 10.5 --delay-ms 20 --fast 0.3
python -m cad.fea --link pelvis --size 2 --where --check
python -m cad.fea --link left_foot_link --size 1.5 --where --check
```

See [motion replay](../sim/motion/README.md) for the policy and reference inputs.

### Offline 3D comparison

With the new meshes built, use the same Python environment to build the original revision
in a temporary directory. This keeps the two sets of meshes separate.

```sh
base=$(mktemp -d)
git archive f6feb47 cad description tools | tar -x -C "$base"
(cd "$base" && python -m cad.build)
python tools/compare_frames.py "$base/description"
```

Open `outputs/reframe/compare.html` locally. Drag either model, switch the covers on and
off and select **Hip detail**. The viewer measures only the printed parts. At 120° the
original has 300 mm³ of overlap between the worst pair with covers fitted. The new frame
has a 4.77 mm gap. Including the servo reduces this to 4.30 mm in the neutral sweep above.

## What to prototype first

1. Check the [servo dimensions](assembly.md#before-printing) against the actual parts and
   test a single sleeve, both horn plates and the insert fit. Start with
   `left_thigh.stl` and `left_shin.stl` for the two sides of the knee joint. These are
   full-size parts from the kit that can go into the build if the fits check out.
2. Fit one hip, its thigh, the waist and the belly with the power disconnected. Check the
   latch, the 120° fold, the plugs and the service loops together. Actual clearances take
   priority over the nominal 3.07 mm minimum.
3. Dry-fit the rear bay, including the real switch, board hardware, header and fuse access,
   the disconnected pack and all connectors. Verify that the power components and their
   wiring fit before committing to a layout.
4. Weigh the subassemblies, check the sole contact and camera view, and repeat the load
   checks. Follow the [safety plan](safety.md) for bench work before any powered motion.

The prototype has no physical validation. Resolve the fit, load, electrical and servo calibration
questions before treating this as a build release.
