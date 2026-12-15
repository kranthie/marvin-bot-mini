# Reframe · the default Mini frame

**Hold standard prints.** The one-piece sleeves trap 21 servo cases.
Use the [unpowered knee trial](fit-kit.md) after measuring the servos.

The biggest geometric constraint in the original Mini was
the space between the belly and the thighs during deep flexion. Moving the waist pivot gives
the servo cases room too. The cost is a higher centre of mass. The assisted controller
now reaches the target squat and pick-up depths in simulation. Review
[tool access, wiring and open build checks](build-readiness.md) before printing.

![Reframe with the Max V2 style covers, front and rear](media/reframe.png)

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
| Bare mass | 3.880 kg | 3.859 kg |
| Covers | 346 g | 354 g |
| Running mass | 4.226 kg | 4.213 kg |
| Margin to 4.3 kg limit | 74 g | 87 g |
| Centre of mass above floor | 317 mm | 323 mm |
| Centre of mass behind pelvis origin | 1.3 mm | 6.0 mm |

The standing assembly is about **620 mm tall** including the screw heads. It still exceeds
the 3.6 kg bare target by about 259 g. Weigh a printed set and the bought parts before
relying on the 87 g margin.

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
- **Covers and head.** The Max V2 family resemblance comes from the rounded rectangular
  face, raised brow, matching chest bar, angled waist seam, joint rings and tapered calf
  shields. The camera and grippers stay in place. The shoulders, elbows and knees keep
  openings for their swept motion. The dark rear waist panel carries the only grille.

![Detail of the recessed camera, printed brow, shoulder rings and chest stripe](media/reframe-detail.png)

![Open black pelvis and hip brackets between the two wrist cuffs](media/reframe-hips.png)

The white thigh covers end below the exposed black hip brackets. The centre belt,
two hip pods and their mounting features have been removed. The black abdomen panels
stay on the torso. On each wrist the forearm cuff wraps the motor and a shorter cuff
rotates with the palm. The inner openings give the gripper leads room to flex.

Compared with the earlier Reframe at `10de28f`, the covers add about 82 g and the crown
is 9 mm higher. The two-tone render shows the optional colour regions. The bars have no
LEDs or electrical connections. The ordinary STLs keep the full outer geometry in a single
material per print. See [printing options](assembly.md#printing).

The opening clears a 100° geometric cone from the camera plate in CAD. Actual lens framing
still needs a check. Measure computer and servo temperatures in the new covers. The rear
grille and open joint areas have no measured cooling performance yet.

## Black frame

![Bare black frame showing the battery and rear service bay](media/reframe-frame.png)

The black PAHT-CF spool covers the load path from the feet through the pelvis and
torso to both shoulder yokes. Each yoke has two tapered ribs beside the horn screws
and a straight cable path across the back. The torso slots now fit the full thickness
of the two battery straps with 0.3 mm clearance per side.

The shoulder brackets, upper arms, forearms, palms, jaws, neck yoke and camera frame
use black PETG. The forearm webs have rounded corners. The moving finger has a wider
bridge and a gusset at the horn. A taper clears the exposed hip bracket at full wrist rotation.
Both fingers have flat seats for the existing 12 × 14 × 1 mm TPU pads. See the
[grip load check](#structural-screening) before using the hands.

## Same purchase list

The [purchase workbook](../bom/bom.xlsx) is unchanged. It still has 34 lines. The assignment
is 14 STS3250s and 13 STS3215-C018s, with the same IDs, three buses, joint travel, controller weights,
sensors, pack, fasteners and filament stock. The gripper torque and speed limits in
the simulation have changed. The [print comparison](../description/print_changes.csv)
lists changes in material, rounded dimensions or weight. A matching size alone cannot establish that
an old part will fit. Use a complete set from one revision.

| Print stock | Estimated material in finished parts | BOM stock |
|---|---:|---:|
| White PETG | 309 g | 2,000 g |
| Black PETG | 353 g | 500 g |
| Black PAHT-CF | 780 g | 1,000 g |
| TPU, including four finger pads | 25 g | 500 g |

These estimates use the single-colour prints and exclude supports, purging and failed prints.
The two-colour option moves about 1.46 g from white to black PETG before purging.
At the CAD densities of 1.20 g/cm³ for nylon-carbon and 1.27 g/cm³ for PETG, an
all-PAHT-CF rigid frame would use about 1.07 kg. The split leaves about 220 g of
PAHT-CF and 147 g of black PETG. Check the sliced total with your filament profiles.

The 59 retained CAD parts retain their hardware counts. The three omitted covers
leave three M2 × 6 screws and three heat-set inserts spare. The print comparison
records the retired parts at quantity zero. The export checks the
part list, quantities, processes, approved filament changes and spool totals.
It reopens each binary STL to check for a closed volume,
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
found no interference above its tolerances in 76 poses. A separate MuJoCo check of the
covered collision shapes found no penetrating self-contacts in the 8,460 target frames.
The regression tests include the neutral sweep and a deliberately obstructed pose to
verify detection on both sides. Reframe also checks each cover against the prints on
its own link with a tighter 0.3 mm³ volume tolerance. This exposed small interferences
at the toe cap and the shoulder openings that the 50 mm³ general
tolerance missed. The corresponding surfaces have been relieved. A finer ankle sweep also found a follower
screw touching the shin at +5.5° pitch. A local relief clears the screw, and the pose is now
in the regular checks. Dry-fit the heel caps and check the screw clearance on the print.

### How close are the wrists and hips?

The 8,460 original target poses leave at least 3 mm between the hand and forearm
covers, palm and jaw and the same side’s pelvis, hip brackets and thigh cover.
The original v8b replay had 238 frames of overlap above 0.001 mm³ in six skills.
With [arm corrections](skills.md#hand-clearance-in-the-replay), the closest approach
at nominal voltage is 6.35 mm between the right jaw and hip roll bracket. The separate
installed thigh check finds 4.50 mm in the squat and 6.15 mm in the pick-up.
The hand check covers printed shapes only. It excludes flexible leads and hardware.

The regression tests also check the rotating jaw at 1° increments from 120° to
150° wrist yaw and the hand cover near the inward shoulder roll limit. The
underlying frame still interferes at extreme combinations such as 120° pitch with 45° roll. Do not combine the individual maxima.
Check the arm swing, gripper lead and hip travel on an unpowered fit-up.

### Will the existing policies work?

- **Walking.** The calibrated v9c policy passed 28 all-direction MuJoCo trials with the
  servo model. Both covered and bare variants ran at 10.5 V / 20 ms, 11.1 V / 10 ms and
  12.6 V / 5 ms. Seeds 0, 3, 4 and 5 ran at every setting, with 1 and 2 added at nominal
  voltage. The low-voltage trials included a 0.30 m/s fast command. These are simulation
  checks with the existing policy, without retraining.
- **Strength in motion.** The standing, squat, push-up, sit-up and crouch-rise checks
  confirmed the intended floor contacts and passed the torque rule at 10.5 V in both
  configurations. The scripted squat here is separate from tracking a human reference.
- **Skills.** The unassisted v8b replay stayed upright on all 30 clips but stopped
  about 11 cm high on both deep bends. In the [gallery](skills.md), a stance
  controller takes over for deep bends with both feet down. It plans the leg
  angles and servo effort, then uses ankle feedback to balance. Pelvis height
  reaches 134.5 mm against a 132.7 mm squat target and 140.5 mm against a 139.8 mm
  pick-up target. The original v8b policy drives the other 28 clips. All 30 use
  the same hand clearance correction, delayed servos and covered model.

### How deep can it squat under servo control?

![The covered Reframe model performs a slow squat to 130 degrees knee command and stands up again](media/deep-squat.webp)

A separate MuJoCo test moves through 21 balanced poses and back, with a 130° knee
command at the bottom. The shoulders are relaxed. Both feet have to carry load, the
pelvis has to stay at or below 145 mm for a continuous quarter second, and the robot
has to stand back up. The check also rejects penetrating self-contacts and joint travel
beyond 0.01° of numerical tolerance.

| At 10.5 V | Bare | With covers |
|---|---:|---:|
| Lowest pelvis height | 136.5 mm | 135.7 mm |
| Continuous time at or below 145 mm | 0.454 s | 0.473 s |
| Smallest remaining knee travel | 1.72° | 1.37° |
| Final pelvis height | 285 mm | 285 mm |

The covered model used at most 65% of the project's peak torque allowance and 73% of
rated torque over the cycle by RMS. At 30 ms intervals the installed thigh and torso
geometry had at least 9.46 mm between them on the covered run. The deeper motion is
possible along this slow, symmetric path. The human clip asks for a different arm pose,
balance and timing, so this test cannot establish that the controller can follow it.

### Rebuilding the targets

The new retargeting calculation uses the shoulder location from the current skeleton.
The 8 mm rearward waist shift reduces the forward correction from 24.4 to 16.4 mm.
The first rebuilt bow made the right palm touch the thigh cover even though the
simulation’s collision boxes cleared. Adding 1.5° to the right shoulder pitch
before servo fitting and balance correction restored 2.58 mm of clearance.

All 8,460 revised target frames passed the 2 mm hand and installed thigh checks.
The minimum thigh-to-torso gaps are 6.07 mm for squat and 8.27 mm for pick-up.
A stationary-foot correction reduces drift in those two references. Even then,
v8b reaches 236 and 241 mm against targets of 138 and 140 mm. Neither replay holds
the requested depth within 10 mm. The [motion pipeline](../sim/motion/README.md)
reports the time at depth and can sample the low portions more often during training.
The gallery keeps the original reference set for comparison.

### Does short retraining help?

The [40-update trial](../sim/motion/README.md#experimental-reframe-training-comparison) reduced
sustained error intervals from 721 to 570 on the rebuilt library. It improved squat
and pick-up depth by about 1 mm each. Both still miss their targets by about 10 cm.

The table counts 50 Hz controller samples where at least one of the 32 hand and
forearm pairs falls below the requested gap or overlaps by more than 0.001 mm³.
Each row has 14,070 samples. In rows marked “On” the optional guard bounds position
requests and adds 2° to the shoulder roll minimum across the commanded pitch motion.
The assisted controller uses the standard coupled limit and steers the whole arm
away from nearby geometry.

| Target set and controller | Command guard | Below 2 mm | Overlap | Clips with overlap |
|---|---|---:|---:|---:|
| Original targets, assisted replay (gallery) | Joint limits and hand clearance | 0 | 0 | 0 |
| Original targets, v8b | Off | 436 | 238 | 6 |
| Rebuilt targets, v8b | Off | 1,146 | 851 | 9 |
| Rebuilt targets, v8b | On | 1,138 | 846 | 9 |
| Rebuilt targets, 40 updates | Off | 1,083 | 683 | 9 |
| Rebuilt targets, 40 updates | On | 1,083 | 682 | 9 |

In the retraining trial the guard kept simulated RMS torque below the rated value on all 30 clips. Without
it, shoulder yaw exceeded that value on drink, pour and carry walk. Increasing the
roll margin to 6° or 8° left 847 overlapping frames with v8b on the rebuilt targets.
Limiting pitch and roll alone cannot account for elbow bend, shoulder yaw or servo lag.

As a separate check, the assisted controller also ran all 30 rebuilt targets at
11.1 V and 10 ms. The minimum hand gap was 6.49 mm and the minimum installed thigh
gap was 6.67 mm at 500 Hz. Squat reached 138.9 mm against 137.7 mm and pick-up
reached 141.3 mm against 140.4 mm. The first stance fit held the left foot’s
starting heading as the rebuilt target turned it. That drove the left hip roll
error to 30.4° for a sustained finding of 1.14 s. Limiting the correction per
leg reduced the peak to 24.1°. Both deep motions passed all six frame checks
on the original and rebuilt sets.

**Default assisted replay still fails the rebuilt foot check.** In the left
sidestep the left sole touches the right toe cover at 6.92 s, with 65 samples
below 2 mm. The [optional precision controller](precision.md) clears the same
sidestep by 8.87 mm. Feedback during the step reduces peak horizontal path
error from 24.83 to 15.14 cm. Keep the original library for the gallery.

Keep the new targets and checkpoint experimental. For the next training run, measure
clearance on the moving robot as well as the target. Include the fingers and hip
brackets in the contact model and score depth and time near the bottom independently
of the upright test.

## Structural screening

These results cover the standard frame. See the [separate mount checks](fit-kit.md#strength-of-the-split-parts)
for the experimental prints. The reinforced shin has local stress peaks
above the assumed yield strength. The thigh falls below target when the
servo housing loses support from the sleeve walls. Keep these parts unpowered.

The project compares smoothed von Mises stress with an assumed 25 MPa yield strength and
a target safety factor of 2.2. These are linear, isotropic estimates. The material model
uses the same assumed yield strength for both rigid filaments.

| Black frame part | Nominal mesh | Load case | Modeled factor |
|---|---:|---|---:|
| Open pelvis | 2.5 mm | Landing, 4.213 kg robot | 2.8 |
| Torso with strap clearance | 3 / 2.5 mm | Shoulder pitch torque | 2.62 / 2.66 |
| Shoulder bracket | 1.5–2.2 mm | Roll torque or hand load | 4.5–5.73 |
| Shoulder yoke | 1.8 mm | Catching a fall, 4.3 kg robot | 2.96 |
| Forearm | 1.8 mm | Wrist torque | 4.62 |
| Fixed finger and palm | 1.5 mm | Blocked grip at full stall | 2.99 |
| Moving jaw | 1.5 / 1.25 mm | Blocked grip at full stall | **2.12 / 1.94** |
| Moving jaw | 1.5 / 1.25 mm | Blocked grip at 60% | 3.6 / 3.3 |

After removing the front cover rail, the pelvis landing case produced 8.9 MPa
smoothed stress and an 18.6 MPa local peak near the waist mount. This screening
result depends on the assumed material properties and mesh resolution.

The grip check loads a 6 mm radius patch at each closed pad centre, 32 mm from
the gripper axis. The moving jaw fell below target at 2.94 N·m. The model now
limits each gripper to 60% of nominal torque and no-load speed (1.764 N·m and
2.83 rad/s at 12 V). These settings are simulation inputs. The physical servos
must be checked separately. The grip check excludes off-centre contact,
an open jaw under load, a full battery at 12.6 V and sustained grip.

**Torso.** The black PAHT-CF torso with the current strap slots reached 9.55 and
9.39 MPa smoothed under shoulder pitch torque on independent 3 and 2.5 mm meshes.
The governing point was on the lower front rim in both runs. A separate 3 mm run
under neck yaw load produced a **25.18 MPa local peak** at a screw tab on the left
shoulder sleeve. There is only 0.11 mm of relief beside that edge. The local peak
in the same area fell to 8.68 and 12.35 MPa on the two detailed reruns. Their largest
unsmoothed neck-load stresses anywhere outside the load and support patches were
14.95 and 16.41 MPa. Inspect the tab, the relief and the neck mount on the print.
The lower repeat values do not establish the strength of that corner.

**Shoulder bracket.** Four usable meshes gave local peaks of 8.87–10.82 MPa. An
earlier 164,704 MPa result could not be reproduced. Its volume mesh was unavailable.
One new mesh contained 109 nearly flat tetrahedra. Another concentrated so many
elements in one small area that smoothing would have needed about 8.94 billion
neighbour pairs. These failures demonstrate a meshing problem but cannot establish
the cause of the historical value. The 1.5 mm check had the lowest modeled factor.
Treat this range as mesh sensitivity and verify the printed joint under load.

The solver rejects collapsed tetrahedra and invalid results. It also rejects smoothing
requests above 100 million neighbour pairs before allocating the cache. Remesh a
rejected part before interpreting its stresses. Use `--where` to see raw peak locations
for every case. A local peak at or above assumed yield produces a warning even if
the smoothed factor passes the project threshold. All these loads use estimates.
Repeat with measured mass and material data.

### Earlier prototype results

The first raised waist scored 1.6 and the first wider foot
2.1 under the landing case. Joining the waist tabs and reinforcing the heel increased the
margin in the development solves.

| Part | Nominal mesh | Worst case | Modeled factor |
|---|---:|---|---:|
| Pelvis | 2 mm | Landing | 2.8 |
| Foot | 1.5 mm | Landing | 2.8 |
| Shin | 1.5 mm | Ankle pitch torque | 2.7 |
| Torso, later routing trial | 3 mm | Shoulder stall | 2.38 |

These torso results apply to the earlier PETG version. The original torso reached
3.1 in the 3 mm comparison. The first lighter torso reached 2.64 at the original 4.23 kg load. With revised anchor locations and a new mesh at
4.125 kg, the lowest factor was 2.38, at the front floor rim beside the left port opening.
The smoothed stress there was 10.51 MPa and the unsmoothed peak was 14.89 MPa.
The neck stall case had a higher local peak of 23.25 MPa before smoothing. The project
uses smoothed stress for its threshold. The rim and the neck mount deserve closer
mesh and physical checks given the small reserve at individual corners.

These screens predate the final clip, latch and shin relief changes and the heavier covers. Repeat with the final geometry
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
MUJOCO_GL=egl python tools/render_robot.py --case deep-squat --out-dir outputs/renders
```

The exports go to `outputs/reframe/stl/` and `outputs/reframe/reframe.xlsx`. There are
60 distinct STLs. Print four copies of the finger pad. The CAD build regenerates the
shared simulation meshes, so rerun it after switching between frame revisions.
Keep the committed harness for this version. If the layout changes, review the new
`python -m cad.wiring` route against the [wiring notes](assembly.md#wiring) before rebuilding.

The MuJoCo preview and assembly guide default to `outputs/renders/`. Use
`--out-dir docs/media` only for the particular case or guide you intend to publish.
For the four torque clips and the walking replay, stage the scenes separately from
the [skill gallery](../sim/motion/README.md). With the calibrated walking export in
`$WALK`, run these commands in the repository environment, then render in Isaac Lab.

```sh
python tools/render_robot.py --scene outputs/moves --two-colour \
  --case squat --case crouch-rise --case sit-up --case push-up
python sim/mujoco/check_policy.py "$WALK" --covers --two-colour --scene outputs/moves/flat_walk.npz
# In the Isaac Lab environment
python tools/render_isaac.py outputs/moves outputs/renders --batch --size 512x384 --scale 1 --spp 96
```

### Studio renders

Install `pip install -e ".[cad,sim,studio]"`. The shots show the actual fasteners and
two-colour regions. The shoulders open 10° to clear the hips. Cables at the moving
shoulder loops are illustrative. The renderer can use the CPU library from Open Image
Denoise 2 with `--oidn /path/to/libOpenImageDenoise.so.2`.

```sh
python tools/render_robot.py --cad-stills outputs/studio
python tools/render_studio.py outputs/studio/assembly_covers.npz docs/media/robot.png \
  --angles 0 90 180 --height 0.705 --spacing 0.373 --size 2020 1230 --samples 320
python tools/render_studio.py outputs/studio/assembly_bare.npz docs/media/reframe-frame.png \
  --angles -22 146 --height 0.705 --spacing 0.401 --size 1760 1400 --samples 384
python tools/render_studio.py outputs/studio/assembly_covers.npz docs/media/reframe.png \
  --angles -22 146 --height 0.705 --spacing 0.401 --size 1760 1400 --samples 512
python tools/render_studio.py outputs/studio/assembly_covers.npz docs/media/reframe-detail.png \
  --angles 27 --aim 0.50 --height 0.289 --size 1520 1100 --samples 448
python tools/render_studio.py outputs/studio/assembly_covers.npz docs/media/reframe-hips.png \
  --angles -24 --aim 0.312 --height 0.244 --size 1620 1010 --samples 384
```

With local motion clips, the walking export and the optional FEA dependencies, examples are

```sh
python -m cad.check_thigh_clearance --installed --min-gap-mm 2 "$CLIPS"/*_retargeted.npz
python sim/mujoco/check_policy.py "$WALK" --all-directions --covers --voltage 10.5 --delay-ms 20 --fast 0.3
python -m cad.fea --link torso_link --size 3 --where --check
python -m cad.fea --link left_shoulder_pitch_link --size 1.5 --where --check
python -m cad.fea --link left_jaw_link --size 1.5 --where --check
python -m cad.fea --link left_jaw_link --size 1.25 --where --check
python -m cad.fea --link pelvis --size 2.5 --where --check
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

To compare the panels against the previous Reframe, repeat the baseline build above
using `10de28f` in place of `f6feb47`, then run
`python tools/compare_frames.py --style "$base/description"`. Open
`outputs/reframe/style.html`. Choose **Pelvis**, **Wrist**, **Head** or **Torso** for
synchronized close-ups.

For the bare frame comparison, build the baseline using `1b20cb7` instead. Run
`python tools/compare_frames.py --frame "$base/description"` and open
`outputs/reframe/frame.html`. The earlier version includes the three retired covers.

## What to prototype first

1. **Hold the standard frame.** Its closed sleeves trap 21 servo cases. Check
   the [servo dimensions](assembly.md#before-printing), then try the separate
   [five-piece unpowered knee set](fit-kit.md). Resolve the [access and strength
   questions](build-readiness.md) before continuing beyond this fit trial.
2. Fit one hip, its thigh, the waist and the belly with the power disconnected. Check the
   120° fold, the plugs and the service loops together. Actual clearances take
   priority over the nominal 3.07 mm minimum.
3. Dry-fit the rear bay, including the real switch, board hardware, header and fuse access,
   the disconnected pack and all connectors. Verify that the power components and their
   wiring fit before committing to a layout.
4. Weigh the subassemblies, check the sole contact and camera view, and repeat the load
   checks. Follow the [safety plan](safety.md) for bench work before any powered motion.

The prototype has no physical validation. Resolve the fit, load, electrical and servo calibration
questions before treating this as a build release.
