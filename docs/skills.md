# Skills in simulation

All 30 skills stay upright on **Reframe** in MuJoCo. With assistance, the squat and
pick-up reach within 2 mm of the target pelvis height. The selected hand and hip
parts stay at least 6.35 mm apart in the nominal replay.

The [optional precision replay](precision.md) reduces sustained frame
findings from 668 to 240 and clears the rebuilt sidestep. Some walking
paths deviate further from the target. The gallery below retains the
original replay for comparison.

Read the panels from left to right.

1. **Human source** shows the original Kimodo motion on the SOMA human model.
2. **Robot target** applies the original Mini’s fitted joint angles and pelvis motion to Reframe.
3. **Assisted replay** shows the 4.213 kg covered robot driven by delayed simulated servos.
   For 28 clips the original v8b policy supplies the commands. A two-foot stance controller
   takes over for the squat and pick-up. All 30 clips use hand and foot clearance
   corrections and ankle-roll braking.

The panels share a clock and viewing direction. The human has its own framing and holds the
first pose during any standing lead-in. The robots share a scale and a camera that follows
the midpoint between their pelvises.

## Squat and pick-up depth

The original controller kept the knees too straight. At the lowest squat frame the
target calls for 135° of right knee bend. The unassisted joint reached 72.3° and
the assisted joint reached 133.3°. Both runs used the same robot targets.

| Motion | Target minimum | Unassisted | Assisted | Largest height error during assisted replay | Time at depth together / target |
|---|---:|---:|---:|---:|---:|
| Squat | 132.7 mm | 240.2 mm | 134.5 mm | 4.7 mm | 0.48 / 0.52 s |
| Pick-up | 139.8 mm | 247.6 mm | 140.5 mm | 6.3 mm | 0.64 / 0.64 s |

The minima use the entire 50 Hz trajectory. Time at depth measures the longest continuous
span when **both** robots are within 10 mm of the target minimum. The reference feet
slide forward, especially in the squat. The stance controller aims to hold both feet
in place. The resulting horizontal pelvis difference peaks at 66 mm in squat and
25 mm in pick-up. During the low part of the pick-up the left and right wrists
average 19 and 29 mm from the fitted targets in world coordinates. The target
keeps the grippers above the floor. These are unloaded motions with no grasp test.

## Tabletop pick-up

The covered robot uses a fixed reach to lift a **12 g free block** from a 364 mm
stand. Both views show the same nominal trial. The block measures 16 × 10 × 44 mm
and moves only under gravity and contact forces. The controller knows the starting
stance and the intended placement. It cannot see the block or read contact forces.

A simulated pelvis IMU estimates tilt and angular rate. The controller reads
rounded joint encoder counts and updates commands at 50 Hz. It centers the pincer
during closure and limits the final squeeze to three counts (0.26°) past the
measured jaw angle.

Blocks placed close to the robot could turn until a corner extended past
the moving pad. Reducing shoulder pitch by 0.5° and increasing elbow bend
by the same amount shortened the reach while keeping the forearm level.
The fixed finger moves inward as the moving finger closes. Minimum rigid
gaps improved from 0.46 to 0.66 mm in `trial06` and 0.32 to 0.58 mm in
`trial23`. An intermediate reach left only 0.23 mm in `trial115`. The
shorter reach cleared it by 0.59 mm.

A farther block in `trial70` exposed a second problem. The jaw was still
closing when the arm began to lift. Starting the lift at 4.9 s instead of
4.4 s gives the servo 25 more command updates. In that trial both pads first
exceeded 0.05 N at 5.01 s and the block rose 5 mm at 5.18 s.

| Whole robot | Pincer detail |
|---|---|
| ![Reframe reaching, gripping and lifting](media/table-pickup.webp) | ![The two fingers close on a free block](media/table-grasp.webp) |

The lift test requires at least 50 mm of rise and over 0.05 N on each pad
throughout the final second. It also checks foot support, unintended contacts,
joint limits and torque. The CAD check compares the moving block and stand
with the rigid prints at every physics step. Its 0.5 mm minimum gap reserves
half the nominal thickness of the 1 mm pads.

| Cases | Lift test | CAD gap ≥ 0.5 mm | Smallest gap |
|---|---:|---:|---:|
| Standard | 34/34 | 34/34 | 0.74 mm |
| Combined variations, batch 0 | 60/60 | 60/60 | 0.58 mm |
| Combined variations, batch 1 | 60/60 | 60/60 | 0.59 mm |
| Combined variations, batch 2 | 60/60 | 60/60 | 0.73 mm |
| Combined variations, batch 3 | 60/60 | 60/60 | 0.69 mm |
| Stress and deliberate misses | 16/18 | 18/18 | 0.62 mm |

- **Standard** covers a 5 × 5 placement grid in 1 mm steps out to ±2 mm on
  each axis. Nine more trials vary supply and delay (10.5 V/20 ms and 12.6 V/5 ms
  against 11.1 V/10 ms), pad friction (0.50 against 0.85), block yaw (±5°),
  mass (8 and 16 g) or IMU noise (twice nominal with two seeds). Minimum rise
  over the last second ranged from 58.6 to 62.3 mm. Each pad carried at least
  1.21 N during that second. The largest transient pad force was 4.93 N and
  peak joint RMS torque was 61.4% of rated.
- **Combined variations** independently sample those ranges, including fractional
  offsets and integer delays. The first two batches informed the changes to
  reach and timing. Batch 2 repeats a comparison set. Batch 3 adds 60 new
  placements and new IMU seeds after fixing the controller.
  Batch N uses random seed 20261215 + N and IMU seeds
  100 + 60N through 159 + 60N.
- **Stress** combines the four ±2 mm corners with lower friction and both
  supply extremes. All eight lifted, as did all eight placements at 3 mm on
  either or both axes, including the previous (+3, −3) mm miss. The weakest
  of those grips had only 0.44 N on one pad in the final second. Only the
  deliberate 33 mm miss and frictionless pads failed to lift.

The selected hand, installed thigh and opposing foot pairs cleared 2 mm in all
292 trials. The smallest rigid gap exceeded the test threshold by only 0.084 mm,
leaving little room for backlash and print error.
These simulations do not establish a hardware payload rating or floor pick-up.

Run from the repository root with the `sim` and `cad` extras. Each trial covers
7.1 s at 1 kHz. Keep the trial directories separate from older runs.

```bash
python -m sim.motion.pickup --suite --scene --out outputs/pickup
python -m cad.check_pickup outputs/pickup/*/poses.npz
python -m cad.check_rollout_clearance --feet --min-gap-mm 2 outputs/pickup/*/poses.npz
```

Use `--holdout` alone for batch 0 or pass a nonnegative batch number.
The stress command exits nonzero after completing both deliberate failures.
Check that the only failed cases are `miss` and `slippery`.

```bash
for batch in 0 1 2 3; do
  python -m sim.motion.pickup --holdout "$batch" --out "outputs/pickup-batch$batch"
done
python -m sim.motion.pickup --stress --out outputs/pickup-stress
python -m cad.check_pickup outputs/pickup-{batch0,batch1,batch2,batch3,stress}/*/poses.npz
python -m cad.check_rollout_clearance --feet --min-gap-mm 2 outputs/pickup-{batch0,batch1,batch2,batch3,stress}/*/poses.npz
```

To reproduce the views, use the [Isaac Lab environment](../sim/isaaclab/README.md).

```bash
D=outputs/pickup/nominal
python tools/render_isaac.py "$D/pickup.npz" "$D/pickup.webp" --size 640x640 --scale 1 --spp 96
python tools/render_isaac.py "$D/grasp.npz" "$D/grasp.webp" --size 512x512 --scale 1 --spp 96
```

## Reading the results

**Hands** and **feet** give the mean distance between the two robot panels at the wrist yaw and
ankle roll axes, averaged across both sides and all 50 Hz replay samples. Each sample uses the
nearest 30 Hz target pose. We align pelvis position and heading first, so the numbers leave
out overall drift and squat depth. Giving each clip equal weight, the mean error is 3.0 cm
at the wrists and 2.0 cm at the feet.

Both panels use Reframe’s joint locations. Running `check_tracking.py` against the original
motion library compares the replay to wrist positions stored **before the waist pivot moved**.
For example, that comparison gives 4.3 cm for the walk, while the two robots shown here
differ by 3.5 cm. The feet agree in both comparisons.

- **Walking and turning.** The walk, slow walk and left and right turns cover 98–100% of the
  target’s net horizontal displacement. The left sidestep reaches 88% and the right 95%.
- **Two-hand wave.** The shoulders reach 91° and 84° of pitch against targets of 145° and
  147° respectively. This clip has the largest mean wrist error at 8.8 cm.
- **Gripping.** The right wrist can follow a motion while the pincer misses its opening angle.
  The knob turn has 34.8° of gripper error. These clips use no objects or payloads.
- **Servo load.** The largest root mean square (RMS) torque per clip ranges from
  24% to 80% of rated torque. The right hip pitch works hardest during the squat.
  The right knee briefly reaches the model’s stall torque during the drink clip.
  The longest burst above 60% of empty-pack stall torque is 32 ms, below the
  50 ms limit for moving joints.

## Hand clearance in the replay

The unassisted v8b policy brought the right hand into the hip bracket in six clips.
Of 14,070 controller frames, 436 came within 2 mm and 238 had more than 0.001 mm³
of overlap. The assisted replay has **zero** frames in either category. Repeating
the comparison at 500 Hz, the number of physics samples below 2 mm fell from
4,370 across 11 clips to **zero out of 140,430**. In the turn in place the largest
original intersection was 64.64 mm³. The closest assisted approach in that clip
is 9.01 mm.

| Clip | Original frames with overlap | Assisted minimum hand gap |
|---|---:|---:|
| Bow | 7 | 9.60 mm |
| Look around | 16 | 6.35 mm |
| Point | 11 | ≥10 mm |
| Start and stop | 52 | 8.53 mm |
| Turn in place | 119 | 9.01 mm |
| Slow walk | 33 | 8.80 mm |

The CAD check covers **every 2 ms physics step**. It tests 32 pairs of actual
printed shapes, including the palm, jaw and covers against the same side’s hip
brackets, thigh cover and pelvis. A separate check includes the installed servos
and hardware at the thigh-to-torso interface. The hand check excludes hardware,
flexible leads, print tolerances and motion between samples.

| Supply and applied delay | Seed | Samples | Hand gap | Installed thigh gap | Foot gap | Largest RMS / rated |
|---|---:|---:|---:|---:|---:|---:|
| 11.1 V, 10 ms (gallery) | 0 | 140,430 | 6.35 mm | 4.50 mm | 4.39 mm | 80.2% |
| 10.5 V, 20 ms | 1 | 140,430 | 7.25 mm | 4.21 mm | 3.41 mm | 81.2% |
| 12.6 V, 4 ms | 2 | 140,430 | 5.43 mm | 4.86 mm | 5.28 mm | 75.3% |

The high-voltage trial requested 5 ms, which rounds to two 2 ms physics steps.
All three runs passed the 2 mm checks. The closest hand pair was the right jaw
and right hip roll bracket in look around. The smallest thigh gap was between the
right hip yaw servo and torso in the squat.

Replaying the recorded servo commands independently confirmed that both feet
carried load throughout both deep motions after the initial 26–34 ms touchdown.
At the 2 ms physics step, the smallest normal force on either foot was 6.26 N.
These checks used the simulated sole contacts on level ground.

## Foot clearance and sensor estimates

The foot check measures 16 left-to-right pairs of soles, frames, toe and heel
covers. With simulated pelvis orientation and encoder-based stance odometry,
the smallest foot gap on the right sidestep rose from 1.55 to 2.73 mm. Across
the three gallery conditions and the nominal and low-voltage stance odometry
runs, ankle-roll samples beyond 15° fell from 797 to zero.

With [simulated IMU feedback](../sim/motion/README.md#imu-and-contact-reports),
the controller also estimates orientation after starting each clip in a known pose.
All 90 runs passed the replay and selected 2 mm geometry checks. Peak ankle roll
was 14.89° or less. The tightest foot gap leaves **0.11 mm** beyond the threshold.

| Supply | Largest orientation error | Largest horizontal drift | Hand gap | Thigh gap | Foot gap |
|---|---:|---:|---:|---:|---:|
| 11.1 V | 1.23° | 13.0 cm | 6.34 mm | 4.62 mm | 3.96 mm |
| 10.5 V | 1.13° | 14.0 cm | 7.23 mm | 4.04 mm | 2.11 mm |
| 12.6 V | 1.13° | 13.7 cm | 5.50 mm | 4.73 mm | 4.40 mm |

These are short, level-floor simulations. Horizontal drift limits longer
sequences. Other joints still show small excursions at their stops, including
hip yaw, neck pitch and the grippers. The stricter frame inspector flags 668
intervals in 27 nominal gallery clips. Squat and pick-up pass all six frame
checks at nominal settings and in each IMU run. Hardware remains untested.

## How to inspect a clip

Use the [frame review](../sim/motion/README.md#inspecting-tracking-frame-by-frame) to rotate
the two robots together, step through a motion and inspect individual servo commands.
The [motion pipeline](../sim/motion/README.md) covers the original Newton training runs and
[separate left-hand experiments](../sim/motion/README.md#left-hand-wave-hand-over-and-knob-turn).

To reproduce the captions, run the following from the repository root with the `sim`
extra installed. Use the pose file from the motion pipeline’s `render_tracking.py export`
step, with the MuJoCo replay as the first input. Omit the clip names to score every clip.

```bash
python sim/motion/render_tracking.py score "$W/v.npz" walk squat pick_up
```

To check the geometry, install the `cad` extra as well. Choose a new output folder
each time. The command exports the full-rate target and replay separately, so a
brief collision remains detectable even when it falls between animation frames.

```bash
python sim/motion/render_tracking.py score "$W/v.npz" --cad-dir "$W/cad-review"
python -m cad.check_thigh_clearance --installed --min-gap-mm 2 "$W"/cad-review/{ref,track}/*.npz
python -m cad.check_hand_clearance --min-gap-mm 2 "$W"/cad-review/{ref,track}/*.npz
```

To include the motion between 50 Hz controller frames, record the
[assisted replay](../sim/motion/README.md#assisted-replay-on-reframe) with
`--physics-poses "$W/physics"` and check the resulting 500 Hz samples.

```bash
python -m cad.check_rollout_clearance --feet --min-gap-mm 2 "$W"/physics/*.npz
```

For this replay, `sim/motion/replay_mujoco.py` models the servos at nominal pack voltage
with a 10 ms command delay and sensor noise. The policy uses simulated torso
position in the gallery. The [sensor trials](#foot-clearance-and-sensor-estimates)
use the same motion library, timing, noise scale and seeds.

Isaac Sim path traces the two robot panels from `sim/motion/render_tracking.py scene` exports.
The human panel uses Kimodo’s 77 joint positions and rotations and the
[standard SOMA skin](https://github.com/nv-tlabs/kimodo/blob/e1c219c99b4b94ba48be1fb6a1cbc64ecee4c954/kimodo/assets/skeletons/somaskel77/skin_standard.npz).
`sim/motion/render_showcase.py` renders that figure in MuJoCo and combines the three panels.

## Walking and turning

**Walk** · hands 3.5 cm, feet 2.2 cm

![Walk. Human source, robot target and assisted replay side by side](media/skills/walk.webp)

**Walk slow** · hands 3.5 cm, feet 2.0 cm

![Walk slow. Human source, robot target and assisted replay side by side](media/skills/walk_slow.webp)

**Walk back** · hands 2.7 cm, feet 2.3 cm

![Walk back. Human source, robot target and assisted replay side by side](media/skills/walk_back.webp)

**Jog** · hands 4.0 cm, feet 2.9 cm

![Jog. Human source, robot target and assisted replay side by side](media/skills/jog.webp)

**March** · hands 2.2 cm, feet 2.8 cm

![March. Human source, robot target and assisted replay side by side](media/skills/march.webp)

**Start stop** · hands 2.7 cm, feet 2.2 cm

![Start stop. Human source, robot target and assisted replay side by side](media/skills/start_stop.webp)

**Carry walk** · hands 3.5 cm, feet 2.5 cm

![Carry walk. Human source, robot target and assisted replay side by side](media/skills/carry_walk.webp)

**Side left** · hands 2.3 cm, feet 3.1 cm

![Side left. Human source, robot target and assisted replay side by side](media/skills/side_left.webp)

**Side right** · hands 3.3 cm, feet 3.2 cm

![Side right. Human source, robot target and assisted replay side by side](media/skills/side_right.webp)

**Turn left** · hands 3.5 cm, feet 2.4 cm

![Turn left. Human source, robot target and assisted replay side by side](media/skills/turn_left.webp)

**Turn right** · hands 3.5 cm, feet 1.9 cm

![Turn right. Human source, robot target and assisted replay side by side](media/skills/turn_right.webp)

**Turn in place** · hands 2.4 cm, feet 1.8 cm

![Turn in place. Human source, robot target and assisted replay side by side](media/skills/turn_in_place.webp)

## Whole body

**Kick** · hands 2.8 cm, feet 2.5 cm

![Kick. Human source, robot target and assisted replay side by side](media/skills/kick.webp)

**Squat** · hands 0.9 cm, feet 1.3 cm · lowest pelvis 134 mm vs 133 mm target

![Squat. Human source, robot target and assisted replay side by side](media/skills/squat.webp)

**Pick up** · hands 0.3 cm, feet 1.5 cm · lowest pelvis 141 mm vs 140 mm target

![Pick up. Human source, robot target and assisted replay side by side](media/skills/pick_up.webp)

**Bow** · hands 4.1 cm, feet 1.2 cm

![Bow. Human source, robot target and assisted replay side by side](media/skills/bow.webp)

**Dance sway** · hands 2.7 cm, feet 2.0 cm

![Dance sway. Human source, robot target and assisted replay side by side](media/skills/dance_sway.webp)

**Idle** · hands 1.5 cm, feet 1.8 cm

![Idle. Human source, robot target and assisted replay side by side](media/skills/idle.webp)

**Look around** · hands 2.4 cm, feet 2.2 cm

![Look around. Human source, robot target and assisted replay side by side](media/skills/look_around.webp)

## Arms and gestures

**Clap** · hands 2.6 cm, feet 1.9 cm

![Clap. Human source, robot target and assisted replay side by side](media/skills/clap.webp)

**Wave** · hands 2.2 cm, feet 1.4 cm

![Wave. Human source, robot target and assisted replay side by side](media/skills/wave.webp)

**Wave both** · hands 8.8 cm, feet 1.6 cm

![Wave both. Human source, robot target and assisted replay side by side](media/skills/wave_both.webp)

**Point** · hands 2.7 cm, feet 1.9 cm

![Point. Human source, robot target and assisted replay side by side](media/skills/point.webp)

**Reach forward** · hands 3.9 cm, feet 1.8 cm

![Reach forward. Human source, robot target and assisted replay side by side](media/skills/reach_forward.webp)

**Arms raise** · hands 2.6 cm, feet 1.1 cm

![Arms raise. Human source, robot target and assisted replay side by side](media/skills/arms_raise.webp)

## Wrists and hands

The five references use the person's wrist twist and a programmed aperture for the right pincer.
The gripper value measures the RMS difference between the replay’s right pincer angle
and the programmed angle.

**Pour** · hands 2.5 cm, feet 1.4 cm · gripper 1.9° RMS

![Pour. Human source, robot target and assisted replay side by side](media/skills/pour.webp)

**Drink** · hands 3.6 cm, feet 1.9 cm · gripper 4.1° RMS

![Drink. Human source, robot target and assisted replay side by side](media/skills/drink.webp)

**Turn knob** · hands 2.6 cm, feet 1.7 cm · gripper 34.8° RMS

![Turn knob. Human source, robot target and assisted replay side by side](media/skills/turn_knob.webp)

**Screw bulb** · hands 3.5 cm, feet 2.3 cm · gripper 22.5° RMS

![Screw bulb. Human source, robot target and assisted replay side by side](media/skills/screw_bulb.webp)

**Hand over** · hands 2.7 cm, feet 1.4 cm · gripper 24.6° RMS

![Hand over. Human source, robot target and assisted replay side by side](media/skills/hand_over.webp)
