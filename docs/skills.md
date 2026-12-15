# Skills in simulation

The original Mini’s v8b controller plays all 30 motions on **Reframe** in MuJoCo.
The robot stays upright in every clip, but the squat and pick-up both stop about 11 cm high.

Read the panels from left to right.

1. **Human source** shows the original Kimodo motion on the SOMA human model.
2. **Robot target** applies the original Mini’s fitted joint angles and pelvis motion to Reframe.
3. **Policy replay** shows how the simulated 4.213 kg Reframe with covers actually moves.
   The controller still uses its original weights and target library.

The panels share a clock and viewing direction. The human has its own framing and holds the
first pose during any standing lead-in. The robots share a scale and a camera that follows
the midpoint between their pelvises.

## Reading the results

**Hands** and **feet** give the mean distance between the two robot panels at the wrist yaw and
ankle roll axes, averaged across both sides and all 50 Hz replay samples. Each sample uses the
nearest 30 Hz target pose. We align pelvis position and heading first, so the numbers leave
out overall drift and squat depth. Giving each clip equal weight, the mean error is 3.2 cm
at the wrists and 2.2 cm at the feet.

Both panels use Reframe’s joint locations. Running `check_tracking.py` against the original
motion library compares the replay to wrist positions stored **before the waist pivot moved**.
For example, that comparison gives 4.3 cm for the walk, while the two robots shown here
differ by 3.5 cm. The feet agree in both comparisons.

- **Walking and turning.** The walk, slow walk and left and right turns cover 98–100% of the
  target’s net horizontal displacement. The left sidestep reaches 88% and the right 95%.
- **Squat and pick-up.** Both pass the replay’s 20 cm body-position check despite missing
  the target depth. The [separate scripted squat](reframe.md#motion-tests) shows how low
  the same model can go under a different command.
- **Two-hand wave.** The shoulders reach 91° and 84° of pitch against targets of 145° and
  147° respectively. This clip has the largest mean wrist error at 8.8 cm.
- **Gripping.** The right wrist can follow a motion while the pincer misses its opening angle.
  The knob turn has 34.8° of gripper error. These clips use no objects or payloads.
- **Servo load.** The highest root mean square (RMS) torque in each clip ranges from
  24% to 59% of the joint’s rated torque. The right hip pitch during the jog has the
  highest RMS load. Peak torque at the right knee during the drink clip reaches about
  100% of the model’s stall torque.

## Hand clearance in the replay

**Six skills have modeled contact between the right hand and hip bracket.** The
original target poses kept at least 3 mm between the selected printed pairs in
all 8,460 frames. The policy moves differently. Of 14,070 replay frames, 436 fall
below 2 mm, including 238 with more than 0.001 mm³ of overlap.

| Clip | Replay frames with overlap |
|---|---:|
| Bow | 7 |
| Look around | 16 |
| Point | 11 |
| Start and stop | 52 |
| Turn in place | 119 |
| Slow walk | 33 |

The largest intersection is 64.64 mm³ between the right palm and hip roll bracket
at frame 468 of the turn in place. Jog, kick, reach forward, squat and walk back
come within 2 mm without crossing the overlap threshold. The model uses simplified
contact shapes during simulation. The separate CAD check samples 32 pairs of actual
print shapes on the same side of the robot. It excludes hardware, leads and
motion between samples. These are simulation demonstrations only.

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

The last command returns a failing status for the gallery replay because of the
contacts reported above.

For this replay, `sim/motion/replay_mujoco.py` models the servos at nominal pack voltage
with a 10 ms command delay and sensor noise. The controller has access to the simulated
torso position. Hardware performance remains untested.

Isaac Sim path traces the two robot panels from `sim/motion/render_tracking.py scene` exports.
The human panel uses Kimodo’s 77 joint positions and rotations and the
[standard SOMA skin](https://github.com/nv-tlabs/kimodo/blob/e1c219c99b4b94ba48be1fb6a1cbc64ecee4c954/kimodo/assets/skeletons/somaskel77/skin_standard.npz).
`sim/motion/render_showcase.py` renders that figure in MuJoCo and combines the three panels.

## Walking and turning

**Walk** · hands 3.5 cm, feet 2.2 cm

![Walk. Human source, robot target and policy replay side by side](media/skills/walk.webp)

**Walk slow** · hands 3.5 cm, feet 2.0 cm

![Walk slow. Human source, robot target and policy replay side by side](media/skills/walk_slow.webp)

**Walk back** · hands 2.8 cm, feet 2.3 cm

![Walk back. Human source, robot target and policy replay side by side](media/skills/walk_back.webp)

**Jog** · hands 4.0 cm, feet 2.9 cm

![Jog. Human source, robot target and policy replay side by side](media/skills/jog.webp)

**March** · hands 2.3 cm, feet 2.8 cm

![March. Human source, robot target and policy replay side by side](media/skills/march.webp)

**Start stop** · hands 2.7 cm, feet 2.2 cm

![Start stop. Human source, robot target and policy replay side by side](media/skills/start_stop.webp)

**Carry walk** · hands 3.5 cm, feet 2.5 cm

![Carry walk. Human source, robot target and policy replay side by side](media/skills/carry_walk.webp)

**Side left** · hands 2.3 cm, feet 3.1 cm

![Side left. Human source, robot target and policy replay side by side](media/skills/side_left.webp)

**Side right** · hands 3.3 cm, feet 3.2 cm

![Side right. Human source, robot target and policy replay side by side](media/skills/side_right.webp)

**Turn left** · hands 3.5 cm, feet 2.4 cm

![Turn left. Human source, robot target and policy replay side by side](media/skills/turn_left.webp)

**Turn right** · hands 3.5 cm, feet 1.9 cm

![Turn right. Human source, robot target and policy replay side by side](media/skills/turn_right.webp)

**Turn in place** · hands 2.6 cm, feet 1.8 cm

![Turn in place. Human source, robot target and policy replay side by side](media/skills/turn_in_place.webp)

## Whole body

**Kick** · hands 2.8 cm, feet 2.5 cm

![Kick. Human source, robot target and policy replay side by side](media/skills/kick.webp)

**Squat** · hands 5.0 cm, feet 4.8 cm · lowest pelvis 240 mm vs 133 mm target

![Squat. Human source, robot target and policy replay side by side](media/skills/squat.webp)

**Pick up** · hands 3.2 cm, feet 3.6 cm · lowest pelvis 248 mm vs 140 mm target

![Pick up. Human source, robot target and policy replay side by side](media/skills/pick_up.webp)

**Bow** · hands 4.2 cm, feet 1.2 cm

![Bow. Human source, robot target and policy replay side by side](media/skills/bow.webp)

**Dance sway** · hands 2.7 cm, feet 2.0 cm

![Dance sway. Human source, robot target and policy replay side by side](media/skills/dance_sway.webp)

**Idle** · hands 1.5 cm, feet 1.8 cm

![Idle. Human source, robot target and policy replay side by side](media/skills/idle.webp)

**Look around** · hands 2.5 cm, feet 2.2 cm

![Look around. Human source, robot target and policy replay side by side](media/skills/look_around.webp)

## Arms and gestures

**Clap** · hands 2.6 cm, feet 1.9 cm

![Clap. Human source, robot target and policy replay side by side](media/skills/clap.webp)

**Wave** · hands 2.2 cm, feet 1.4 cm

![Wave. Human source, robot target and policy replay side by side](media/skills/wave.webp)

**Wave both** · hands 8.8 cm, feet 1.6 cm

![Wave both. Human source, robot target and policy replay side by side](media/skills/wave_both.webp)

**Point** · hands 2.8 cm, feet 1.9 cm

![Point. Human source, robot target and policy replay side by side](media/skills/point.webp)

**Reach forward** · hands 3.9 cm, feet 1.8 cm

![Reach forward. Human source, robot target and policy replay side by side](media/skills/reach_forward.webp)

**Arms raise** · hands 2.6 cm, feet 1.1 cm

![Arms raise. Human source, robot target and policy replay side by side](media/skills/arms_raise.webp)

## Wrists and hands

The five references use the person's wrist twist and a programmed aperture for the right pincer.
The gripper value measures the RMS difference between the replay’s right pincer angle
and the programmed angle.

**Pour** · hands 2.5 cm, feet 1.4 cm · gripper 1.9° RMS

![Pour. Human source, robot target and policy replay side by side](media/skills/pour.webp)

**Drink** · hands 3.6 cm, feet 1.9 cm · gripper 4.1° RMS

![Drink. Human source, robot target and policy replay side by side](media/skills/drink.webp)

**Turn knob** · hands 2.6 cm, feet 1.7 cm · gripper 34.8° RMS

![Turn knob. Human source, robot target and policy replay side by side](media/skills/turn_knob.webp)

**Screw bulb** · hands 3.5 cm, feet 2.3 cm · gripper 22.5° RMS

![Screw bulb. Human source, robot target and policy replay side by side](media/skills/screw_bulb.webp)

**Hand over** · hands 2.7 cm, feet 1.4 cm · gripper 24.6° RMS

![Hand over. Human source, robot target and policy replay side by side](media/skills/hand_over.webp)
