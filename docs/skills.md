# Skills in simulation

> These animations and training metrics show the **original Mini**. The default
> design now uses Reframe. See the [Reframe motion tests](reframe.md#motion-tests)
> for the same controller on the new frame, including the remaining squat depth error.

Read each animation from left to right. **Human source** shows the original Kimodo motion on
the SOMA human model. **Robot target** shows that motion fitted to Marvin’s joints and servo
limits. **Policy replay** shows what the trained controller actually did in MuJoCo on the
4.23 kg robot with its shells.

All three panels share a clock and viewing direction. The human has its own framing so the
motion is easy to see. Both robots use the same scale and a camera that follows the midpoint
between their pelvises. For clips with a standing lead-in, the human holds its first pose
while the robot moves into position.

One policy plays all 30 clips, the five newest for the wrists and pincers: tracker v8b,
trained 3,000 epochs on Newton with 16,384 robots at once and the servo-load penalty, then about
1,600 more with tolerances scaled to the mini, a 0-20 ms command delay and the squat's and
pick-up's references rebalanced, 1,500 more with those references' feet kept level, the squat,
pick-up and two-hand wave drawn three to four times as often and the servos' gains spread from
robot to robot, and 3,000 more on the clips fitted to what the robot can do (the 2026-12-01 entry
in [decisions.md](decisions.md)). The clips are its replay in MuJoCo on the full servo model
(`sim/motion/replay_mujoco.py`: the duty cycle, back-EMF, pack voltage, a 10 ms command delay and
sensor noise), not the training simulator. Under each clip: the hands' and feet's mean distance
from where the reference puts them, measured relative to the pelvis; a hand is measured at the
wrist.

The robot panels are path traced in Isaac Sim from `sim/motion/render_tracking.py scene`
exports. The human panel uses the original 77 joint positions and rotations from Kimodo and the
[standard SOMA skin from the same checkout](https://github.com/nv-tlabs/kimodo/blob/e1c219c99b4b94ba48be1fb6a1cbc64ecee4c954/kimodo/assets/skeletons/somaskel77/skin_standard.npz).
`sim/motion/render_showcase.py` renders that figure in MuJoCo and combines the three panels. The [motion pipeline](../sim/motion/README.md) describes generation, training,
scoring and rendering. All results are from simulation.

To inspect a mismatch, the frame review shows the robot target and replay as two 3-D models.
Rotate them together, step through the motion and inspect the commands sent to each servo.
[Frame review and checks for new skills](../sim/motion/README.md#inspecting-tracking-frame-by-frame)

What works and what does not yet:

- **Upright in all 30 clips** in MuJoCo and in Newton. The two-hand wave, which fell before the
  clips were fitted, holds, but its hands stay 8.8 cm from the reference's on average: the policy
  raises the shoulders to about 90° where the reference goes to about 145°.
- **Walking and turning track closely:** hands 2.5–3.4 cm and feet 1.9–2.5 cm off on the walks,
  turns and start-stop. The sidesteps and walking back cover 89–103% of the reference's distance.
- **Wrists and pincers.** Mean error over both hands is at most 2.7 cm for pour, hand-over and
  turn knob, and 3.7 cm for drink and screw bulb. In the hand-over and knob replays shown here,
  the right gripper misses its aperture schedule by 24.6° and 34.8° RMS, respectively.
- **Left-hand variants.** A reflected controller also tracks a left-hand wave, hand-over and knob
  turn. Sending the scheduled aperture to the gripper servos brings the left hand-over and knob
  errors to 1.3° and 2.0° RMS at nominal voltage. These are free-space motions.
  [Reproduction steps and measurements](../sim/motion/README.md#left-hand-wave-hand-over-and-knob-turn).
- **The squat and pick-up stop high.** The reference lowers the pelvis to 0.15 m; the robot goes to
  0.24 m in the squat and 0.25 m in the pick-up (0.23 and 0.24 m before the clips were fitted).
  The deep squat is not learned yet.
- **The arm gestures** (arms raise, clap) put the hands 2.6–2.8 cm off.
- **Servo load.** In MuJoCo the hardest-working joint (a hip roll in most clips) runs at
  26–64% of its servo's rated torque, RMS over the clip (the jog's hip pitch the most).

## Walking and turning

**Walk** · hands 3.3 cm, feet 2.4 cm

![Walk. Human source, robot target and policy replay side by side](media/skills/walk.webp)

**Walk slow** · hands 3.4 cm, feet 2.1 cm

![Walk slow. Human source, robot target and policy replay side by side](media/skills/walk_slow.webp)

**Walk back** · hands 2.6 cm, feet 2.3 cm

![Walk back. Human source, robot target and policy replay side by side](media/skills/walk_back.webp)

**Jog** · hands 3.9 cm, feet 3.1 cm

![Jog. Human source, robot target and policy replay side by side](media/skills/jog.webp)

**March** · hands 2.2 cm, feet 2.8 cm

![March. Human source, robot target and policy replay side by side](media/skills/march.webp)

**Start stop** · hands 2.6 cm, feet 2.3 cm

![Start stop. Human source, robot target and policy replay side by side](media/skills/start_stop.webp)

**Carry walk** · hands 3.4 cm, feet 2.6 cm

![Carry walk. Human source, robot target and policy replay side by side](media/skills/carry_walk.webp)

**Side left** · hands 2.2 cm, feet 3.1 cm

![Side left. Human source, robot target and policy replay side by side](media/skills/side_left.webp)

**Side right** · hands 3.2 cm, feet 3.2 cm

![Side right. Human source, robot target and policy replay side by side](media/skills/side_right.webp)

**Turn left** · hands 3.3 cm, feet 2.5 cm

![Turn left. Human source, robot target and policy replay side by side](media/skills/turn_left.webp)

**Turn right** · hands 3.3 cm, feet 2.1 cm

![Turn right. Human source, robot target and policy replay side by side](media/skills/turn_right.webp)

**Turn in place** · hands 2.5 cm, feet 1.9 cm

![Turn in place. Human source, robot target and policy replay side by side](media/skills/turn_in_place.webp)

## Whole body

**Kick** · hands 2.7 cm, feet 2.5 cm

![Kick. Human source, robot target and policy replay side by side](media/skills/kick.webp)

**Squat** · hands 4.8 cm, feet 4.8 cm

![Squat. Human source, robot target and policy replay side by side](media/skills/squat.webp)

**Pick up** · hands 3.0 cm, feet 3.6 cm

![Pick up. Human source, robot target and policy replay side by side](media/skills/pick_up.webp)

**Bow** · hands 4.1 cm, feet 1.2 cm

![Bow. Human source, robot target and policy replay side by side](media/skills/bow.webp)

**Dance sway** · hands 2.7 cm, feet 2.0 cm

![Dance sway. Human source, robot target and policy replay side by side](media/skills/dance_sway.webp)

**Idle** · hands 1.4 cm, feet 1.7 cm

![Idle. Human source, robot target and policy replay side by side](media/skills/idle.webp)

**Look around** · hands 2.4 cm, feet 2.2 cm

![Look around. Human source, robot target and policy replay side by side](media/skills/look_around.webp)

## Arms and gestures

**Clap** · hands 2.8 cm, feet 1.8 cm

![Clap. Human source, robot target and policy replay side by side](media/skills/clap.webp)

**Wave** · hands 2.2 cm, feet 1.3 cm

![Wave. Human source, robot target and policy replay side by side](media/skills/wave.webp)

**Wave both** · hands 8.8 cm, feet 1.6 cm

![Wave both. Human source, robot target and policy replay side by side](media/skills/wave_both.webp)

**Point** · hands 2.8 cm, feet 1.8 cm

![Point. Human source, robot target and policy replay side by side](media/skills/point.webp)

**Reach forward** · hands 3.9 cm, feet 1.8 cm

![Reach forward. Human source, robot target and policy replay side by side](media/skills/reach_forward.webp)

**Arms raise** · hands 2.6 cm, feet 1.1 cm

![Arms raise. Human source, robot target and policy replay side by side](media/skills/arms_raise.webp)

## Wrists and hands

The five references use the person's wrist twist and a programmed aperture for the right pincer.
The policy panel shows the resulting motion under servo dynamics.

**Pour** · hands 2.6 cm, feet 1.4 cm

![Pour. Human source, robot target and policy replay side by side](media/skills/pour.webp)

**Drink** · hands 3.7 cm, feet 1.8 cm

![Drink. Human source, robot target and policy replay side by side](media/skills/drink.webp)

**Turn knob** · hands 2.5 cm, feet 1.6 cm

![Turn knob. Human source, robot target and policy replay side by side](media/skills/turn_knob.webp)

**Screw bulb** · hands 3.6 cm, feet 2.2 cm

![Screw bulb. Human source, robot target and policy replay side by side](media/skills/screw_bulb.webp)

**Hand over** · hands 2.7 cm, feet 1.3 cm

![Hand over. Human source, robot target and policy replay side by side](media/skills/hand_over.webp)
