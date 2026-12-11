# Skills in simulation

Every skill the motion tracker has learned, replayed on the 4.08 kg model (since the servos were weighed, 4.23 kg: all 30 clips still upright, the hands and feet within 0.1 cm, the hardest-working joint 26-64% of rated; 4.08 kg with the
shells, the pack in the chest since 2026-12-03; the tracker was trained at 4.06 kg with the carry
handle and the pack behind the computer). The solid robot is the trained policy; the translucent
magenta robot is the reference motion it follows (a human motion generated with Kimodo and retargeted to
the mini). One policy plays all 30 clips, the five newest for the wrists and pincers: tracker v8b,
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

The replays are exported with `sim/motion/render_tracking.py scene` and path traced in Isaac Sim
with `tools/render_isaac.py` (`render_tracking.py render` draws them in MuJoCo instead); how they
are made, trained and scored is in [sim/motion/README.md](../sim/motion/README.md). This is
simulation only; nothing has run on hardware.

What works and what does not yet:

- **Upright in all 30 clips** in MuJoCo and in Newton. The two-hand wave, which fell before the
  clips were fitted, holds, but its hands stay 8.8 cm from the reference's on average: the policy
  raises the shoulders to about 90° where the reference goes to about 145°.
- **Walking and turning track closely:** hands 2.5–3.4 cm and feet 1.9–2.5 cm off on the walks,
  turns and start-stop. The sidesteps and walking back cover 89–103% of the reference's distance.
- **The wrists and pincers:** pouring, handing over and turning a knob put the hand within 2.7 cm
  of the reference; drinking and screwing in a bulb overhead within 3.7 cm. The pincer follows its
  schedule (open on the way to an object, closed on it, open to let go) on the right hand.
- **The squat and pick-up stop high.** The reference lowers the pelvis to 0.15 m; the robot goes to
  0.24 m in the squat and 0.25 m in the pick-up (0.23 and 0.24 m before the clips were fitted).
  The deep squat is not learned yet.
- **The arm gestures** (arms raise, clap) put the hands 2.6–2.7 cm off.
- **Servo load.** In MuJoCo the hardest-working joint (a hip roll in most clips) runs at
  24–62% of its servo's rated torque, RMS over the clip (the jog's hip pitch the most).

## Walking and turning

| Walk | Walk slow | Walk back |
|---|---|---|
| ![walk](media/skills/walk.webp) | ![walk slow](media/skills/walk_slow.webp) | ![walk back](media/skills/walk_back.webp) |
| hands 3.3 cm, feet 2.4 cm | hands 3.4 cm, feet 2.1 cm | hands 2.6 cm, feet 2.3 cm |

| Jog | March | Start stop |
|---|---|---|
| ![jog](media/skills/jog.webp) | ![march](media/skills/march.webp) | ![start stop](media/skills/start_stop.webp) |
| hands 3.9 cm, feet 3.1 cm | hands 2.2 cm, feet 2.8 cm | hands 2.6 cm, feet 2.3 cm |

| Carry walk | Side left | Side right |
|---|---|---|
| ![carry walk](media/skills/carry_walk.webp) | ![side left](media/skills/side_left.webp) | ![side right](media/skills/side_right.webp) |
| hands 3.4 cm, feet 2.6 cm | hands 2.2 cm, feet 3.1 cm | hands 3.2 cm, feet 3.2 cm |

| Turn left | Turn right | Turn in place |
|---|---|---|
| ![turn left](media/skills/turn_left.webp) | ![turn right](media/skills/turn_right.webp) | ![turn in place](media/skills/turn_in_place.webp) |
| hands 3.4 cm, feet 2.5 cm | hands 3.3 cm, feet 2.1 cm | hands 2.5 cm, feet 1.9 cm |

## Whole body

| Kick | Squat | Pick up |
|---|---|---|
| ![kick](media/skills/kick.webp) | ![squat](media/skills/squat.webp) | ![pick up](media/skills/pick_up.webp) |
| hands 2.7 cm, feet 2.5 cm | hands 4.8 cm, feet 4.8 cm | hands 3.0 cm, feet 3.6 cm |

| Bow | Dance sway | Idle |
|---|---|---|
| ![bow](media/skills/bow.webp) | ![dance sway](media/skills/dance_sway.webp) | ![idle](media/skills/idle.webp) |
| hands 4.1 cm, feet 1.2 cm | hands 2.7 cm, feet 2.0 cm | hands 1.5 cm, feet 1.8 cm |

| Look around |
|---|
| ![look around](media/skills/look_around.webp) |
| hands 2.4 cm, feet 2.2 cm |

## Arms and gestures

| Clap | Wave | Wave both |
|---|---|---|
| ![clap](media/skills/clap.webp) | ![wave](media/skills/wave.webp) | ![wave both](media/skills/wave_both.webp) |
| hands 2.7 cm, feet 1.8 cm | hands 2.2 cm, feet 1.4 cm | hands 8.8 cm, feet 1.6 cm |

| Point | Reach forward | Arms raise |
|---|---|---|
| ![point](media/skills/point.webp) | ![reach forward](media/skills/reach_forward.webp) | ![arms raise](media/skills/arms_raise.webp) |
| hands 2.8 cm, feet 1.9 cm | hands 3.9 cm, feet 1.8 cm | hands 2.6 cm, feet 1.1 cm |

## Wrists and hands

The five clips made for the wrists and pincers. The wrist turns with the person's hand; the right
pincer opens and closes on a schedule per clip.

| Pour | Drink | Turn knob |
|---|---|---|
| ![pour](media/skills/pour.webp) | ![drink](media/skills/drink.webp) | ![turn knob](media/skills/turn_knob.webp) |
| hands 2.6 cm, feet 1.4 cm | hands 3.7 cm, feet 1.8 cm | hands 2.5 cm, feet 1.7 cm |

| Screw bulb | Hand over |
|---|---|
| ![screw bulb](media/skills/screw_bulb.webp) | ![hand over](media/skills/hand_over.webp) |
| hands 3.6 cm, feet 2.2 cm | hands 2.7 cm, feet 1.3 cm |
