# Skills in simulation

Every skill the motion tracker has learned, on the current model. The solid robot is the trained
policy; the translucent blue robot is the reference motion it follows (a human motion generated
with Kimodo and retargeted to the mini). One policy plays all 30 clips, the five newest for the
wrists and pincers: trained 3,000 epochs on Newton with 16,384 robots at once and the servo-load
penalty, then about 1,600 more with tolerances scaled to the mini, a 0-20 ms command delay and the
squat's and pick-up's references rebalanced, on the model with the shells (3.90 kg; about 12 hours
in all on one GPU). The
clips are its replay in MuJoCo on the full servo model (`sim/motion/replay_mujoco.py`: the duty
cycle, back-EMF, pack voltage, a 10 ms command delay and sensor noise), not the training
simulator. Under each clip: the hands' and feet's mean distance from where the reference puts
them, measured relative to the pelvis; a hand is measured at the wrist.

The clips are rendered with `sim/motion/render_tracking.py`; how they are made, trained and scored
is in [sim/motion/README.md](../sim/motion/README.md). This is simulation only; nothing has run on
hardware.

What works and what does not yet:

- **Upright in 29 of 30 clips** in MuJoCo, and in all 30 in Newton. The two-hand wave falls in
  MuJoCo within its first second: the policy lets its feet drift together (the reference keeps
  them 14 cm apart) and the soles catch, and the shoulders and elbows go past stall. The tracker
  before the wrists' clips held it: a gap between the two simulators to close.
- **Walking and turning track closely:** hands 1.8–3.5 cm and feet 2.5–3.9 cm off on the walks,
  turns and start-stop. The sidesteps and walking back cover 90–95% of the reference's distance.
- **The wrists and pincers:** pouring, handing over and turning a knob put the hand within 2.1 cm
  of the reference; drinking and screwing in a bulb overhead within 5.2 cm. The pincer follows its
  schedule (open on the way to an object, closed on it, open to let go) on the right hand.
- **The squat and pick-up stop high.** The reference lowers the pelvis to 0.15 m; the robot stops
  at 0.26 m. The deep squat is not learned yet.
- **The arm gestures** (arms raise, clap) put the hands 4–5 cm off.
- **Servo load.** In MuJoCo the hardest-working joint (a hip roll in most clips) runs at
  19–71% of its servo's rated torque, RMS over the clip.

## Walking and turning

| Walk | Walk slow | Walk back |
|---|---|---|
| ![walk](media/skills/walk.webp) | ![walk slow](media/skills/walk_slow.webp) | ![walk back](media/skills/walk_back.webp) |
| hands 2.9 cm, feet 3.1 cm | hands 2.9 cm, feet 2.5 cm | hands 2.7 cm, feet 3.0 cm |

| Jog | March | Start stop |
|---|---|---|
| ![jog](media/skills/jog.webp) | ![march](media/skills/march.webp) | ![start stop](media/skills/start_stop.webp) |
| hands 3.5 cm, feet 3.9 cm | hands 2.0 cm, feet 3.7 cm | hands 2.1 cm, feet 2.8 cm |

| Carry walk | Side left | Side right |
|---|---|---|
| ![carry walk](media/skills/carry_walk.webp) | ![side left](media/skills/side_left.webp) | ![side right](media/skills/side_right.webp) |
| hands 2.9 cm, feet 3.1 cm | hands 2.0 cm, feet 3.6 cm | hands 2.5 cm, feet 3.4 cm |

| Turn left | Turn right | Turn in place |
|---|---|---|
| ![turn left](media/skills/turn_left.webp) | ![turn right](media/skills/turn_right.webp) | ![turn in place](media/skills/turn_in_place.webp) |
| hands 2.7 cm, feet 2.9 cm | hands 3.1 cm, feet 2.9 cm | hands 1.8 cm, feet 2.7 cm |

## Whole body

| Kick | Squat | Pick up |
|---|---|---|
| ![kick](media/skills/kick.webp) | ![squat](media/skills/squat.webp) | ![pick up](media/skills/pick_up.webp) |
| hands 2.8 cm, feet 2.9 cm | hands 8.9 cm, feet 6.1 cm | hands 4.3 cm, feet 4.1 cm |

| Bow | Dance sway | Idle |
|---|---|---|
| ![bow](media/skills/bow.webp) | ![dance sway](media/skills/dance_sway.webp) | ![idle](media/skills/idle.webp) |
| hands 3.2 cm, feet 1.5 cm | hands 3.0 cm, feet 2.6 cm | hands 0.9 cm, feet 2.3 cm |

| Look around |
|---|
| ![look around](media/skills/look_around.webp) |
| hands 1.8 cm, feet 2.3 cm |

## Arms and gestures

| Clap | Wave | Wave both |
|---|---|---|
| ![clap](media/skills/clap.webp) | ![wave](media/skills/wave.webp) | ![wave both](media/skills/wave_both.webp) |
| hands 5.1 cm, feet 2.8 cm | hands 2.9 cm, feet 2.0 cm | hands 40.3 cm, feet 31.0 cm |

| Point | Reach forward | Arms raise |
|---|---|---|
| ![point](media/skills/point.webp) | ![reach forward](media/skills/reach_forward.webp) | ![arms raise](media/skills/arms_raise.webp) |
| hands 2.8 cm, feet 2.1 cm | hands 5.2 cm, feet 1.3 cm | hands 4.4 cm, feet 1.2 cm |

## Wrists and hands

The five clips made for the wrists and pincers. The wrist turns with the person's hand; the right
pincer opens and closes on a schedule per clip.

| Pour | Drink | Turn knob |
|---|---|---|
| ![pour](media/skills/pour.webp) | ![drink](media/skills/drink.webp) | ![turn knob](media/skills/turn_knob.webp) |
| hands 1.7 cm, feet 2.0 cm | hands 5.2 cm, feet 2.0 cm | hands 2.1 cm, feet 1.9 cm |

| Screw bulb | Hand over |
|---|---|
| ![screw bulb](media/skills/screw_bulb.webp) | ![hand over](media/skills/hand_over.webp) |
| hands 5.0 cm, feet 1.8 cm | hands 1.6 cm, feet 2.0 cm |
