# Unpowered knee fit trial

**Keep the pack and bus disconnected.** The standard thigh traps the knee
servo between two sets of tabs. Use these five alternate prints together for
one left knee. Do not load, power or reuse them in a working robot. The split
parts have no strength or fatigue qualification.

![Exploded left thigh with two removable knee rails and left shin with the ankle pitch cheek removed](media/fit-kit.png)

## Prepare one set

Check the actual servo dimensions, labels, horn heights and usable thread
depth against the [measurement guide](assembly.md#before-printing) first.
Generate the files from the repository root with the CAD dependencies installed.
Choose a new directory each time to avoid mixing revisions.

```bash
python -m cad.fit_kit --host left_thigh left_shin --out outputs/knee-fit-trial
```

Use **one of each**, in millimetres at 100% scale, with the existing black
PAHT-CF. Keep the five pieces and their `fit_only.json` report together.

| File | What to check |
|---|---|
| `fit_only_left_thigh.stl` | Hip yaw seat and fixed side of the knee sleeve |
| `fit_only_left_knee_plus.stl` | Forward knee rail, local servo +Y |
| `fit_only_left_knee_minus.stl` | Rear knee rail, local servo −Y |
| `fit_only_left_shin.stl` | Fixed side of the knee yoke and ankle sleeve |
| `fit_only_left_ankle_pitch_cheek.stl` | Ribbed knee plate and drive side of the ankle sleeve |

The reinforced plate adds about 13.4 g of black PAHT-CF to the left shin.
Look for a solid outer face and a curved recess halfway down the rear edge.
Earlier trial plates with two triangular openings do not have this reinforcement.

## Rehearse insertion and removal

1. With the thigh loose, try the hip yaw case first. Bring each unplugged
   servo in from its drive side, with the drive horn and any required follower
   in place. Check the four existing M2 × 5 positions on the hip yaw case.
2. Leave both rails off while seating the knee. The label and horn should
   clear the opening without flexing the print. Fit both rails from the drive
   side. Check two M2 × 5 screws per rail and four on the fixed side.
   The design allows 0.20 mm at each rail end. A rail must sit flat without
   using the screws to pull it into place.
3. **Keep the long cheek off.** Fit the ankle pitch case to the open shin.
   Check just the four M2 × 5 positions on its fixed side. Keep the thigh
   and shin supported independently in the straight-leg pose.
4. Align the open shin with the knee follower from the inside of the left
   leg. Move it sideways along the shaft to seat it. Do not slide a closed
   shin up the leg. Its plate catches the follower centre screw.
5. Bring the long cheek from the outside of the leg, along the same axis in
   the opposite direction. It must meet the knee drive horn and the ankle
   case together. Check the four remaining ankle M2 × 5 screws and the four
   M3 × 8 positions per knee horn. Check the follower centre screw recess
   and space for the unplugged leads. Verify that the driver can engage,
   turn and withdraw. Stop for interference, misalignment or bottoming out.
6. Reverse the sequence. Record the first point of contact, the narrowest
   gap, any rocking at the split, and the measured screw engagement. Check
   whether all three cases can come out without flexing the tabs. Leave fasteners
   loose for this trial. Skip adhesives, inserts and final tightening.

![Open shin approaching the knee follower from inside and the long cheek approaching the drive horn from outside](media/knee-fit.png)

## What the CAD checks cover

Running `python -m cad.fit_kit` without arguments checks all 19 alternative
mounts without writing prints. The 65 pieces retain all 192 case screw seats.
All 27 individual case paths cleared the simulated insertion sweep with the
retainers off, and the assembled seats passed the overlap check. The model
allows 0.10 mm beside the nominal case during entry.

The [knee check](../cad/knee_access.py) found 6.59 mm³ of overlap when the
closed shin was 6 mm below its seated position. With the cheek off, both
sideways paths passed. The check advances by less than the minimum gap down
to the last 0.001 mm, then tests the seated solids. The final 12 straight
driver paths cleared with all screws seated. These are nominal dimensions.
The check omits plugs, leads, handles and the rest of the robot. It does
not account for print tolerances or strength across the split.

The first full-length ribs hit the rear thigh cover near full knee flexion.
The recess clears the cover by 1.25 mm at 135°. In a separate sweep of the
added material, the nearest moving thigh screw passed within 0.92 mm.
The sweep sampled the knee and ankle pitch every 0.5° and paired ankle
pitch and roll every 1°. Check print dimensions and play before relying on
these small gaps.

**Hold the full print run.** On the standard torso a 3 mm shaft hits plastic
14.4 mm above four shoulder screws and 28.9 mm above two neck screws.
The [torso trial](assembly.md#torso-fit-trial) fits these six screws on their
servos first. The [access audit](build-readiness.md) found 350 straight paths
in the staged trial. Ten M3 positions depend on the dimensions of a short
hex key. The trial changes no purchased parts.

## Strength of the split parts

The stress model uses the 4.3 kg mass limit, nominal joint efforts and
the same assumed 25 MPa yield strength as the standard frame. It meshes
the shin and long cheek independently. The knee drive horn holds one side,
and the follower on the other side can rotate freely about its shaft. The
ankle case couples the prints. No nodes or stress averages cross the seam.
The removable knee rails attach only to the knee case, so the calculation
gives them no credit for carrying load to the hip. The table uses smoothed
stress. The project target is 2.2.

| Part | Governing case on 2 mm mesh | Factor at 2 mm | Factor at 1.5 mm |
|---|---|---:|---:|
| Thigh | Landing | 2.7 | 2.7 |
| Open shin | Landing | 8.1 | 7.9 |
| Reinforced cheek | Ankle pitch torque | 2.21 | 2.30 |

Clamping the knee follower would incorrectly let that side react shaft
torque. On the initial cheek this gave a factor of 2.6. Allowing the
follower to spin reduced it to 1.4 on both meshes. Short ribs moved the
stress concentration partway up the shin. The full-length ribs in this
trial brought the smoothed result just above target.

**Local peaks remain unresolved.** At the ankle end of the reinforced
cheek the raw stress reached 54.6 and 54.2 MPa, over twice the assumed
yield strength. The finer thigh mesh also reached 26.2 MPa under knee
torque. Mesh variation and the idealized rigid contacts affect the result.
The small margin in the table cannot establish a safe working load.

**Loss of wall support is a failure case.** With only the screw bores tied
to the cases, the 2 mm thigh mesh reached 20.5 MPa smoothed stress under
the landing load, a factor of 1.22. Filling the side openings and thickening the
bottom lips of both sleeves still gave only 1.33 on a 2.25 mm mesh. That
variant was discarded. Neither rigid-wall nor screw-only assumptions capture
clearance, bolt preload, slip or progressive contact. Record any rocking and
check which walls actually touch. Printed strength and fatigue remain unknown.

With the CAD and FEA dependencies installed, run the separate
[torso check](build-readiness.md#torso-driver-check), both knee mesh sizes
and the loss-of-support check below. The last command is expected to fail.

```bash
python -m cad.fit_strength --host torso --size 3 --where --check
python -m cad.fit_strength --size 2 --where --check
python -m cad.fit_strength --size 1.5 --where --check
python -m cad.fit_strength --size 2 --screws-only --where --check
```
