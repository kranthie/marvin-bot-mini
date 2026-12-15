# Decisions

Settled decisions, newest first, with the reason and the alternatives considered.

## 2026-12-15 — Test assembly paths, structural assumptions and travel separately

Pre-fit the first rear screw pair on each of three torso servos in the
[experimental set](assembly.md#torso-fit-trial). This avoids drilling through
the opposite screw seats. Mesh each half of the shin separately. A bond
across that split would create a load path the print does not have.
Allowing the knee follower to turn reduced the initial drive plate’s
modeled strength factor from 2.6 to 1.4. Reinforce the drive side all
the way to the knee, with a recess for the thigh cover at full bend.
Keep the [trial](fit-kit.md) unpowered. The local peaks exceed the assumed
yield strength and losing sleeve wall support puts the thigh below target.

Add a 20 cm peak horizontal travel check alongside the existing 20 cm
body-relative check in the library review. The rebuilt sidestep could miss
its path by 24.83 cm while tracking the limbs relative to the pelvis.
Correct lag during lateral steps and retain the frame inspector’s tighter
8 cm sustained travel diagnostic. Repeating the high-voltage test with
seed 14 shortened the longest torque burst from 60 ms to 22 ms.
In the [tabletop trial](skills.md#tabletop-pick-up)
allow the block to settle between the pads before lifting.

## 2026-12-15 — Hold standard prints and isolate the experimental mounts

An installed pose can be collision-free even when the servo has no way into
the sleeve. The [insertion audit](build-readiness.md) found 21 such cases.
Keep the [unpowered knee trial](fit-kit.md) separate from normal exports.
It preserves the existing screw seats and purchase list. Fit, tool access
and strength still need verification before changing the released geometry.

## 2026-12-15 — Keep precision replay optional

[Precision assistance](precision.md) reduces flagged intervals by 64% in
the nominal replay and clears the rebuilt sidestep. It also increases
horizontal path error on some clips. Keep the original gallery and weights
while the remaining frame errors are under review. The hip torque burst in
the first trial is covered by the [later retest](precision.md#repeat-the-stress-case).

## 2026-12-15 — Check the driven feet and keep the tabletop grasp separate

Guard the printed feet as well as the hands. Check what the delayed servos
actually did every 2 ms. Limiting commanded angles alone left 797 ankle-roll
samples outside the range across five trials of the full library. Braking near
the stops eliminated those excursions. The [rebuilt library](reframe.md#rebuilding-the-targets)
still has a left sidestep collision. Retain the published references.

Bound the leg corrections together during a deep stance. Keep the analytical
planner as the default because the [trained alternative](assist-training.md)
showed no consistent tracking advantage. The human pick-up keeps the grippers
above the ground. Test a [free block on a stand](skills.md#tabletop-pick-up)
separately so grasp success requires sustained contact and lift.

The [build audit](build-readiness.md) found straight driver obstructions that
the installed fastener check cannot detect. Verify the tools on a dry fit before
committing the remaining stock. No hardware changes were made.

## 2026-12-15 — Keep the references and correct servo commands

Use [assisted replay](../sim/motion/README.md#assisted-replay-on-reframe) for the
Reframe gallery. Keep the original weights, fitted motions, hardware and geometry.
The unassisted policy commanded too little knee flexion. The short retraining trial
recovered about 1 mm of a roughly 110 mm miss. A two-foot stance controller with
ankle feedback reaches both depth targets within 2 mm on the delayed servo model.
Keep the unassisted replay available for comparing learned policies.

Steer the arms only near a predicted collision. Blending the reference into every
arm command improved local wrist tracking but increased peak horizontal pelvis error
in carry walk from 69 to 191 mm. The local correction keeps the other 28 clips’
mean horizontal error near 18 mm and clears the selected hand pairs. Check the
result with the original CAD solids every 2 ms and review each deep motion’s full
height trace and time at depth. [Results and limits](skills.md).

## 2026-12-15 — Compare full-rate motion on the current geometry

Keep the v8b weights and original library as a reference when changing the frame.
Use the current joint locations for both robot panels in the [gallery](skills.md).
The offline CAD check now reads the target and replay independently at their original
sample rates. Six unassisted replays touch the right hip bracket even though all 30 original
targets clear it. Passing the upright check alone cannot qualify a clip for hardware.

The [short retraining trial](reframe.md#does-short-retraining-help) improved some
tracking measures but still missed the depth targets. It also had more hand contact
than the unassisted baseline. Keep the new checkpoint experimental. Enable command
limits explicitly for comparisons so earlier results can be reproduced.

Generate previews in `outputs/renders/`. Publishing a still or clip requires an
explicit destination. The scene export can apply the same colour masks as the
optional two-colour prints. The browser viewer uses the foot geometry for its
stance and follows the coupled shoulder limits from `robot.yaml`.

## 2026-12-15 — Check the mesh and report local stress separately

Keep the original smoothed-stress criterion so the frame revisions can be compared.
An invalid volume mesh or an unfinished load case must fail the analysis. One
shoulder mesh generated 109 nearly flat tetrahedra and a second would have required
billions of smoothing pairs. Report each load’s raw peak on request and flag any
peak reaching assumed yield even when smoothing gives a passing factor. The
[torso screw tab and shoulder checks](reframe.md#structural-screening) show why both
measurements matter.

## 2026-12-15 — Make Reframe the default and leave the hips open

Keep the white torso and limb covers, recessed visor, black load-bearing frame and
two-piece wrist cuffs. End the leg covers at the thighs. Removing the pelvic belt
and both hip pods also removes their screw bosses and the front latch rail. The
pelvis, waist bearing surfaces and both hip joints remain. The open sides leave
more room for the wrists and expose the moving hardware for the first fit checks.

Keep the purchase workbook unchanged. The generated print list and checklist omit
those three covers, leaving three screw and insert pairs spare. The older skill
gallery records the original Mini. Use the [current motion tests](reframe.md#motion-tests)
to assess the new frame and repeat bench and structural checks before powered use.

## 2026-12-15 — Split the black frame across the existing spools

An all-PAHT-CF frame needs about 1.07 kg before supports. Reserve the 1 kg spool for
the legs, pelvis, torso and ribbed shoulder yokes. Assign the remaining rigid frame
parts to black PETG. Keep the purchase workbook intact and check the part assignments
and filament totals in the print export. The [design review](reframe.md) gives the
stock estimates, stress checks and outstanding hardware tests.

Give the shoulder cable a straight run behind the yoke and leave room for the full
battery strap thickness. Reinforce the moving jaw and taper its outer edge to clear
the hip screw. A blocked grip at full stall exceeded the stress target even after
reinforcement. Model both grippers with a 60% limit pending a physical load test.

## 2026-12-15 — Bring the Max V2 styling to the existing Mini kit

Keep the rectangular visor, matching brow and chest stripe, and tapered calf profile from
Max V2. Use two colours of PETG for passive markings within the original parts. The
ordinary STL remains complete for a single-colour printer. This keeps all hardware,
quantities and printed part identities unchanged. Consolidating the openings on the rear
computer panel leaves a thermal test outstanding. See the [design review](reframe.md).

The pelvic guard shares the original snap rail and front screw. Keep it narrow between
the hip brackets and wrap the side guards under them. The hand passes within about
1.1 mm of the curved edge at the inward roll limit. Keep the cuffs separate across
the wrist joint so the palm can turn and the gripper lead can flex.

Retain the fitted harness and adjust the thigh plug exits, shoulder bend and boost lead.
The automatic route on the new panels requested two extra 300 mm leads. Save a candidate
separately if a future routing pass differs from the documented stock. The ankle check
now includes the intermediate pitch where the follower screw needed a local shin relief.

## 2026-12-14 — Reframe prototype on the original purchase list

Keep the leg lengths, joint order, servo IDs and purchased stock fixed. Move waist yaw up
14 mm and back 8 mm to clear both the thigh and its installed motor, then trim the shell
edges around the swept volume. The tradeoff is a higher, more rearward centre of mass.
A 60 mm foot preserves the 100 mm length and widens the lateral support area. Use a separate
print export and keep the source workbook intact. See the [design review](reframe.md) for
the before-and-after measurements, test cases and remaining work.

Add a 130° knee squat and recovery to the torque checks. Require at least 0.25 continuous
seconds at or below 145 mm so a single dip cannot pass the depth check. This provides a
repeatable comparison with the 133 mm tracking target while leaving some knee travel.
Keep the 120° case for continuity with earlier runs.

## 2026-12-14 — Verify the load path in the torque check and screen deep hip flexion

The five quasi-static MuJoCo cases now check which links bear weight at every physics step
after the first 0.5 s. A link counts when its floor-normal load reaches 1% of body weight.
The push-up and sit-up require both palms and both feet. Stand, squat and crouch-rise require
both feet and must finish within their standing tilt and height limits. The crouch-rise starts
with its palms about 14 cm above the floor. An empty-pack regression with the shoulder and elbow
drives disabled showed why the support check matters. The push-up settled onto a forearm while
every reported peak and RMS torque stayed within the rule.

All five cases pass at 10.5 V on both the 3.88 kg bare and 4.23 kg covered models. At the end
of the covered push-up, each palm carries about 11 N and the elbows run at 0.95 N·m RMS over
the hold (rated 0.98 N·m). Each palm carries about 18 N in the covered sit-up, with the
shoulders at 1.22 N·m RMS (rated 1.57 N·m).

The v8b squat and pick-up references reach 120° hip pitch. On the covered model, the thigh
and torso collision boxes overlap by more than 2 mm in 61 of the squat's 285 frames and 38
of the pick-up's 285 frames. Intersecting the solids built from the CAD source in their posed link
frames finds 74 squat and 46 pick-up frames above the existing 0.05 cm³ per-pair tolerance.
In both clips the worst pair is the right thigh frame against the front belly shell
(0.423 cm³ in the squat, 0.255 cm³ in the pick-up). The other 28 v8b references have no
thigh-to-torso overlap. With neutral hip roll and yaw, the left thigh cover starts to overlap
the belly by 108° of hip pitch. At 112° both the frame and its cover exceed the tolerance.
Hip roll, yaw and torso rotation affect the clearance. The v8b replay reaches only 49.1°
of hip pitch in the squat and 50.2° in the pick-up.

Run `python -m cad.check_thigh_clearance /path/to/*_retargeted.npz` after fitting a new
reference. It reports the frame counts, peak volume and part pair and fails above the CAD
tolerance. A trial fit that cleared the simulation boxes still exceeded the CAD tolerance in
26 squat frames and four pick-up frames.

The accepted reference fit uses a 12 mm target between the torso and thigh boxes and constrains
pelvis height corrections to 3 cm during the solve. Smoothing across neighboring poses and
reapplying the servo speed limits kept both revised motions within the empty-pack torque and
speed envelopes. The printed thigh and torso parts cleared in every frame of both clips. The
current tracker still stops high on both motions. [Reference fit, remaining foot slip and replay measurements](../sim/motion/README.md#fitting-deep-poses-around-the-belly-cover)

## 2026-12-11: the servos weighed; the mass limit raised to 4.3 kg

One STS3250 was measured against the CAD (`cad/sts.py`): the case's length, width and depth, the
raised end, both label covers, both horns' faces, diameter and hole circle, the shaft's place and
the face holes' places all match the figures the frame was drawn round, so no part changes. The
plugs and the face holes' depth were not measured and stay as drawn; the STS3215 shares the case.

Weighed with both horns, the STS3250 is 80 g and the STS3215 60 g, against the 74.5 and 55 g of
the datasheet and the listing. The horns were not counted anywhere else, so the servos' masses in
`actuators.yaml` are the weighed ones. That adds 0.14 kg: 3.88 kg bare and 4.23 kg with the
shells, over the 4.1 kg limit (R2). The limit was set where the torque checks only just passed
(the sit-up's shoulder at 1.56 of its 1.57 N·m rated RMS at 4.06 kg); since the hand poses were
eased (2026-12-03) the checks pass with margin, and at 4.23 kg on an empty pack the sit-up's
shoulder is at 1.22 N·m. The limit goes to 4.3 kg, the torque checks still deciding.

On the heavier model the policies hold without retraining. Flat v9c passes all ten walking checks,
the knees at 49-66% of rated while walking (48-65% before) and no time over the torque rule
longer than 26 ms. Tracker v8b keeps all 30 clips upright, the hands and feet within 0.1 cm of
their figures at 4.08 kg and the hardest-working joint at 26-64% of rated (24-62%).

## 2026-12-06: tracker v8b stays; the deeper-squat trackers run too hot or fall

Two trackers were tried against v8b on the current model (4.08 kg). In both, the hip pitch and
knee get an action scale of 1.0, so the policy reaches a deep squat's targets with about 2 units
of action rather than about 5. Both were scored on the MuJoCo replay with the shells:

- **v11** was warm-started on the fitted clips for 800 epochs at the 4.06 kg model. It goes deeper:
  the pelvis reaches 0.18 m in the squat and 0.22 m in the pick-up, against 0.24 and 0.25 m.
  It also tracks as well as v8b, with the hands and feet 3.2 and 2.3 cm off on average, and all
  30 clips stay upright. But it works the servos harder. The hardest-working joint runs at 30-75%
  of rated RMS against v8b's 24-62%, the jog's hip pitch being the worst.
- **v12** was warm-started from v11 on the current model for 1,200 epochs. The servo-load
  penalty was doubled to a weight of 1.0, and it charges from 40% of rated rather than 50%. The
  penalty cooled it to 19-48% of rated, but the tracking got worse. The jog falls at 7.6 s, the
  squat stops at 0.25 m again, and the hands are 4.8 cm off on average.

v8b stays the tracker. Training v12 was cut to 4,096 robots at once because other training shared
the GPU.

## 2026-12-05: the docs' renders path traced in Isaac Sim; the clips replayed on the current model

The README's still and every animation in the docs are now path traced in Isaac Sim
(`tools/render_isaac.py`) instead of drawn with MuJoCo's rasterizer: a plain studio sweep with a key,
a fill and a rim light, the floor in faint 10 cm squares so a walk shows its travel, and the
tracker's reference as a translucent magenta ghost (7% opacity per surface, matte and without
reflections: at 8% with glassy reflections, or at 0 but still drawn, it hid the robot; a light blue
at 4% was too faint against the grey-blue backdrop). The scenes are written in
this repo's environment (`sim/mujoco/scene.py`, through `render_tracking.py scene`,
`render_robot.py --scene` and `check_policy.py --scene`), so the MuJoCo renders stay as the way to
draw the same scenes without Isaac Sim, which is NVIDIA software under its own licence, not open
source. Also compared and not taken: Blender Cycles (no better than Isaac Sim's look here) and the
tuned MuJoCo renderer (fast, but flat next to path tracing); real-world scenes (NVIDIA's own and
photo backdrops), which read the robot's size well but whose assets mostly have no licence to
publish renders of.

The skill clips were rendered from tracker v4 on the 4.06 kg model and were never redrawn after
tracker v8b replaced it (the 2026-12-01 entry). They are now v8b's MuJoCo replay on the current
model (4.08 kg, the pack in the chest): all 30 clips upright, hands and feet within 0.1 cm of
v8b's figures at 4.06 kg, and the hardest-working joint 24-62% of rated (58% at most before). The
walking policy (flat v9c) also passes all ten of its checks on the current model.

Corrected on 2026-12-06: this entry first said v9c runs hotter on the current model and should be
retrained, comparing it with the 39-44% of its first results. Those came from the check before
the 2026-12-01 review (no sidestep, the commands a step late, the braking capped). Run with
today's check on the 4.06 kg model it was trained on, v9c gives the same figures as on the current
one: the knees at 50-65% of rated while walking, the hip rolls up to 67% in the sidestep, and the
turn and the sidestep at 5-8 steps a second. The model's changes did not make it hotter. A
fine-tune on the current model (flat v10, 1000 iterations from v9c) was no cooler and fails one
check (with the shells on a full pack, a knee above the rule for 52 ms), so v9c stays the walking
policy.

## 2026-12-03: the electronics' places checked against their makers' drawings

The electronics fit (the entry below) took several places as guesses. Checked against the makers'
documents, scaling NVIDIA's carrier board figure where it gives no dimensions (SP-11324-001,
figure 4-1, which dimensions only the 100 x 79 mm outline: the places are good to about 0.3 mm):

- The computer's mounting holes are where the standoffs are, within 0.1 mm (the board has two
  more, 6 mm below, unused). Its ports run down the left edge from the top: the DC jack, the
  DisplayPort, two stacks of two USB-A, the RJ45 and the USB-C, all inside the side frame's
  cut-out. The cables now end at them: the 19 V lead at the jack, the three USB leads at the
  upper stack's two ports and the lower stack's upper one.
- The 40-pin header is along the bottom edge, not the side, and no cable can pass under the
  computer (the floor) or in front of it (3.3 mm to the belly shell). The IMU's cable now comes
  back in through the right side frame's window beside the computer's bottom corner and runs
  along the board's face, under the module, to the header: 0.42 m, so it needs a 450 mm cable
  (the BOM's 150 mm one was too short). Which end is pin 1 is to read off the board.
- The camera connectors are on the top edge, as drawn; the ribbon goes to CAM1, the one nearer
  the ports (the shorter run from the neck).
- The bus adapter (A)'s USB-C and servo sockets are at opposite ends of their edges, so the
  board's way up decides which end its USB-C is at: the two leg adapters had the impossible ones.
  They are swapped, the USB-C 9.5 mm from its end, and the USB leads rerouted.
- A 22 mm XB2-class e-stop takes 42.5 mm from the panel's front face, 0.7 mm more than drawn,
  and its body is about 30 x 40 mm, inside the drawn room: its tip now sits in a 1 mm pocket in
  the middle plate's back face. Its base has no square corners to touch the back shell.
- No 22.5 x 15 x 16 mm relay switching 30-40 A was found (the 40 A automotive ones are 26 x 25 x
  22 mm). A sub-miniature PCB relay (Hongfa HFKC class, 12.9 x 12 x 9.9 mm, 30 A switching, 20 A
  carried, the fuse's rating) fits inside the room drawn, which stays for a micro-ISO-footprint
  one. Its figures are from a distributor's listing.
- The boost regulator is 40.6 x 15.2 x 5.5 mm (its maker's drawing), as drawn.

The skeleton's IMU mass moved to the back wall with it, and the Isaac Lab model was converted
again. Still to check on the parts: the places above, pin 1, the USB-A heads' size (no listing
gives it), and the adapter's tallest part.

## 2026-12-03: the pack in the chest, the boards behind the computer, every cable routed

Drawn at their real sizes, the electronics did not fit where the frame had left room for them:
the pelvis's front plate (28 x 35 mm) was to carry the IMU and both leg bus adapters (42 x 33 mm
each, 11 mm tall with the DC jack), the chest's 60 x 34 x 21 mm the upper adapter, the relay,
the fuses, the terminal strip and the boost regulator, and the battery's bay had no room for its
BMS. A map of the free space inside the shells found the chest in front of the computer's top
mostly empty (about 92 x 55 mm, 24-27 mm deep, inside the chest's bulge) and the bay behind the
computer 32.5 mm deep, but no single place holding three adapters: the three buses stay (one per
leg keeps 100 Hz within reach, 2026-11-09), so something had to move. Now:

- **The pack in the chest**, on the chest plate (which now reaches the top plate) in front of the
  computer's top: on a ledge, between two side lips, held by two hook-and-loop straps round the
  lips' front edges, its BMS on its front between the straps. It comes out of the front with the
  chest shell off. Its 0.22 kg moves 52 mm forward and 77 mm up, the centre of mass about 3 mm
  forward and 4 mm up: flat v9c passes MuJoCo's ten checks at 10.5, 11.1 and 12.6 V and rough v2
  climbs 1.5 cm stairs, unretrained.
- **The boards behind the computer**, in the pack's old bay: the three adapters and a 33 x 42 mm
  perfboard power board (relay, the two fuse holders, terminal strip, the upper bus's four
  headers), each on four printed standoffs on the middle plate's back face (now solid), 7 mm off
  it so the cables pass behind the boards. The USB leads go out through the left side frame's
  window to the computer's ports.
- **The boost regulator outside the left side frame**, behind the ports, under the belly shell
  (5.6 mm thick where 7.5 mm are free), its lead forward to the computer's jack.
- **The IMU on the inside of the pelvis's back wall**, behind the waist servo: the front plate
  carries the hip girdle's screw boss and snap. The policies read only its gyro and orientation,
  the same anywhere on the pelvis; the simulations' IMU site moves there.

`cad/electronics.py` draws every board, the pack, its BMS and straps, the e-stop and the boost as
hardware of the part they are on, so the clearance check holds them clear of the frame, the
shells, the servos and each other through every pose (it found the e-stop's square base touching
the back shell below the pod: drawn with 4 mm chamfered corners, to check on the real switch).
`python -m cad.wiring` now also routes the electronics' cables (the pack's lead, the USB leads,
the IMU's cable, the camera's ribbon, the boost's leads, the e-stop's wires) round them, and
holds those with 10 mm hook-and-loop ties through printed strap loops (a bridge on the frame the
tie threads under), 19 in all; the servo leads keep their snap-in clips.
`tools/render_wiring.py` draws it all ([media/wiring.png](media/wiring.png)). The shells are
fitted round the frame without the pack's lips and the strap loops, so they keep their shape.

The torso frame is 30 g heavier (the solid middle plate, the taller chest plate, the lips and the
standoffs) and stiffer: its stress check reads SF 3.2 (it was 2.1, under the 2.2 target, with the
ports' cut-out). The robot is now 3.74 kg bare and 4.09 kg with the shells, 15 g under the 4.1 kg limit (R2). The leg chains' first leads now cross the
waist (300 mm), the waist's is 300 mm, so the bought leads are 5 x 300 and 5 x 400 mm.

Not yet known: where on the board the computer's USB ports, jack and 40-pin header are (the
routes end where they are taken to be), whether 90-degree USB-A heads fit the 10 mm between the
ports and the belly shell, and the real switch's base.

Alternatives: one adapter for both legs (one fewer board, but the legs' bus at 26% of the cycle
and no room for 100 Hz), the boards stacked two deep in the chest (25 mm deep, two adapters need
30), the adapters behind the pelvis (they would take the falls and the sitting), a smaller
home-made adapter (untested), and the IMU on the torso with the waist's angle taken out in
software.

## 2026-12-03: the torque check's sit-up and push-up eased to what the arms hold

Since the palms and jaws went on, the arms no longer hold the two hand-loaded poses within their
rated torque RMS with the shells on (4.05 kg): sitting leaning back on the hands with the base
pitched back 60°, the shoulder pitch runs at 1.72 of 1.57 N·m and the elbow at 1.06 of 0.98; face
down with the elbows bent 60°, the elbow at 1.00 of 0.98. Peaks stay within the rule (83% at
most). The check now holds the sit-up at 50° (shoulder 1.16 N·m RMS, elbow 0.68) and the push-up
with the elbows bent 55° (elbow 0.90). At 55° the sit-up still fails (1.68), so the margin is in
the last few degrees, where the hands take most of the weight off the seat.

What it asks of a get-up: from the back, the robot must not lean further than 50° onto straight
arms for long, and from the front it keeps its elbows straighter than 60° while on its hands.
A held load past rated heats the servo rather than stalling it, so a brief pass through the
deeper poses is within the peak rule; what the check rules out is resting there. A trained get-up
policy is checked again for its own dynamic loads when it exists.

Alternatives: keep the deeper poses and leave the check failing until the robot is lighter or
the shoulder stronger (a larger servo or a gear stage), which holds up phase 1's order gate for a
pose the get-up can avoid.

## 2026-12-02: two steel eye bolts in place of the carry handle; the e-stop unguarded

The printed carry handle (decisions 2026-11-30) gives way to two bought M6 eye bolts (stainless,
machine thread, a 13 mm eye) on the back where its posts were, 44 mm either side of the middle and
above the e-stop. A rope ties through them to secure the robot: phase 3 hangs it from a stand and
phase 4 starts walking on a tether. Closed eyes, not open hooks, so the rope can't slip off. Each
is screwed from outside through the back shell into a nut trapped in a printed boss on the back
plate's corner, where it joins the side frame. The nut's slot is open at the bottom and closed
front and back, so the bolt can't be pushed in or pulled out; threadlocker stops it turning once
its eye stands upright, 1.5 mm off the shell, so the eyes stand 26.5 mm out of the back.

That gives up the handle's other job. The e-stop's head stands 30.5 mm out of the back, past the
eyes: lying on its back, the robot rests on the head, which stands 7.6 mm past the plane of the
eyes and the hips (measured on the CAD), so a fall on the back latches it off. Eyes standing as far
out as the handle's grip (51 mm) kept the head 18.8 mm off the floor; almost flush eyes were
chosen instead, and the e-stop is left unguarded: a fall on the back stops every servo, which is
safe, and someone twists the head to release it before the robot gets up. The model has a
collision box on the head now, so the simulation lands on it too.

The bolts are steel, so they are checked by hand, not in `cad/fea.py`, whose handle case goes.
Held by a rope through both eyes at twice the robot's weight, each takes 40 N at 21 mm from the
back plate: 860 N·mm on the M6 thread's 4.9 mm core, 73 MPa against about 450 MPa for A2-70
stainless, a safety factor of 6. The bosses take the bending over the bore's 14.5 mm: an estimate,
not stress-checked.

The handle's 57 g goes, the bosses add 8 g and the bolts and nuts 43 g as drawn (to weigh): the
robot is 4.05 kg with the shells (was 4.06). The policies are not retrained for a change this
small.

## 2026-12-02: 3 cm stairs are beyond the torque rule; rough v2 stays the rough-ground policy

Every rough policy trained on the model with the handle (4.06 kg with the shells) stops at the
foot of 3 cm stairs, while rough v2, trained on the 3.9 kg model, still climbs them on the current
one. Isaac Lab's own stairs check (`sim/isaaclab/check_stairs.py`) agrees with MuJoCo's, so the
policies learned to stop; the MuJoCo terrain map is not misreading them. Undoing each of the
review's training changes (decisions 2026-12-01) one at a time did not bring the climb back, and
neither did the torque penalties: with the burst penalty at a quarter one seed climbed and the
next did not, and with it and the torque-rule penalty off neither seed climbed. The one run of
thirteen that climbs holds a knee above the rule's peak for 58-128 ms (allowed 50), as rough v2
does for 54-62 ms. So at this weight, climbing 3 cm steps costs a servo burst past the rule, and
which way a fine-tune goes is down to the seed. Rough v2 stays the rough-ground policy, rated for
1.5 cm steps; 3 cm waits for a lighter robot or a looser rule backed by the servo bench test.
Untried: a target position past the steps (Zero's failed stairs attempts tried clearance and
forward-progress rewards).

## 2026-12-01: a review of the code against Marvin Bot's and Zero's; what it changed

A read of the whole repository and a comparison with Marvin Bot's (the parent, whose simulation
code the mini's is a superset of) and Marvin Bot Zero's (a sibling on other actuators, which had
fixed some of the same checks). What changed:

- **The checks.** The clearance check now holds the arm against the pelvis and a straight leg:
  hanging straight, the hand met the hip's pod below 4° of shoulder roll, so the coupled limit is
  raised to 4° within 10° of the arm hanging (it had been -2°). The stress check had silently
  skipped the black PETG parts (the palms and jaws: the palm reads SF 8.8); a material with no
  yield figure is now an error. The torque check runs with the shells too (the sit-up's shoulder
  at 1.56 of 1.57 N·m rated at 4.06 kg). A test holds the collision boxes to the parts (below), the
  lead counts copied into the assembly guide and the BOM are checked against the routes, and
  coupled limits are validated. Marvin Bot's stress-model test is ported.
- **The collision boxes**, the design brief's guesses until now, are fitted to the CAD with the
  shells: the knee was uncovered between the thigh's box and the shin's, the torso's box was 14
  cm wide where the belly is 10.6 cm, the head's stood 2 cm above the head, and the palm's stopped
  1 cm short of the fingertips. In the clearance check's poses the old boxes overlapped in 14
  places the parts clear (the arm could not come in against the chest as far as the real one);
  the new ones in none.
- **The walking check** (`sim/mujoco/check_policy.py`): the stairs are 2 m wide and the fall test
  measured the floor under the robot by x alone, so a robot beside them was "fallen" (Zero's
  fix). It can steer on the stairs (`--steer`), sidesteps, saves the joint torques
  (`--save-torques`), delivers commands with the delay asked (they arrived one physics step
  late), and no longer caps the servos at the URDF's effort (MuJoCo read it as a joint force
  limit, so a braking servo was held to stall while the statistics used the model's torque). The
  re-check of the rough policies is in sim/isaaclab/README.md.
- **Training.** Two reward terms (the sustained-torque average and the burst timer) were meant to
  start each episode at zero and never did: Isaac Lab counts the step before the rewards and zeroes
  the counter after, so they carried a fall's heat into the next episode (Marvin Bot's too). The
  pack voltage was drawn per servo model, so one robot could have its legs on an empty pack and
  its arms on a full one; it is now one per robot. The tasks train on the model with the shells
  from its own USD (the bare one with `MARVIN_BOT_MINI_BARE=1`), and the exported policy records
  which. The flat task's committed burst weight is flat v9c's. The neck servos' 30% torque limit
  reaches the URDF and every simulation's servo (it had been in the stress check only), and the
  servo friction terms, empty until the bench fit, are read by all three simulators.
- **The tracker's clips.** The balance step clipped the legs to the full ranges, undoing the
  servo fit's margin (the squat's hip at 120.0°), and levelled each foot to its own height (the
  drink's right foot hovered 1.1 cm all clip, labelled down). The standing start blended the leg
  joints with the pelvis held, which slid the feet 0.7-4.4 cm while their labels said planted and
  stood the walking clips 2-3 cm above their floor; it now solves the legs to hold the first
  frame's feet (0.0 cm of slide, 0.1 cm of height). The feasibility check counts frames the floor
  cannot hold up and planted feet that slide, and lets a braking servo have more than stall. The
  MuJoCo replay fails a clip with a body over 20 cm from its reference, as training does. These
  change the clips tracker v8b trained on: it is retrained next, with the squat's depth.

Open: the thigh meets the belly's front shell past 110° of hip pitch (the range is 120°); trim the
shell or cut the range. Not taken from the comparison: Zero's squat clip made shallower and more
upright (the mini's limit at the squat is not torque), and its reference collision geometry
from the CAD (the boxes here are fitted and tested instead).

## 2026-12-01: tracker clips fitted to what the robot can do; the two-hand wave holds

The two-hand wave fell in MuJoCo, and a check of every reference frame (`check_feasibility.py`:
joint ranges, self-contact, the floor's balance by inverse dynamics with the contact forces in a
friction cone, and torque and speed against each servo) showed the clip itself was feasible: the
policy had never learned it. It started with both arms overhead and the policy dropped them on
the first step, ending its episodes at once, and the evaluation only watched the pelvis, so the
clip passed and was drawn less often. The check also found references putting the hands through
the head and the chest and the feet through each other, the shoulder twist at its end, the neck at
its look-down end, and the wave's wrist faster than its servo. Following ProtoMotions' and
mjlab's practice: the retarget now keeps the head, trunk and legs out of the arms' way and the
legs apart, holds every joint 0.05 rad inside its range and under 70% of its servo's no-load speed
(empty pack); `fit_servos.py` does the same for the neck, wrists and pincers and starts every clip
from standing; the policy's inputs are clamped at 20 (5 before); and a clip fails its evaluation
when any body strays over 20 cm from the reference (ProtoMotions' deployed tracker fails at 50 cm
on a robot over twice the size).

Tracker v8b (3,000 epochs from v4 on the fitted clips) holds all 30 clips in MuJoCo, the
two-hand wave's hands 8.8 cm from the reference (41 cm and a fall before), and becomes the
tracker. The cost: the other clips track 1-3° worse in joint angle, and the squat's and
pick-up's hips bend about 10° less (pelvis 0.24 against 0.23 m). The second 1,500 epochs won back
only part of that, so more of the same training is unlikely to close it; the squat's depth,
which no tracker has reached (reference 0.15 m), needs its own work.

## 2026-11-30: a recorded get-up for the tracker does not work; parked

Two get-up clips were generated with Kimodo (`generate_kimodo.py`'s getup group: from the back
and face down; both pass `check_clips.py`'s new checks, lying at the start and standing at the
end) and run through the pipeline, which needed three changes for clips that lie down:
`retarget_mini.py` scales the trunk along the body's axes, not the world's (a lying trunk was
squashed to the shoulders' width scale); `fix_sole_height.py` puts the lowest point of any body
on the floor in every frame (the scaled-down hips lie lower than the robot's trunk and carry
handle let it, and the standing end floated 5 cm up); and `fix_balance.py` leaves them alone.
Tracker v5 (1500 epochs from v4, the two clips drawn four times as often) failed both in every
evaluation: in MuJoCo it got halfway up from the front and fell back, and never rose from the
back, the shoulders at 30-40% over rated. Played at half speed (`slow_getup.py`), v6 failed the
same way by epoch 400 and was stopped.

The clips themselves cannot be followed: face down, for about 7 s only the palms touch the floor
while the knees and feet hang above it (a person kneels there; on the mini's proportions the
knees do not reach), and from the back the robot stands on its feet with the centre of mass
behind them. Like the squat's, but beyond what `fix_balance.py` does. The likely way on is a
get-up keyframed on the mini's own model, each pose checked for what touches the floor, balance
and servo torque, for the tracker to learn; parked for now. The clips stay out of the tracker's
set, and v4 stays the tracker.

## 2026-11-30: walking v9c on the model with the handle; the get-up not solved yet

On the model with the deeper back, the e-stop and the carry handle (4.06 kg with the shells, the
mass further back), flat v5 failed three of its five MuJoCo checks: a knee over the torque rule
for 52-68 ms at a stretch (50 allowed). Fine-tuned from v5 with the torque-burst penalty, 1000
iterations at -2 and 500 more at -3, flat v9c passes all ten checks, with and without the shells,
which no earlier policy did, and becomes the walking policy. At -4 the policy kept the rule but
turned too slowly on an empty pack.

The get-up task (`MarvinBotMini-GetUp-Flat`) learns to get from the floor to kneeling upright in
about a second, face down or face up, and stops there. Trained without the torque penalties, it
also learned to hold the ankle rolls against their limits; with them, standing stopped paying.
Starting a third of the episodes from a balanced crouch taught it to stand from the crouch, but
not to get from the kneel to the crouch. The next step is to give it a motion to follow (a
get-up clip for the tracker) rather than more reward terms; the task and its MuJoCo check stay in
the repo, the policy marked not working.

## 2026-11-30: tracker v4, level feet, weighted clips, servo spread

The retargeted squat sank the stance feet 3.4 cm into the floor at its bottom; `fix_balance.py`
now holds them at their standing height as it balances the pose. ProtoMotions draws clips in
proportion to the packaged file's weights, and its evaluator only re-weights clips that fall, so
the squat and pick-up, which stay upright but short, are weighted four times and the two-hand wave
three times (`weight_motions.py`). And each training robot gets its own servos: a Newton simulator
added by `setup_protomotions.py` spreads each joint's stiffness and damping with the servo model's
motor constant, resistance and gain (±10%) and the pack voltage, as in Isaac Lab. Tracker v4 is
v3b warm-started 1,500 epochs with all three. Checked in MuJoCo on the current model (4.06 kg): 29
of 30 upright as before; the squat down to 0.23 m (0.26 m before; the reference 0.15 m), the
hardest-working joint at 61% of rated (71%), the wrist clips' hands within 1.1-4.0 cm (1.6-5.2).
The two-hand wave still falls: the servo spread was the last training-side change suggested for
it, so it is left as a gap between the simulators for the hardware to settle.

## 2026-11-30: a deeper back with the e-stop flush, and a carry handle that guards it

The e-stop's pod stood 9 mm proud of the back shell with guard ears either side of the head, which
looked like an afterthought. The torso's back plate moves 12.6 mm further back (its outer face at
x = -46.6 mm), so the back shell meets the switch's panel: the panel is a round white bezel, 50 mm
across, flush in a matching hole in the shell, and the pod behind it is hidden. The battery's bay
is that much deeper behind the battery. Putting the shell itself in front of the switch, as its
panel, was not taken: the switch would then go in only after the shell, its clamp screws reached
from deep inside the torso.

The guard ears give way to a carry handle (`back_handle`, printed in PETG like the frame): a round 16 mm
grip across the back above the switch, on two posts that flare into pads bolted to the back
plate's edges from inside (two M2 inserts each). It stands 51 mm out from the back, 20 mm past the
switch's head, with 43 mm behind the grip for the fingers. Lying on its back, the robot rests on
the grip and its hips and the head stays clear: 18.8 mm off the floor with the legs straight,
15.2 mm with them raised (measured on the CAD). A loop all round the switch would also guard it
from an edge underneath, but was bulkier; the handle at 41 mm out left 11 mm, too little on carpet.
The handle has its own stress cases: held by its pads, twice the robot's weight up at its grip, three
times onto it in a fall on the back, once sideways. The robot is 3.71 kg bare and 4.06 kg with the
shells (the limit is 4.1 kg), the handle counted as solid at 57 g; printed with infill it is less.
The whole frame's stress check at that weight: every part at a safety factor of 2.2 or more once
the shoulder yoke's plate on the shoulder yaw horn went from 5 to 5.5 mm (the hand catch read 2.1;
the screws stay M3 x 8); the torso 3.0, the handle 5.7. One run read the torso at 0.2 from a
single bad element (a corner stress of 147,000 MPa); run again it read 3.0.

## 2026-11-29: the e-stop in a pod on the back, the power board in the chest

The e-stop is a 22 mm mushroom switch (40 mm head, 42 mm behind its panel: a 40 mm square base,
then a 30 x 29 mm contact block). Inside the torso there was no straight 42 mm run for it: the
battery, the power board and the neck servo fill the back, and the 39 mm between the battery and
the neck servo is a millimetre short of the base. So the switch's panel is the face of a pod on
the back plate, 9 mm proud of the back shell: the base sits in the pod, behind the neck servo,
and the contact block runs in over the battery (lowered 4 mm, its straps with it). Two guard ears
either side stand 3.5 mm past the head, so the robot lies on its back on them rather than
latching itself off; a thumb presses the head between them. The pod and ears are part of the
torso frame, so a fall on them loads the frame, not the shell, and have a collision box in the
simulation (which the face-up get-up was trained without: it is retrained on the new model).

The power board moved off the back, where the contact block now runs, to a plate in the chest
above the computer, in front of the shoulder servos, in the room the chest shell's bulge already
left (an automotive relay, about 28 mm square, did not fit the back's 17 mm anyway). The leads
from it were rerouted. Alternatives: moving the neck servo (a redesign of the neck), and a
hand-held switch only (kept as an option in series, for tethered tests).

The battery straps' slots are widened to 14 mm for common 1/2 in hook-and-loop ties. The lead
lengths round to the same stock lengths as before. With the switch (about 50 g) and the pod, its
band and the power board's plate (40 g of PETG) the robot is 3.65 kg bare, over the 3.6 kg
target, and 3.99 kg with the shells, under the 4.1 kg limit.

## 2026-11-29: rough v2, the tracker's tolerances, balanced squat references

Rough v1 broke the torque rule by holding a knee above its peak for 58-164 ms (the rule allows 50
ms at a stretch); the existing penalty pays for how far over the limit a joint goes, not for how
long. A burst penalty (`torque_burst` in `rewards.py`: a joint's time
above 95% of the rule's peak, past 20 ms) was added, off by default; rough v2 is rough v1
fine-tuned 1,500 iterations with it at -2.0. It climbs 1.5 and 3 cm stairs within the rule at
11.1 V / 10 ms and 10.5 V / 20 ms, but on a full pack (12.6 V / 5 ms) holds a knee over it for 66
ms (allowed 50), does not climb 4 cm, and stops turning on the flat. A weight of -0.5 kept the
turn and lost the stairs; a further stage at a 90% margin passed the full pack and failed 11.1 V.
At 3.9 kg, climbing 3 cm sits at the edge of the rule; flat v5 stays the walking policy and rough
ground waits for the robot.

The tracker's distances (the fall threshold, the anchor and body-position terms, their reward
widths) were sized for a 1.5 m robot; they are roughly halved for the mini, and training adds a
0-20 ms command delay. The squat's and pick-up's retargeted references had the centre of mass at
the toes at the bottom, which no policy can hold; `fix_balance.py` moves the pelvis and legs, feet
held, until it is within 1.5 cm of the soles' middle wherever both feet are down and still
(worst frames 2.8-2.9 cm, from 5.3-5.6). The tracker warm-started on these: 29 of 30 clips
upright in MuJoCo as before, the hardest-working joint at 71% of rated (was 83%), the arm
gestures' hands 4-5 cm off (was 12), the sidesteps covering 90-95% of their distance (was
54-63%). The squat still stops at 0.26 m (reference 0.15 m) and the two-hand wave still falls;
the alternative of tuning the references by hand per clip was not taken, since the balance pass
applies to any new clip.

## 2026-11-29: the sole height in the walking rewards; flat v5 stays

A code review found that the walking rewards measured the sole from the ankle pitch axis, 5.0 cm
above it, but the foot link sits on the roll axis, 2.8 cm above it (`robot_cfg.py`
`SOLE_BELOW_FOOT_FRAME`). The pelvis-height target was 2.2 cm low and the 3.5 cm clearance
target was in fact 5.7 cm from the sole. Both are fixed; the clearance target is now set to
5.7 cm, what flat v4 and v5 learned to.

Three fine-tunes of v5 on the fixed rewards were tried (`sim/isaaclab/README.md`): v6 at a 3.5 cm
target from the sole lifted 2.5 cm and stepped faster, and its knees broke the torque rule with
the shells on; v7 at 5.7 cm and v8 with the torque-rule penalty at four times its weight passed 3
and 7 of the 10 MuJoCo checks. Re-checked on the current model, v5 passes all five checks with
the shells and four of five without, so v5 stays the walking policy. The margins are a few ms on
a 50 ms allowance either way; measure on the robot before retraining further. Rough v1, the first
rough-ground policy, was trained on the fixed rewards: it climbs 1.5-4 cm stairs in MuJoCo but
not within the torque rule. The motion tracker is retrained on the 30 clips retargeted again, on
the model with the shells (`setup_protomotions.py --covers`), 4,000 epochs: still upright in 29
of 30 clips in MuJoCo (the two-hand wave falls), walking with a 7.3° joint error against the
last tracker's 16.2°. `replay_mujoco.py` now counts only a pelvis 10 cm below the reference as a
fall; it had counted 10 cm either way, which flagged the squat and pick-up, where the robot stays
high and upright.

## 2026-11-28: the power wiring

The power wiring is drawn up in [electrical/README.md](../electrical/README.md). The e-stop's
normally-closed contact switches a 12 V relay's coil, and the relay's contact (30-40 A) cuts the
servo rail, so a pressed button or a broken wire stops every servo while the computer, on its
own 5 A fuse and a boost regulator set to 19 V, stays up. A 20 A blade fuse protects the servo
rail's wiring. The bus adapters pass the servo power through and are rated 5 A each, but a leg's
six STS3250s are estimated at 2.5-3.5 A RMS walking and 8-12 A at a step's peaks, so each leg's
12 V comes from the power board down through the waist and is tapped into its chain's first lead
past the adapter, which keeps only the data line. That first lead's 5264 contacts (about 3 A)
still carry the whole leg: measure its temperature on the first powered build and add a tap at
the knee if it warms. Alternatives: an e-stop in the servo current itself (a switch rated for
the rail's peaks is large), a bigger adapter (none sold for this bus at the mini's size). The
BOM's single power-parts line is now one line per part, and the buck-boost line a boost
regulator (2.9-20 V in), since the computer's 19 V is always above the pack's voltage. The leg
parts' nylon-carbon may be PA6-CF or PAHT-CF: both print on an enclosed printer with a hardened
steel nozzle and clear the stress check's 25 MPa between layers.

## 2026-11-27: the legs wrapped all round, hip pods and heel caps; the computer's holes

The last area of the concept render (L3, chosen from four rendered options): the thigh and shin
covers wrap all the way round, covering the leads down the backs of the legs, with three vents
across the calf; a white domed pod on each hip pitch axis; a heel cap behind the toe cap. Each
wrap is a front and a back piece, split beside the frame's side plates: a closed sleeve would not
go on over the built leg, and each piece comes off alone. The thigh and shin wraps are carved
where the other (and its link's parts) swings past over the knee's range, the shin and the heel
cap where they pass over the ankle's. The shin gives way to the thigh: the thigh is carved only
round the shin's frame, the shin round the thigh and its wrap. Every piece takes one M2 screw (the
thigh's back a hook as well); 8 more inserts and screws in all. The shells weigh 0.34 kg, from
0.29.

The computer from NVIDIA's carrier board specification (SP-11324-001 v1.3): the board is 100 x
79 mm (the developer kit's 103 x 90.5 mm is its plastic base, which is left off), the DC jack
takes 9-20 V, and the kit weighs 0.175 kg (0.25 estimated). Its four mounting holes are not
dimensioned there; scaled off figure 4-1 they are 86 x 58 mm apart, 4.1 mm in from two edges, so
the torso's standoffs move there from 68 x 86 mm (`cad/frame.py` `COMPUTER_HOLES`), the camera
connectors' edge up towards the head and the ports on the left; to measure on the board. With it
the robot is 3.56 kg bare and 3.90 kg with the shells; every check passes. The ports stand 16.7 mm
off the board and the DC jack sits at its top corner, past the side frame's window, so the left
side frame has a cut-out for them instead (x -7 to 18.5 mm, z 50 to 150 mm, past the stacked USB
plugs' bodies, its bottom front corner cut back 10 mm where only the USB-C plug passes): the plugs
go in with the abdomen's band off. Right-angle plugs were the alternative. The cut-out leaves a
9.5 mm strip in front of it that carries an arm's torque down to the floor, and the stress check
read the torso frame at a safety factor of 1.3 with the strip 3 mm thick. A 3 mm rim on its
outside (`PORT_RIM`), stopping short of the cut-back corner, brings it to 2.1, short of the 2.2
target; the left front shell snaps move out onto the rim. Filling the side frame's window, a
thicker rim (4.5 mm) and a rim carried on under the cut-out each read 2.1 or less. The peak is on
the strip's inner face just above the cut-back corner, in the shoulder pitch servo's stall case.
Accepted at 2.1 for now: the torque rule keeps planned motions within 60% of stall, and PETG's
25 MPa between layers is already conservative; once the board's
ports are measured the cut-out can be narrowed where no plug passes, and the check run again.
The frame is 0.157 kg (0.158 before the cut-out), the shells 0.341 kg.

## 2026-11-27: the leads routed in clips on the frame; black palms and jaws

No lead hangs loose (the concept render's dangling cables were not wanted), and fitting them
should be easy: each bus lead is routed through the robot at the zero pose (`cad/wiring.py`),
a least-cost path on a 2 mm grid that hugs the parts, keeps under the shells where it can and
crosses each joint on its axis, where the joint twists it rather than stretching it. Printed
clips (a U-channel with two lips, the lead pressed in flat) hold it on its own link's frame: one
at each end of every stretch, anchoring the joint's service loop, and one about every 35 mm
between, 43 in all on the left half and the middle; a clip that would meet a servo, a shell or
another part is moved along the stretch or left out. Where a lead must pass a wall (the shoulder
bracket and the shoulder yoke), the wall has a slot its plug fits through, so the leads go in
after the frame is built. The shoulder bracket and yoke still pass the stress check (SF 4.9 and
2.3). Lead lengths now come from the routes (plus 10%) rather than the straight run times 1.35.
Where the shells leave the frame bare (A0's partial covers) some runs show, held flat; fuller
covers were not wanted for that alone.

The arms keep their covers (B3, "A0"); the palms and jaws print in black PETG, after the
concept's dark hands, the hand caps staying white.

## 2026-11-27: the head as a helmet with a set-back face panel

The next area of the concept render: a softer white helmet (88 x 90 x 64 mm, rounded 20 mm,
from 58 tall rounded 12) with a dark face panel set 4 mm back in a 72 x 36 mm opening, two eye
slots either side of the camera's window for lights behind them, and a domed dark lens pod in a
white ring each side (`cad/shells.py` `head_shells`; chosen from three rendered options). It
replaces the dark visor band standing proud, and with it the idea taken from Asimov 1's head,
whose credit is dropped. The face's two screws move up through the head's top into the roof
plate, out of the opening. The lights behind the eye slots and the chest's slot (an LED strip
and a diffuser each) are still to be drawn and wired.

## 2026-11-26: the shells restyled after a concept render; the computer on end; a longer neck

The shells read as boxes, and the torso was as wide at the waist as at the chest: the computer
lay across it (100 mm). They were restyled after a concept render of this robot, one area at a
time, each from rendered options:

- **The computer on end** (`cad/frame.py` `COMPUTER`, `WAIST_SIDE_Y`): 79 mm across, 100 mm tall,
  so the side frames close in to 89 mm across below the chest and flare out to the shoulder
  servos above it; their outer corners chamfered inside the abdomen's cut corners. Its four
  standoffs on the carrier board's 86 x 58 mm holes (2026-11-27, from NVIDIA's carrier board
  specification; first drawn 68 x 86); how the ports are reached is open (roadmap, open items). The floor under it is deep (below).
- **The torso** (`cad/shells.py` `torso_shells`): a wide white chest plate (125 mm across, out to
  the shoulder servos, whose ends show through rounded openings), its front bulging 18 mm over
  the upper chest, with a raised panel 4 mm proud above a flat-bottomed chevron, its edge a 10 mm
  chamfer; a light slot across it and vents across its back. Under it a narrower dark abdomen in
  three bands (black PETG), front and back halves, each snapped and screwed to the frame. The
  raised panel is hollow behind, the same 1.4 mm skin as the rest (solid, it weighed 120 g). It
  replaces the faceted chest; the faceting had been Marvin Bot's.
- **The head**: a dark visor band standing 2 mm proud across the face and round onto the cheeks
  (the idea from Asimov 1's head, no geometry), and a round ear pod each side.
- **The arms in the legs' language**: smooth box sections with chamfered ends, as the thigh
  bands and shin guards. A shoulder cap that wraps the roll servo's front and back outside the
  roll yoke's plates (arcs carved where they swing, and a notch where the yoke passes at the top
  of the roll range), its lower edge curved and rolled under; a band over the whole upper arm, a
  guard over the forearm's front and outside, a cap over the back and outside of the hand.
- **A longer neck**: the neck pitch axis 40 mm above the neck yaw, from 25, so the head clears
  the bulging chest nodding and turning; the head frame and shells are drawn from the axis.
- **The torso frame for the narrow waist** (`python -m cad.fea`): narrowed, its side frames
  failed under an arm's stall torque (SF 1.1 at the waist). The side windows are smaller, the
  side frames step out from the waist to the chest over 26 mm (from 16), and the floor under the
  computer is as deep as the room under it, side to side (a rib across, then ribs front to back,
  only reached 1.5 and 1.6: the floor bends front to back, and ribs left inside corners). It now
  passes at SF 2.2 (an arm's load on the hand); 156 g, from 140.
- **Wiring**: no cables hanging outside the frame, as in the concept; they will run in channels
  and clips in the frame, laid out with the build order (next).

`python -m cad.check` passes (69 poses). **Mass**: the shells went from 0.26 to 0.29 kg; 3.63 kg
bare, 3.92 kg with them. The limit rises from 3.9 to 4.1 kg, room for the rest of the concept
(head, arms, hips and legs): with the shells the torque checks pass on an empty pack, the sit-up's
shoulder pitch at 1.45 of its rated 1.57 N·m rms (at 4.04 kg, before the panel was hollowed, it
went over). Flat walking v4 was trained at 3.86 kg and wants a fine-tune on the final mass.

## 2026-11-26: every joint redrawn round the servo as built

The frame had been drawn round assumed servo figures: M2 screws into holes in the case's end
faces, the bus sockets in its far end, the shaft 11.5 mm off the case's centre and four M2 horn
screws. Feetech's product drawings (STS3250 A/0 2024-01-16, STS3215 A/0 2020-04-10) and the
SO-ARM100 project's open STS3215 model (Apache-2.0) agree on something else, for both models:
no holes in the end faces, four tapped holes in each of the top and bottom faces (M2 in the
STS3250's aluminium case, PA2.0 self-tappers in the STS3215's), the two sockets side by side in
the bottom face beside the shaft, the shaft 12.5 mm off centre, four M3 holes in each horn, and a
second, follower horn on the bottom face, turning on a 6 mm boss of the case. The checks had
passed only against the CAD's own assumptions, so every cradle, horn plate and idler would have
missed the real servo.

- **The servo as built** (`cad/sts.py`): the case's two depths (29 mm beside the shaft, 32 mm
  beyond it), the label covers, both horns, the face holes and the plugs, drawn as boxes and
  discs from the drawings; the heights they leave out measured off the open model (the real
  model lies within 0.6 mm of the drawn one everywhere). Nothing of the model is copied.
  `actuators.yaml`'s shape takes the drawing's figures (axial [-29, 4.86], shaft offset 12.5).
- **Sleeves for cradles**: a band round the case's sides and ends, open at both faces for the
  horns and the plugs, with tabs over the face holes, eight M2 x 5 pan heads. A yaw joint whose
  plate has a skirt over the case (waist, neck yaw, hip yaw) and the shoulder roll (under the
  shoulder's cap) take only the bottom four, their walls stopping under the case's top face.
- **Both horns for horn plate and idler**: a drive plate on the drive horn and, on yokes, a
  follower plate on the follower horn, four M3 button heads each. The servo is its own far-side
  bearing: the 15 683 bearings, 45 shims, 15 M3 inserts and pins are gone. Each plate stands off
  its horn on a 21 mm hub, so it clears the tabs' screw heads and the label covers as it turns
  over the case; a follower plate that turns over the plugs (knee, elbow and the rest) stands
  4.25 mm off, one that never does (ankle roll, neck pitch) 2.55 mm.
- **The old plates never seated**: the servo's keepout, cut from each part with 0.6 mm
  clearance, also cut 0.6 mm off every horn plate where it met its horn, leaving a gap the
  screws would have closed by bending the plate. A plate's hub is now added back after the cut.
- **Clearances**: the follower plates moved 3.4 mm further from the case, so the shin's,
  forearm's and ankle bracket's webs reach further in; the hip pitch sleeve's far end is rounded
  off 38 mm from the hip pitch axis (the case is 1 mm longer past the shaft); the ankle pitch
  sleeve's end wall beside the shaft is 1.6 mm, so the foot's follower plate passes under it;
  the neck yaw servo sits 0.8 mm lower; the hip girdle, toe caps, shoulder caps and the head's
  neck opening are trimmed round the new sleeves and plates. `python -m cad.check`: 69 poses,
  no collisions, shells and hardware included.
- **Stress** (`python -m cad.fea`): the first pass left four parts short of 2.2, each fixed:
  the ankle bracket (1.3 under the roll's stall torque, at a tab's root) takes each face's tabs
  joined in a lip along both side walls, the ankle roll's bottom lip 3.2 mm thick with its
  heads counterbored (2.2 mm on the other STS3250 sleeves; the STS3215s keep the tabs alone, for
  mass); the hip pitch bracket (1.8) had its horn screws counterbored 4.8 mm into a 6 mm floor,
  1.2 mm left under the heads: each drive screw now sits flush with its plate's face on longer
  screws (M3 x 8 in the legs' 4 mm plates, x 12 in the torso's hub), and its skirt merges with
  the plate's hub instead of leaving a groove round it; the torso (1.9) had lost 2.9 mm of its
  skirt to the new case's label cover; the pelvis (2.2) takes a rib along each hip roll sleeve.
  Results on the final geometry (1.5 mm mesh; the pelvis, shin and upper body at 2 mm, the torso
  at 3 mm, where finer meshes need more memory than the machine has):

  | Part | Worst case | Safety factor (was) |
  |---|---|---|
  | torso frame | hand catch | 2.3 (2.4) |
  | pelvis | landing | 2.5 (2.3) |
  | hip roll bracket | landing | 4.1 (4.1) |
  | hip pitch bracket | hip yaw stall torque | 2.8 (3.0) |
  | thigh | landing | 3.8 (5.4) |
  | shin | ankle pitch stall torque | 2.6 (2.6) |
  | ankle bracket | ankle roll stall torque | 2.3 (3.6) |
  | foot | landing | 2.8 (2.6) |
  | shoulder bracket | shoulder roll stall torque | 6.0 (6.9) |
  | shoulder yoke | hand catch | 2.5 (3.0) |
  | upper arm | hand catch | 7.7 (8.6) |
  | forearm | wrist yaw stall torque | 4.7 (3.0) |
  | palm | gripper stall torque | 9.1 |
  | neck yoke | neck pitch stall torque | 4.7 |

- **Mass**: the frame is 1.044 kg (1.032 before) and the hardware, now counted from the drawn
  screws, about 0.15 kg (an estimate of 0.12 before): 3.63 kg bare, 3.89 kg with the shells,
  under the 3.9 kg limit by 12 g (3.86 before). The torque checks pass.
- **Not yet known**: how far the plugs and their bent leads stand out of the case (drawn 4.7 mm
  and 6.8 mm, from the 5264 housing's catalogue size), and the figures taken off the open model;
  both are on the list to check on a servo before printing. Whether WowRobo's STS3250-C002 has
  the C001's case is to confirm when the servos are unpacked.

## 2026-11-22: the hardware drawn and checked, the idlers reworked, print-ready files

Lessons from Marvin Bot Zero's frame, applied to the mini:

- **Every screw, insert, shim and bearing is drawn** (`cad/hardware.py`), placed by the same
  features that cut its holes, and `python -m cad.check` checks them with the parts. It found:
  - **The idler pins clamped the turning plate.** The M3 x 8's head bore on the idler plate's
    lip, not the bearing's inner race; on the 3 mm plates (shoulder roll, elbow, neck pitch) the
    cradle's boss also rubbed the outer race and the pin's tip reached 0.8 mm into the servo's
    case. Each bearing now sits 0.5 mm below the plate's face, on its lip, and an M3 x 6 button
    head clamps only the inner race between 3 x 5 x 0.5 mm shims, one in that recess against the
    boss and two under the head, which turns clear in a counterbore below the lip. The plates
    stay where they were. The pin takes 1.5 mm of its insert: an M3 x 8 would reach the case.
  - **Heads with no way in.** The hip roll bracket's horn screws lay under the hip pitch servo's
    cradle floor, the torso's under its floor plate, and some case screws behind other walls of
    their part: each screw now has its clearance hole and 8 mm of room past its head for a
    ball-end hex key cut through its own part, with the same cylinders as the holes it extends
    (cuts of slightly different facets left slivers that the stress check's mesher could not
    cope with). The horn plates under a cradle are screwed on before that servo goes in. The
    torso's middle plate buried the shoulder pitch cradles' lower screw heads: it is 2.1 mm
    further back, the battery's bay behind it 20 mm deep, the computer's standoffs longer.
    Those screws sit 9 mm above the computer's upper standoffs, so the key goes in at an angle
    there (a 25 mm way out through the plate below took the torso to 2.0).
  - **The foot's idler pin had no way in**: the deep middle gusset behind the ankle roll idler
    ran through its axis. It is two gussets, either side of the pin.
  - **Case screws against the next servo.** The knee cradle's screw heads stood 0.2 mm into the
    hip yaw servo, the hip pitch cradle's 0.25 mm into the hip roll servo's: the 4 mm end walls
    are counterbored 1 mm, so 3 mm stays under each head as on the 3 mm walls, and the screws
    reach 2.8 mm into the case (1.8 before). The holes' depth is now on the list to measure.
  - **Shell screws** bottomed 0.4-2.3 mm short of their inserts' holes, and on the faceted torso
    shells the heads and inserts sat in the skin: the holes run on past the screws' tips, the
    bosses stop short of the skin all round their rims, and each head sits on a spot face.
  - **A clash the check's allowance hid.** The hip pitch bracket's floor met the hip pitch
    cradle's far corners from 60 to 120 degrees of flexion (up to 53 mm³, under the 50 mm³
    allowed at the poses checked, and over it at 70 degrees, which isn't one): the corners are
    rounded off 37.5 mm from the hip pitch axis, clear at every 5 degrees.
- **The stress check leaves out the loaded patches too**, as Marvin Bot Zero's does: the elements
  touching any patch, held or loaded (both rigid in the model), are left out of the report and
  of their neighbours' smoothing. The hip pitch bracket's peak was at its idler's bearing seat, a
  loaded patch. Every part reaches the target on the final geometry (1.5 mm mesh; the torso at
  3 mm, where the 1.5 mm mesh needs more memory than the machine has):

  | Part | Worst case | Safety factor (was) |
  |---|---|---|
  | torso frame | shoulder pitch stall torque | 2.4 at 3 mm, as before at 3 mm (2.2) |
  | pelvis | landing | 2.3 (2.3) |
  | hip roll bracket | landing | 4.1 (4.7) |
  | hip pitch bracket | hip yaw stall torque | **3.0 (2.0)** |
  | thigh | landing | 5.4 (4.2) |
  | shin | ankle pitch stall torque | 2.6 (2.3) |
  | ankle bracket | landing | 3.6 (3.1) |
  | foot | landing | 2.6 (2.3) |
  | shoulder bracket | shoulder roll stall torque | 6.9 (5.0) |
  | shoulder yoke | shoulder yaw stall torque | 3.0 (2.4) |
  | upper arm | hand catch | 8.6 (8.7) |
  | forearm | wrist yaw stall torque | 3.0 (2.5) |
  | palm | gripper stall torque | 8.6 (11.2) |
  | neck yoke | neck pitch at its 30% limit | 5.0 (4.0) |
- **STLs laid for printing**: `python -m cad.export` stands each part on the face of its hull
  that puts the most of it on the bed (plates flat, cradles on their floors).
- **Pictures of each build step** from the CAD (`tools/render_assembly.py`, in
  [assembly](assembly.md)).
- **The PETG figure stays at 25 MPa between layers.** Published data sheets give standard PETG
  35-39 MPa across its layers (ISO 527, printed upright, averages); taking two standard
  deviations and a fifth off for printed test bars, which read about 22% above bars cut from
  parts, leaves about 23-25 MPa. A high-flow PETG lists 23 MPa across its layers and would need
  its own figure. Nylon-carbon lists 47-64 MPa, so 25 is conservative there.

The robot is 3.59 kg bare and 3.86 kg with the shells, as before.

Not taken from Marvin Bot Zero: closed box sections and topology-optimised pockets (its loads are
about six times the mini's; the mini's plates pass with their windows), end-stop lugs (the
servos stop at their own limits) and fall bumpers (after the first falls in test).

## 2026-11-11: five skills for the wrists and pincers, the tracker retrained

With a wrist yaw and a pincer on each arm, five clips were added for them (pouring, drinking,
turning a door knob, screwing in a light bulb overhead, handing something over), and the tracker
was retrained on all 30. No keypoint fixes a wrist's turn or a grip, so `add_hand_motion.py` sets
them after retargeting: the wrist from the person's hand twist against the forearm, less its idle
average; the right pincer from a schedule per clip worked out from the hand's path (open on the
way to the object, closed on it while held, open to let go), since Kimodo's hands never open or
close. The left pincer stays closed. The tracker scores a 1 g hand body on each palm, so its
wrist turn is tracked as the hand's orientation.

It trained 3,000 epochs from scratch with the servo-load penalty at 0.5, resumed once after the
GPU's display watchdog stopped it at epoch 1,560, then 600 more on the strengthened frame's mass:
the first replay, of a tracker trained on the 3.51 kg model, ran on the 3.59 kg one. In MuJoCo
the wrist clips put the hand 3-9 cm from the reference and every clip but one stays upright: the
two-hand wave falls in its first second as the feet drift together and catch, in MuJoCo only and
whatever the noise or command delay. It is left as an open item (roadmap) rather than held up for:
the 25-clip tracker kept it, and the likely cure, randomising the feet's friction and the servo
gains in training, is a longer run. Alternatives: dropping the two-hand wave from the set (it
hides the gap rather than closing it), and grips from a hand-pose model (Kimodo has none for these
hands; a schedule does for a one-servo pincer).

## 2026-11-11: the frame stress-checked and strengthened, walking retrained

**Stress check.** Marvin Bot's finite-element check (`cad/fea.py`: quadratic tetrahedra, each part
held where it is driven and loaded where the next link hangs on it) now runs on every printed
part, with each part's contact patches recorded by the CAD: a landing on one foot at three body
weights, a sideways fall onto the knee, a hand catching half the body weight, the head dropped at
10 g and each servo's stall torque, against the printed material's strength between layers
(25 MPa) for a safety factor of 2.2. The first pass found the frame far too weak in places: the
pelvis at 0.9 (landing), the hip pitch brackets at 0.9, the torso's floor at 0.4 and the neck yoke
at 0.5 (both bent round a servo horn by a stall torque), the shoulder yoke at 1.4, the foot at 1.6.
What changed:

- **Horn plates with skirts.** A 3-4 mm plate on a horn bends round the horn's 20 mm face when a
  moment crosses it. Where it did, the plate gets a skirt under it, down to just above the
  servo's top face and open round the horn (the hip pitch brackets' floors, the torso's waist
  hub, the neck yoke), and is thicker where the next servo's sweep leaves room (`swept()` trims
  it). Plates over 3.2 mm are counterbored so the M2 x 6 horn screws still reach the horn.
- **The pelvis** carries the hips' loads to the waist servo's case through a channel (two walls
  and a floor) between the cradles, gussets down the hip roll cradles' inner walls, and thicker
  waist cradle sides; the hip roll bracket's swing trims them.
- **The torso** has a front rib across its floor, gusseted up the side frames, and an 8 mm hub on
  the waist horn. The shoulder yokes' bottoms are 5 mm, the hip pitch idlers 5 mm and wider, the
  shins' back webs 7 mm, and the feet gain gussets up the back of the ankle's idler lug.
- **The neck servos run at a 30% torque limit** (robot.yaml `torque_limit`, set in the servo at
  setup). The neck holds a 0.2 kg head with under 10% of stall; at full stall torque its yoke
  would need to be much heavier.

Results (`python -m cad.fea`; the left side, the right is its mirror):

| Part | Worst case | Safety factor |
|---|---|---|
| torso frame | shoulder pitch stall torque | 2.2 |
| pelvis | landing | 2.3 |
| hip roll bracket | landing | 4.7 |
| hip pitch bracket | hip yaw stall torque | **2.0** |
| thigh | landing | 4.2 |
| shin | ankle pitch stall torque | 2.3 |
| ankle bracket | ankle roll stall torque | 3.1 |
| foot | landing | 2.3 |
| shoulder bracket | shoulder roll stall torque | 5.0 |
| shoulder yoke | hand catch | 2.4 |
| upper arm | hand catch | 8.7 |
| forearm | wrist yaw stall torque | 2.5 |
| palm | gripper stall torque | 11.2 |
| neck yoke | neck pitch at its 30% limit | 4.0 |

The hip pitch bracket stays at 2.0: its peak is at the idler's bearing seat, where the model ties
the bearing rigidly to its bore, and a thicker idler meets the hip girdle. It is the part to test
first in print. Alternatives considered: nylon-carbon for the PETG parts (the same 25 MPa between
layers, so no gain in this check), and thicker plates throughout (over the mass limit).

**Mass.** The frame gained 77 g, the shells lost 37 g (1.4 mm walls, from 1.6: they carry no
load): 3.59 kg bare, 3.86 kg with the shells. The target is now 3.6 kg bare; the 3.9 kg limit
stays. The torque checks pass with the shells (`check_torques.py --covers`): the elbow in the
push-up peaks at 66% of the rule and runs at 92% of its rated torque RMS.

**Walking retrained (flat v4).** The 27-joint robot's policy had to be trained from scratch (its
observations hold every joint). With the torque penalties on from the start it learned to throw
itself over within 0.2 s, as flat v1 did; trained 3,000 iterations without them, 2,000 with them
and 1,500 more with a broader foot clearance reward (the sharp one paid nothing to a policy
shuffling with 0.5 cm of lift), it walks, turns and stops in the MuJoCo cross-check with and
without the shells ([sim/isaaclab/README.md](../sim/isaaclab/README.md)).

## 2026-11-10: the frame and shells redrawn, assembly ready, with wrists and pincers

The first CAD pass drew the legs, pelvis and torso as plain plates and boxes round servo cases
centred on their joints, and several cases overlapped (the shoulder roll and yaw servos, the ankle
pitch and roll servos). The robot is now drawn from scratch in `cad/` on manifold3d:

- **Servos where they really sit.** Each case is placed by its top face on the shaft's axis, its
  output and length directions (robot.yaml `output`, `length`, Marvin Bot's form) and the shaft's
  11.5 mm offset from the case's centre (actuators.yaml `shape`, Marvin Bot's STS3250 figures).
  Joint axes are unchanged except two: the ankle roll axis is 22 mm below the pitch axis (with
  them crossing, either servo sweeps into the other within the ankle's range; the roll servo now
  lies in front of the pitch servo), and nothing else moves.
- **One set of joint details.** A cradle round the case (M2 screws into its ends, a notch for its
  bus sockets), a horn plate (four M2 into the horn) and, at the hips, knees, ankle pitch,
  shoulder roll, elbows and neck pitch, an idler plate on a 683 bearing turning on an M3 pin in a
  heat-set insert: carried on both sides, as Marvin Bot's far-side bearings.
- **Wrists and pincers (option 1 of three studied):** a wrist yaw and a one-servo pincer per arm,
  one jaw fixed, one on the gripper servo's horn (the open-source SO-ARM100's arrangement).
  Chosen over parallel jaws (more parts for the same grip on a cup in the animations) and a
  pitch-and-roll wrist (a third servo per arm, all 15 STS3215s used, awkward high-elbow poses at
  this arm length). 13 of the 15 STS3215s are used, two spare.
- **Shells in Marvin Bot's language** (the slim diamond-faceted design chosen from rendered
  options): the torso faceted by Marvin Bot's rules, its side walls inside the shoulder servos,
  which show; octagonal upper-arm sleeves with cooling slots, a faceted forearm, box-section thigh
  and shin shells, a dark hip girdle, toe caps, a rounded-box head with a dark visor. Each is
  sized from what it covers and fastened by a snap hook into a frame slot and M2 screws into
  heat-set inserts on bosses grown from the frame to it.
- **Wiring:** the cradles' socket notches face the next servo in each chain; leads cross joints
  in service loops in the shells' gaps, tied through paired slots; `python -m cad.harness` sizes
  them (27 leads, 100-300 mm).
- **Checked:** `python -m cad.check` moves every joint through its range (69 poses) and fails if
  any part, servo or shell meets another, or a shell cuts into the frame it covers. To pass it,
  ankle roll is +-15° (from 25°), shoulder yaw -45..90° (from +-90°), neck pitch -20..30° (from
  -30..45°), and shoulder roll goes below -2° only with the arm forward (a coupled limit).

The robot is 3.30 kg bare and 3.60 kg with the shells (from 2.92 and 3.12): the arms gained two
servos each and their printed parts are now drawn. The torque checks pass at 3.60 kg (peaks at
most 63% of the rule, the elbow in the push-up at 89% of its rated torque RMS), so the target is
now 3.3 kg bare and the limit 3.7 kg with the shells. The flat walking policy, trained on the
old model, still walks the new one in MuJoCo without falling but too fast (0.27 m/s for 0.20):
the walking and tracking policies are to be retrained on it. The servo's horn screw circle and
case mounting holes are datasheet figures, to measure on a servo before printing
([assembly](assembly.md)).

## 2026-11-10: a servo-load penalty in the motion tracker

The first tracker, trained with Marvin Bot's BeyondMimic-style rewards, held both hip rolls 10° past where they stood, pressing the legs together through the floor: 4.4 N·m each standing still in the MuJoCo check, 2.8 times the STS3250's rated torque, which would overheat them in minutes. Nothing in those rewards sees torque, and a stiff stance costs nothing in simulation; Marvin Bot's larger motors had the margin to hide it. The tracker now pays for each joint's torque beyond half its servo's rated torque, squared (`compute_servo_load_rew`, worked out from the PD target since the simulator's built-in PD does not report its torque). At a weight of 0.1 the hip rolls still held 92% of rated standing; warm-starting 1,000 more epochs at 0.5 brought the hardest-working joint to 46-79% of rated RMS across the 25 clips, and the walking joint error from 20° to 9°. Every clip stays upright in Newton and in MuJoCo; the squat and pick-up stop 12 cm above the reference's depth. Alternatives: lowering the servo gains (the stiffness is the servo firmware's, so the sim would no longer match the servo), or a torque term only in the MuJoCo check (it would catch the problem, not fix it).

## 2026-11-10: both servo models from WowRobo, $1,370 to buy

WowRobo, one of the SO-ARM100 kit sellers its repository lists, sells both servo models on their own: STS3215-C018s at $15.99 ($13.99 each in tens; $27.99 at the retailer priced before) and STS3250-C002s at $43 ($46 at the supplier listing). C002 is the STS3250 without the metal bracket that C001 comes with; the frame's printed U-brackets hold the servos by horn and idler, so the bracket would go unused and add 10-20 g a joint. Spares: one STS3250 rather than two (every STS3250 joint takes the same servo, and the spare is first the bench unit for the servo model fit), and 15 STS3215s, a ten-pack and a five-pack ($214.85): 9 used, one spare and five kept for wrists, which would carry little load (a 55 g servo at the forearm's end adds about 0.13 N·m at the shoulder pitch, which peaks at 1.22 of 2.57 N·m in the sit-up; an estimate, not simulated) but are not designed until there is a hand or gripper to point. That takes the order to $1,370 to buy and $1,619 with the computer, close to R41's $1.5k. Shipping and duties are not included and are added at checkout. To ask the seller before ordering: whether each servo comes with its horn and screws, and whether the servos take a full 3S pack's 12.6 V (both listings give up to 12 V). Nothing else on the list is in its catalogue. Alternatives: the supplier listing and the retailer, as before.

## 2026-11-10: Marvin Bot's BOM workbook, website and motion pipeline

To match Marvin Bot, three of its pieces are carried over:

- **The BOM is a workbook** (`bom/bom.xlsx`, kept tidy by Marvin Bot's `tools/bom/book.py` without its Lite column and actuator-bolt sheet), in place of `bom/bom.yaml`: a Summary of formulas, one sheet per group with a status dropdown, a Sourcing sheet and a Made parts sheet that `python -m cad.export` fills from the CAD. Every status ships empty, as on Marvin Bot, so the total ($1,619) is the full cost to replicate.
- **The website** (`site/`): Marvin Bot's Astro Starlight site with the 3-D home page and the 3-D model page (layers, assembly order, scripted skills with servo loads, joints by hand), on the mini's model; the docs are synced from the repository's Markdown. Marvin Bot's interactive guide is linked rather than ported: its ideas apply, its numbers are Marvin Bot's.
- **The motion pipeline** (`sim/motion/`): the same 25 Kimodo motions retargeted to the mini and tracked by one ProtoMotions policy, checked in MuJoCo on the servo model (`sim/motion/README.md` says what changes for the mini).

## 2026-11-10: the order priced: $1,554 to buy, STS3250s from a supplier listing

Every line of `bom/bom.xlsx` priced from listings of 2026-11-10, with its source. The STS3250 costs $74-97 at retail, not the $45 estimated: at retail the order came to $2,002. They come from a supplier listing at about $46 instead, for $1,554 to buy and $1,803 with the computer, against R41's $1.5k. The rest came close to the estimates: STS3215-C018 $27.99, servo adapters $9.05, BNO085 IMU $29.50 (on the computer's UART, no microcontroller), wide-angle IMX219 camera $25.99, 3S 3.5 Ah packs $37.28 (167 g, under the 0.22 kg budgeted; no protection board stated, so a 3S BMS each), charger $59.95, buck-boost $8.90. Two spares of each servo, as planned. Shipping, duties and taxes are not included. Alternatives: retail STS3250s ($2,002), a bench pair first and the bulk after the bench fit, and fewer spares (about $50-100 less each).

## 2026-11-10: first walking policy (flat v3); the torque rule allows brief saturation when moving

Flat v2 (3000 iterations with the rescaled rewards) walked, turned and stopped in the MuJoCo cross-check, but at 4.5 steps a second with 10 cm steps and 1.5 cm of foot lift, its knees and hip pitch peaking at up to 171% of the torque rule's 60%-of-stall limit, and its knee at 109% of rated RMS when walking at 0.3 m/s. Flat v3 continued from v2 for 2000 iterations with a penalty on torque above the rule (`torque_over_rule`) and twice the foot-clearance weight: 2.3 steps a second, 19 cm steps, 3.4 cm of lift (target 3.5), knees at 60% of rated RMS walking at 0.2 m/s and 81% at 0.3 m/s. Its peaks still reach 126-183% of the rule, but for under 1% of the time and at most 20 ms at a stretch, at touchdowns and stops: a position servo saturates at stall whenever its target steps more than about 10° (0.97 duty at 32 × 0.166 per radian), which the model reproduces, capped at stall for the pack's voltage.

So the rule now has two parts (`robot.yaml` `torque_rule`): held poses keep the 60%-of-stall peak (the order gate), and moving policies may saturate briefly but stay above that limit no longer than 50 ms at a stretch and no more than 5% of a segment; RMS within rating applies to both. Alternatives: capping each servo's torque-limit register at about 60% and modelling it (the rule holds by construction, but a weaker robot for getting up and pushes) and keeping the strict peak with a stronger penalty and filtered targets (more training, likely a stiffer gait).

v3 passes the cross-check at 11.1 V with a 10 ms delay, on an empty pack with 20 ms, at full sensor noise, and walking at 0.3 m/s on an empty pack. On a full pack (12.6 V) with a 5 ms delay it walks 0.26 m/s for 0.20 and holds a knee above the rule for 56 ms: open.

## 2026-11-09: walking rewards rescaled for servos; flat v1 learned to fall

Marvin Bot's walking task carried over with its weights, and flat v1 (3000 iterations) learned to fall: every episode ended on tilt within 12.6 control steps (0.25 s), faster than random actions fall (33 steps). The heat penalty (`sustained_torque`, the running average of (torque / rated)² over 0.8) cost about 6 a second, against at most about 2.5 a second from command tracking, so ending the episode was the best return. A servo on a light limb saturates near stall, about three times its rated torque, whenever the policy jitters, so the term that only shaped Marvin Bot's stair climbing dominated here. Its weight is now a tenth of Marvin Bot's (−0.1 flat, −0.2 rough). Two other widths were still Max-sized: the speed-tracking width (0.25 m/s, as wide as the mini's whole command range, so standing still earned a third of the walking reward; now 0.1 m/s) and the foot-clearance width (scaled by (3.5 / 8)² with the 3.5 cm lift). Zero actions hold the stance in the training environment with the upper body moving (0 of 256 robots fell in 3 s).

## 2026-11-09: the order gate passes; shoulder pitch on the STS3250; longer arms

`sim/mujoco/check_torques.py` holds the robot with its simulated servos on an empty pack (10.5 V) through five cases: standing, a squat to knee 120° and back with the centre of mass kept over the feet, a push-up face down on the hands and toes, sitting leaning far back on the hands, and rising from a hands-down crouch (knee 130°). With the first CAD pass (2.92 kg bare) every joint stays within the torque rule; the worst are the elbows in the push-up (0.72 N·m, 47% of the rule's 1.54 N·m) and the shoulder pitch in the sit-up (1.13 N·m, 44% of 2.57 N·m). Two changes came out of it:

- **Shoulder pitch on the STS3250** (open item 5 of phase 0). On the STS3215 the far-lean sit-up held it at 1.43 N·m, 93% of the rule, and 1.23 N·m RMS against 0.98 N·m rated. Cost: 39 g and about $54.
- **Arms 0.24 m** (upper arm 0.10, forearm with the hand stub 0.14; were 0.09 and 0.11). At 0.20 m the hands did not reach the floor sitting, so the robot could not push itself up from its back. The arm is now 0.40 of the height, as Marvin Bot's.

These are quasi-static holds and slow moves with no balance controller; a trained get-up policy's dynamic peaks are checked again when it exists. Alternatives: a static hand calculation per pose (misses how the weight shares between hands and feet), or waiting for the get-up policy (later than the order should wait).

## 2026-11-09: a reflected rotor inertia in the servo model; printed parts' first pass

The servo model's back-EMF damping (kt²/R, about 0.6 N·m·s/rad on an STS3250) on the small links' bare inertia was numerically unstable at a 1 ms step. A real servo's rotor, geared 345:1, adds a large reflected inertia: BAM's STS3215 fit gives 0.022 kg·m², used as a placeholder (0.02) for both servos until the bench fit. kt and R are now derived at the firmware's 97% duty cap, so the model reproduces the datasheet's stall torque and no-load speed exactly.

The first CAD pass (`cad/parts.py`) draws the legs, pelvis and torso as plates and shells round the servo cases: nylon-carbon hip brackets, thighs, shins and ankle cross pieces, PETG feet, pelvis and torso frame, TPU soles. It weighs 0.43 kg for the legs and pelvis and 0.07 kg for the torso frame (estimates were 0.37 and 0.10), modelled at wall thickness as solid perimeters. No fasteners, horn bolt patterns or bearing seats yet, and no stress check. The frame budget item is split into leg, torso, arm and head frames so the CAD takes over the first two while the arms and head stay estimates.

## 2026-11-09: v0.1 numbers: 0.6 m, 3 kg, three servo buses, a torque rule for servos

Proportions follow Marvin Bot's: hip axis 0.29 m (thigh 0.12, shin 0.12, ankle 0.05), shoulders at 0.48 m, 0.20 m wide. The estimate is 2.85 kg bare and 3.05 kg with the add-on shells (servos 1.50 kg); the target is 3.0 kg bare and the limit 3.5 kg. Three buses (one per leg, one for the upper body) keep each bus busy 18–25% of a 50 Hz cycle with a sync write and a sync read (`tools/check_description.py`), leaving room for 100 Hz. The servo torque rule replaces Marvin Bot's 70%-of-peak rule: peak torque within 60% of stall at the pack's empty voltage (10.5 V: 2.57 N·m on an STS3250, 1.54 N·m on an STS3215) and RMS within the rated torque. A first hand check: a deep double-support squat needs about 1.3 N·m per knee and single support while walking about 0.9 N·m, both inside the rule; getting up is checked in phase 1 before ordering.

## 2026-11-09: a servo model fitted on the bench, after BAM

The servos have no torque mode: the policy sends target angles and the servo's firmware closes the loop. Simulation copies that loop with BAM's model structure (Rhoban, Apache-2.0): a duty cycle from the firmware's P gain and the position error, a motor with an effective torque constant and resistance on the supply voltage, and friction. Until the bench fit, kt and R are derived from the datasheet stall torque and no-load speed, and the gains from BAM's STS3215 figures (`description/actuators.yaml`). Phase 2 fits the model from pendulum tests and training randomises around the fit. Alternatives: Isaac Lab's ideal PD with heavy randomisation (fast to start, likely to need repeated real-world tuning) and a learned actuator network (needs much more bench data; a later option).

## 2026-11-09: onboard compute, power, camera

The Orin Nano Super 8 GB runs a 50 Hz control loop outside ROS (servo I/O, ONNX policies, safety) and light vision (AprilTags, a ball or person detector). Training, teleoperation and any vision-language-action model stay on the desktop; a small (~0.5B) VLA onboard is a later experiment. A 3S Li-ion pack of about 3 Ah (35 Wh) feeds the 12 V servos directly through a fuse and the e-stop, with a buck-boost for the computer, for 25–40 minutes. A wide-angle CSI RGB camera sits on the pan-tilt neck; depth comes later if stairs or obstacles become goals. Alternatives: a tether until walking works (the robot then behaves differently untethered), 4S with a 12 V buck (needs a 20–30 A converter), a stereo depth camera (mass high up, cost).

## 2026-11-09: a printed frame

Everything is printed on a desktop FDM printer: PETG or PLA+ brackets and shells, nylon-carbon at the hips and knees, steel pins and small bearings on the far side of loaded joints, heat-set inserts. No mill. The stress check (copied from Marvin Bot) uses printed-material properties with a derating for layer direction. Alternatives: milled aluminium hip and pelvis plates (brings back the mill), bought aluminium servo brackets (vendor geometry, generic look).

## 2026-11-09: Feetech STS servos, 23 joints with Marvin Bot's names

Feetech STS3250 (4.9 N·m stall, 75 rpm, 75 g) on the twelve leg joints and STS3215 12 V (C018, 2.9 N·m stall, 45 rpm) on the arms, waist and neck: magnetic 12-bit encoders, a 1 Mbit/s bus, readable position, load, voltage and temperature, the same protocol as Marvin Bot's neck servos. The layout keeps Marvin Bot's joints except the wrists and hands: 6 per leg (roll-first hip, knee, ankle pitch and roll driven directly, no linkage), 4 per arm, waist yaw, 2 neck. The same names let the motion pipeline carry over. No hands in v1; a 1-DOF gripper may follow. Alternatives: Dynamixel X-series (a real current mode and less backlash, but 3–5 times the servo cost), STS3215 throughout (a 0.45 m robot with thin knee margins), potentiometer bus servos (low resolution and range), 27 joints with wrists (little gain without hands), 12 leg joints first (cheapest, but no upper-body skills).

## 2026-11-09: a separate repository, tools copied from Marvin Bot

Marvin Bot's Lite variant works because it is Max's upper body unchanged. The mini shares no parts, scale, actuators or fabrication with Max, so it is its own repository with the same layout and conventions, and Marvin Bot's tools are copied, trimmed and adapted for servos and printing, credited back. Alternatives: a third variant in Marvin Bot (most tools would need servo and print branches, and Max's CI would grow) and a shared tools package for both (cleaner long term, but means refactoring Marvin Bot first).

## 2026-11-09: built in stages, one order after the simulation check

As Marvin Bot, simulation comes first, but at about $1.4k the kit is bought in one order once phase 1's torque checks confirm the servo assignment, and the bench fit runs on the first servos to arrive. Nothing is ordered without the owner's OK.
