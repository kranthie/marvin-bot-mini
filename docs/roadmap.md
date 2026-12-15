# Roadmap

**Phase 1 · Robot in simulation** started on 2026-11-09. [Reframe](reframe.md)
is the default Mini design and uses the original kit. It still needs physical
validation. The [plan](plan.md) describes each phase and its pass checks.

| Phase | Status |
|---|---|
| 0 Foundations | done |
| 1 Robot in simulation | in progress |
| 2 Servo bench | not started |
| 3 Print and build | not started |
| 4 Walking | not started |
| 5 Skills | not started |

## Phase 0

- [x] Repository, licences, acknowledgements, plan, requirements, safety rules
- [x] v0.1 joint layout, servo assignment, buses and power (`description/robot.yaml`)
- [x] Servo specifications and the provisional servo model (`description/actuators.yaml`)
- [x] Mass budget (2.85 kg bare, 3.05 kg with the shells) and draft BOM (`bom/bom.xlsx`)
- [x] Description check: joints, servos, bus timing, torque budget, mass, BOM counts (`tools/check_description.py`)
- [x] Licence check of the open-source references (`ACKNOWLEDGMENTS.md`)
- [x] v0.1 layout agreed by the owner
- [x] GitHub repository created (public since the first release)

## Phase 1

### Reframe

- [x] Update the frame, covers, harness, print list and both URDFs for the [existing kit](reframe.md#same-purchase-list). The hip joints and pelvis stay exposed.
- [x] Check thigh clearance with the servos installed and replay the existing walking and motion policies in MuJoCo. See the [motion tests](reframe.md#motion-tests) for the limits of those checks.
- [x] Check rigid case insertion and screw access. The original mounts trap 21 cases. All 27 have individual insertion paths in the experimental mounts.
- [x] Check the [torso installation sequence](assembly.md#torso-fit-trial) for the six inaccessible M2 positions. Check the split shin without bonding its two sides together in the stress model.
- [ ] Measure the servos and [dry-fit one knee](fit-kit.md). Verify actual tool access and how the sleeve supports the servo. Resolve local stress peaks and test the split mounts before releasing a new frame.
- [ ] Check the hip, waist and electronics bay. Measure the printed mass and check the plugs, wire loops and tool access.
- [x] Repeat the [torso and shoulder analysis](reframe.md#structural-screening) with mesh checks. The earlier extreme shoulder peak remains unverified.
- [ ] Inspect the shoulder screw tab and neck mount, test the printed joints under load, and verify neck and gripper limits on the bench.
- [ ] Check cooling under the covers and verify the camera view.
- [x] Rebuild 30 tracking targets for the new waist position, check hand and thigh clearance, and measure squat and pick-up depth and time near the target.
- [x] Clear the [hand-to-hip contacts](skills.md#hand-clearance-in-the-replay) and check depth and hold time for both deep motions in assisted simulation. Recheck all 30 clips at three voltage and delay settings.
- [x] Check both printed feet, brake ankle roll and record force, slip and joint range at 500 Hz. Repeat all 30 skills with simulated IMU and encoder estimates at three operating points.
- [x] Lift a free block with [pad contact in simulation](skills.md#tabletop-pick-up) and compare the [learned stance planner](assist-training.md) with the analytical controller.
- [x] Compare [precision replay](precision.md) on both libraries. Recheck foot clearance across the sidesteps.
- [x] Reduce rebuilt sidestep error and repeat the high-voltage hip torque failure. Recheck the two marginal tabletop grips at 1 ms intervals.
- [ ] Check the first head turn against a slower target and reduce residual path and arm errors in moving clips.
- [ ] Resolve [driver access and harness fit](build-readiness.md) on an unpowered prototype. Verify the electrical assumptions before motion.
- [ ] Recheck support labels on moving clips, verify the pick-up with a physical object and inspect the [full library](../sim/motion/README.md#inspecting-tracking-frame-by-frame) before hardware trials.

### Original Mini milestones and experiments

The figures below describe the model at each milestone. Earlier stress and motion
tests apply to the corresponding geometry and mass.

- [x] Skeleton (`description/skeleton.yaml`) and URDF generated from the description files (`tools/build_urdf.py`, adapted from Marvin Bot's)
- [x] Servo model after BAM, shared by MuJoCo and Isaac Lab (`sim/servo_model.py`), unit-tested against the datasheet stall torque and no-load speed
- [x] The robot in MuJoCo driven by the servo model (`sim/mujoco/model.py`)
- [x] Torque check, the order gate (`sim/mujoco/check_torques.py`): stand, squat, push-up, sit-up, crouch-rise within the rule; shoulder pitch moved to the STS3250 and arms lengthened to 0.24 m (decisions 2026-11-09, 2026-12-03: the sit-up leans back 50° and the push-up bends the elbows 55°, so a get-up stays out of the deeper poses)
- [x] Code-CAD first pass of the legs, pelvis and torso: meshes and masses in the URDF; 2.92 kg bare
- [x] Frame and shells redrawn (`cad/frame.py`, `cad/shells.py`): servos placed by their real shaft offset, cradles, horn plates and far-side bearings, wrists and pincers, Marvin Bot-style shells hooked and screwed on, clear through every joint's range (`python -m cad.check`, 69 poses); 3.30 kg bare, 3.60 kg with the shells, torque checks pass ([assembly](assembly.md), decisions 2026-11-10)
- [x] Flat walking retrained on the 27-joint model (flat v4, staged: without the torque penalties, with them, then a broader clearance reward); passes the MuJoCo cross-check with and without the shells (decisions 2026-11-11)
- [x] Flat v5, v4 fine-tuned on the covered model (3.90 kg): passes every MuJoCo cross-check with the shells, the full pack with a 5 ms delay included; without them one seed of 11.1 V / 10 ms holds a knee above the rule for 58 ms (allowed 50) ([sim/isaaclab/README.md](../sim/isaaclab/README.md))
- [x] The servo checked against the CAD (2026-12-11): on an STS3250 every figure measured matches `cad/sts.py` (the case, the raised end, label covers, both horns, the face holes); the plugs and the hole depth were not measured and are taken as drawn. Weighed with both horns, the STS3250 is 80 g and the STS3215 60 g (74.5 and 55 g before), which takes the robot to 4.23 kg with the shells and the mass limit to 4.3 kg (decisions 2026-12-11)
- [x] Hardware drawn and checked with the parts (`cad/hardware.py`, `python -m cad.check`): idler pins reworked to clamp only the bearing's inner race, a hex key's way to every screw, STLs laid for printing, pictures of each build step; the stress check leaves out loaded patches too, and every part now reaches 2.2, the hip pitch bracket 3.0 (decisions 2026-11-22)
- [x] Every joint redrawn round the servo as built (`cad/sts.py`, from Feetech's STS3250 and STS3215 drawings): sleeves screwed to the case's faces, drive and follower plates on both horns, no bearings; clear through every joint's range with the plugs drawn (decisions 2026-11-26)
- [x] Renders and animations of the torque check (`tools/render_robot.py`)
- [x] Priced order list (`bom/bom.xlsx`, listings of 2026-11-10): now $1,786 with the computer, servos from WowRobo (decisions 2026-11-10)
- [x] Isaac Lab package (`sim/isaaclab/`): `ServoActuator` (the servo model with a 5-20 ms command delay and per-robot pack voltage and motor-constant spread), Marvin Bot's walking tasks scaled to the mini; robot check passes on Newton and PhysX
- [x] Mirror rule checked (`sim/mujoco/check_symmetry.py`)
- [x] Flat walking: v3 passes the MuJoCo cross-check with the servo model (`sim/mujoco/check_policy.py`): walk 0.2 m/s, turn, stop; 0.3 m/s on an empty pack; knees at 60-81% of rated RMS (decisions 2026-11-10)
- [x] ~~Flat v3 on a full pack with a short delay~~: flat v5 passes 12.6 V / 5 ms, with and without the shells
- [x] Motion pipeline (`sim/motion/`): one tracker plays 30 skills, five for the wrists and pincers, upright in Newton in all and in the MuJoCo check on the servo model in 29, the hardest-working joint at 27-83% of rated RMS ([skills](skills.md), decisions 2026-11-11); retrained on the model with the shells, then with tolerances scaled to the mini, a command delay and balanced squat references: hardest-working joint at 19-71% (decisions 2026-11-29)
- [x] Two-hand wave: holds in MuJoCo after the clips were fitted to the robot's ranges, speeds and collisions and each starts from standing; the other clips 1-3° less exact (decisions 2026-12-01)
- [x] Measured the remaining depth errors on the original Mini. In nominal v8b replay the pelvis reached 24.0 cm and 23.0 cm against targets of 13.7 cm and 17.1 cm. [Reference fit and results](../sim/motion/README.md#fitting-deep-poses-around-the-belly-cover)
- [x] The v8b tracker ran all 30 clips on level ground with torso position estimated from joint encoders and pelvis orientation at nominal and empty pack voltages. The worst position drift reached 11.6 cm in a single clip. [Replay and measurements](../sim/motion/README.md#replaying-with-stance-foot-odometry)
- [ ] Validate odometry over repeated steps with measured IMU drift, servo timing and foot slip. Use those logs to choose between camera corrections and retraining with corrupted torso position.
- [x] Fitted the two deep reference motions around the original belly shell. The original motions had 120 frames above the CAD overlap tolerance. All 570 revised frames clear the printed thigh and torso parts. Screen future deep references with `python -m cad.check_thigh_clearance` because roll and yaw also affect clearance.
- [x] Flat v6-v8 after the sole-height fix in the walking rewards (decisions 2026-11-29): none passes more checks than v5, which stays the walking policy
- [ ] Rough ground: rough v2 (a penalty on torque bursts, `torque_burst`) climbs 1.5 cm stairs and 3 cm ones a little over the torque rule's time limit (54-62 ms of 50), 4 cm only on an empty pack, and no longer turns on the flat; rough v3-v5, trained on the model with the handle, climb 3 cm in one run of thirteen whatever the torque penalties, and then over the rule too: 3 cm stairs are beyond the rule at 4.06 kg, and rough v2 stays the policy (decisions 2026-12-01, 2026-12-02)
- [x] Stress check of the printed parts (`python -m cad.fea`, Marvin Bot's): the frame strengthened until every part but one reaches a safety factor of 2.2 on the strength between layers, the neck servos at a 30% torque limit; 3.59 kg bare, 3.86 kg with the shells (decisions 2026-11-11)
- [x] Harness: bus chains, lead lengths and service loops (`python -m cad.harness`)
- [x] Leads routed along the frame in printed clips, slots where they pass a wall (`python -m cad.wiring`; decisions 2026-11-27)
- [x] Power wiring (`electrical/README.md`): the e-stop on a relay's coil, a 20 A fuse on the servo rail, a 5 A fuse and a 19 V boost regulator for the computer; each leg's 12 V tapped in past its bus adapter, which is rated 5 A (decisions 2026-11-28)
- [x] The electronics' room: the pack in the chest, the bus adapters and the power board behind the computer, the boost regulator outside the left side frame, the IMU inside the pelvis's back wall, all drawn and checked through every pose; every cable routed and held by hook-and-loop ties through printed strap loops (decisions 2026-12-03, `docs/media/wiring.png`)
- [ ] When the parts come: check the computer's connectors against the places scaled off NVIDIA's specification (about 0.3 mm; decisions 2026-12-03, the second entry) and read the 40-pin header's pin 1 end; check that the USB leads' 90-degree USB-A heads stand no more than 9 mm out of the ports (the 10 mm to the belly shell; no listing gives it); the bus adapter's tallest part (taken as 11 mm)
- [ ] The power board's layout, and the leg leads' current measured on the first powered build
- [x] Signal wiring (`electrical/README.md`): each servo's ID (`robot.yaml` `servo_ids`, checked unique and never the factory's 1), the buses' chains, the IMU on the computer's I2C header, the camera's 300 mm ribbon through the neck; in the assembly guide, the electronics at their build steps and a check after wiring (2026-12-03)
- [x] The e-stop in the CAD: a 22 mm switch flush in a round bezel in the torso's back, the power board on a plate in the chest (decisions 2026-11-29, 2026-11-30)
- [x] Two steel eye bolts on the back, almost flush, in place of the carry handle: a rope ties through them to secure the robot; the e-stop's head stands past them, so a fall on the back latches it off, which is accepted (decisions 2026-11-30, 2026-12-02)
- [x] Flat v9c, on the model with the handle: passes all ten MuJoCo checks with and without the shells (decisions 2026-11-30)
- [x] The docs' renders path traced in Isaac Sim (`tools/render_isaac.py`, the MuJoCo renders kept as the way without it) and the 30 skill clips replayed on the 4.08 kg model: all upright, within 0.1 cm of their earlier figures (decisions 2026-12-05)
- [x] Flat v9c re-checked on the 4.08 kg model: passes all ten checks with the same figures as on the 4.06 kg one; a fine-tune on it (flat v10) is no better (decisions 2026-12-05, corrected 2026-12-06)
- [x] Calibrated flat v9c on the original 4.23 kg model and tested both directions of travel, sidestep and turn. All 18 held-out trials passed. [Walking results](../sim/isaaclab/README.md#flat-ground-command-calibration)
- [x] Replayed three held-out left-hand gestures with v8b and a scheduled gripper aperture. Nine trials passed the body and gripper checks. [Left-hand skills](../sim/motion/README.md#left-hand-wave-hand-over-and-knob-turn)
- [ ] Getting up from the floor (R13): the task gets to kneeling, not to standing; recorded get-up clips for the tracker cannot be balanced on the mini and failed (decisions 2026-11-30); next, a get-up keyframed on the robot's own model. Parked

## Hardware checks

1. STS3250 and STS3215-C018 figures from the manufacturer: stall current, firmware gains (P, D, I registers), return delay, sync read support by firmware version. The STS3215-C018 figures are from resellers so far.
2. ~~The Orin Nano Super developer kit's DC input range and mass~~: 9–20 V at the DC jack and 0.175 kg, from NVIDIA's carrier board specification (SP-11324-001 v1.3); a boost regulator to the jack, set to 19 V (the pack sags below 10 V; electrical/README.md).
3. ~~IMU~~: a BNO085 breakout (fused orientation, simpler) on the computer's I2C header, in the BOM.
4. CSI camera: a wide-angle IMX219 (in the BOM); its driver on the JetPack release the Orin Nano runs is still to check.
5. ~~Shoulder torque getting up~~: settled, the shoulder pitch is an STS3250 (decisions 2026-11-09).
6. The STS3250's 75 rpm no-load speed caps walking speed: flat v3 walks 0.3-0.36 m/s within its ratings; faster is untried.
7. The computer stands on end in the torso. Measure the mounting holes, ports and fan clearance on the actual board and check the leads with the covers fitted. The [bay sequence](assembly.md#build-order) shows the board positions and order of assembly.
