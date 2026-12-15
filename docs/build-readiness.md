# Reframe build readiness

**Hold the standard frame print run and all powered assembly.** The standard
one-piece sleeves prevent insertion of 21 rigid servo cases, including both knees.
Use the separate [unpowered fit kit](fit-kit.md) for a measured trial. Keep it
out of the normal print directory. The alternate relies on removable pieces and
needs its own strength validation. The purchase list is unchanged. Physical fit,
connectors, cable lengths and power delivery all remain open.

## Before committing the stock

1. **Check one of each servo against the [measurement table](assembly.md#before-printing).**
   Record case length, width and axial depth (45.22 × 24.72 × 29 mm), shaft offset
   (10.1 mm), actual label heights, drive and follower face heights (4.86 and 3.55 mm),
   and both horns' four M3 holes on a 14 mm circle. Include the follower centre screw
   and the plugs with wires bent alongside the case. A 2.2 mm tab leaves 2.8 mm of
   M2 × 5 screw inside the servo. Verify at least 3 mm usable depth and thread fit
   against the actual fastener. Stop for bottoming, forced alignment or cracked tabs.
2. **Trial the joint.** Verify hole size, insert fit and layer bonding in the intended
   material and print orientation. Use the **alternate** left thigh and shin sets from the
   same revision. Dry-fit the knee before inserts, adhesives or final tightening.
   Verify both horns seat squarely, the case can be removed and
   the follower turns without rubbing or loading the shaft sideways. Record horn
   indexing and the zero correction needed on the 25-tooth spline.
3. **Prove the sequence.** Try the actual tools at the positions below, especially
   the torso before fitting the neck. Record which screws must be fitted off the
   adjacent joint and whether the driver can fully engage, turn and withdraw.
   Stop if any required screw cannot be seated and removed without straining the print.
4. **Check one complete side with the pack disconnected.** Include an ankle at +5.5°
   pitch beside the relieved shin, the heel cap, the hip folded through 120°,
   the torso, wrist, covers and all service loops. Move slowly within the coupled
   limits. Check plug retention, slack, pinching and pad contact. Record the narrowest
   physical gap and its pose. Repeat on both sides before motion. Stop for rubbing,
   tension or any gap lost to play, print error or deflection.
5. **Dry-fit the populated bay, straps and lids.** Follow the [bay order](assembly.md#build-order)
   and the inspection points below. Weigh the assemblies with their hardware, harness,
   pack and covers before accepting the mass budget.

## Servo insertion

A collision-free final pose can trap a part on all sides. The
[entry check](../cad/case_access.py) uses the finished host print alone. It
sweeps a case into the sleeve from the drive side, with the labels, drive horn
and any required follower fitted, plugs out. It measures the full swept volume
continuously along the axis. A thin rib between two sampled poses still counts.

| Standard sleeve | Count | Finding |
|---|---:|---|
| Retaining tabs on both faces | 21 | All trap even the bare rigid case. A different approach angle cannot release it. |
| Hip yaw, shoulder roll and neck yaw | 5 | No axial interference above 0.001 mm³. Check actual tolerances. |
| Waist yaw | 1 | A 0.0014 mm³ seated interference exceeds the entry screen threshold. Inspect the fit. |

The trapping check is independent of tool clearance. In the modeled rectangular
45.22 × 24.72 × 29 mm core, a 12.2 mm radius ball fits with its centre up to
2.29 mm either way from the centre in the length–depth plane. To leave a box
around the sleeve, the case centre must cross a face. Whatever the rotation,
a line in that plane is parallel to the face. A 4.58 mm segment of admissible
ball centres must therefore fit there. Expanding just five parallel sections
of plastic per face by the corresponding ball radii leaves at most **1.83 mm**
of connected span on any of the 21 closed sleeves. The test allows extra room
at edges. It rules out rigid entry without relying on material flexibility.
Do not pry apart the lips, disassemble a servo or press it through a sleeve.

The two elbow seats also have 0.0143 mm³ of modeled interference each.
The [fit kit](fit-kit.md) checks its own alternate paths. Test access with
the actual case. A closed shin collides with the follower centre screw,
which stands 0.45 mm proud. The [split knee approach](fit-kit.md#what-the-cad-checks-cover)
clears that screw by seating the two sides separately. Other yokes still
need their own mating checks. Stop if either plate has to flex.

## Straight driver access

The normal [CAD collision test](../cad/check.py) checks the installed screws.
[Servo features](../cad/servo.py) reserve a local opening extending 16 mm from the
head **seat**. Neither establishes a path for an actual tool. The
[driver audit](../cad/tool_access_audit.py) checks straight cylindrical shafts from the
**top** of each screw head in the zero pose. It includes the host print, other prints
and servo bodies up to and including that build step. The stage for each case comes
from its M2 screws. Hits over 0.001 mm³ count. The results below count screws once,
giving priority to hits on the host.

| Shaft reach × outer diameter in mm | Own print obstructs | Only other parts obstruct | Clear in screen |
|---|---:|---:|---:|
| 40 × 3.0 for M2, 40 × 2.4 for M3 | 24 | 72 | 264 |
| 40 × 3.0 for M2, 40 × 2.4 for M3, [staged](assembly.md#off-robot-fit-sequence) | 24 | 0 | 336 |
| Same staged check, unpowered fit kit with six screws fitted on the bench | 10 | 0 | 350 |
| 40 × 2.0 for both, sensitivity check only | 22 | 66 | 272 |
| 16 × 3.0 for M2, 16 × 2.4 for M3 | 4 | 64 | 292 |

The 2 mm cylindrical trial is deliberately optimistic. A 2 mm across-flats hex key
is wider at the corners. Measure the shaft, bit holder, bend and usable insertion
length of the actual tool. The default 40 mm trial found the following obstructions
in the part itself, independent of neighboring parts and joint pose.

| Host and screw | Both sides combined | First plastic beyond head |
|---|---:|---:|
| Torso, shoulder pitch case M2 × 5 | 4 | 14.40 mm |
| Torso, neck yaw case M2 × 5 | 2 | 28.90 mm |
| Foot, ankle roll follower M3 × 6 | 2 | 35.80 mm |
| Shoulder bracket, shoulder pitch drive M3 × 6 | 8 | 37.91 mm |
| Upper arm, shoulder yaw case M2 × 5 | 8 | 38.66 mm |

The [off-robot sequence](assembly.md#off-robot-fit-sequence) delays each
connection until the adjacent module is ready. The staged check keeps every
servo and print already connected to either side of that joint. It removes all
72 neighboring-part hits without changing the 40 mm shafts. This is conditional
on seating the servos and mating the modules. The straight trial excludes handles,
screw insertion, wiring, electronics and other fasteners.

### Remaining tool routes

The [additional trials](../cad/driver_trials.py) use the same staged geometry
and include case and horn screws already fitted, also treating the other screws
of the current connection as seated. The M3 check bounds a loose screw entering
sideways, the key sliding in from the same side, turning through 60° to reindex
and withdrawing. It uses a 2.5 mm diameter envelope around a 2 mm across-flats
key, 60 mm long arm and at most 3 mm centreline bend radius. The two short-leg
lengths are separate test dimensions. Measure tip to the centreline of the long
arm. A key with different dimensions needs a new clearance check.

| M3 × 6 positions | Short leg | Minimum turn gap | Side entry gap | Loose screw gap |
|---|---:|---:|---:|---:|
| Shoulder pitch drive, 8 | 19.5 mm | 0.810 mm | 2.060 mm | 0.349 mm |
| Lower ankle roll follower, 2 | 27 mm | 0.350 mm | 0.550 mm | 0.150 mm |

The standard and alternate prints gave the same nominal minimum gaps.
The 0.150 mm gap is especially sensitive to
printing error. The checks exclude fingers, grip, the inside of the socket and
the applied torque. See the [turning directions](assembly.md#trial-key-routes)
and confirm the tool can engage and come back out without side load.

For the **14 M2** positions, a longer trial checks a 160 mm deep, 3.6 mm
diameter passage for the 3 mm shaft and separately checks an 18 mm diameter
handle starting 90 mm from the head. The eight shoulder
yaw lines cross a single 2.4 mm wall in the vacant elbow sleeve at 38.66–41.06 mm.
Only the unpowered kit has access holes there. In the standard torso, four
shoulder pitch lines cross the neck structure and reach the opposite shoulder
sleeve at 53.8–56.0 and 88.05–90.25 mm. Two neck yaw lines intersect torso
material from 28.9 to 139.2 mm along the path. All six torso handles also hit.
Removing the loose shoulder rails alone leaves the same first obstructions.
Do not drill through the opposite screw seats or the torso frame.

### Torso driver check

The [unpowered trial](assembly.md#torso-fit-trial) puts those six screws
through separate 2.2 mm seats while the cases are loose. A 2.4 mm ledge
in the frame supports each seat around a 4.6 mm pocket for the 4 mm head.
The case and seats enter together. The two farther rear tabs on each sleeve
stay fixed. The extra plastic amounts to 1,046 mm³ or 1.26 g of PAHT-CF
relative to the standard torso. Each loose seat bears over 19 mm² on its
ledge in nominal CAD. The trial retains the original screw positions and
all bearing material under the heads. It changes how loads reach the frame.

The [structural check](../cad/fit_strength.py) of the alternate torso used
the 4.3 kg mass limit, the original servo efforts and a 3 mm mesh.
With rigid case contact at the sleeve walls, the worst smoothed stress
was 9.4 MPa under shoulder pitch torque, a factor of 2.66 against the
assumed 25 MPa yield strength. The largest raw stress outside the rigid
patches was 16.17 MPa under neck torque. The model gives the removable
seats and rails no structural credit. It does not predict seat rotation,
crushing at a ledge, fastener preload or the effects of loose printed fits.
Check the actual seat contact before inferring strength from this result.

The [torso check](../cad/torso_fit.py) sweeps each pre-fitted pair and its
case past the other two installed servos. The three paths cleared. It also
models placing, turning and withdrawing the driver for all 20 M2 screws,
including the eight outward screws on the loose shoulder rails. Six inner
screws need a compact tool even though a straight 40 mm shaft clears them.

| Inner screws into fixed tabs | Minimum gap during side entry with the screw on the driver |
|---|---:|
| Shoulder pitch, two per side through the front window | 1.10 mm |
| Neck yaw, two from the lower rear opening | 3.12 mm |

The trial envelope is 28 mm long, with a 3 mm diameter shaft exposed for
9 mm and a 10 mm diameter grip for the remaining 19 mm. A 15 mm grip fails
at both shoulders. Measure the actual driver, holder and engaged length.
The table covers transfer into alignment, excluding the final axial stroke
where the head contacts its seat. That stroke was checked for overlap.
The model omits fingers, screw retention on the bit, applied torque and
the wiring. Verify tool control, fit, removal and strength before accepting
this assembly. The standard frame remains on hold.

## Interfaces and wiring

- The [torso tests](../tests/test_torso_access.py) cover the loose component envelopes
  and 5 mm diameter driver paths to the 20 computer and board screws. Check a detachable
  switch block, both upper boards staged 11.5 mm below their seats, the lower boards,
  then switch base and latch. Verify the actual 11 mm assumed adapter height, solder
  tails, relay, terminals, plug orientation and access to remove both fuses. Only
  **0.12 mm** separates a nominal fuse holder and header. Test the populated layout
  before committing to the board.
- [Electronics envelopes](../cad/electronics.py) allow a 70 × 55 × 19 mm pack.
  Measure the wrapped pack, protection board, tape, leads and strap overlap.
  The nominal 12.7 × 1.5 mm straps have 0.3 mm per side at the slots.
  The boost regulator box starts only 0.1 mm outside the side wall. Moving that
  box outward by 0.9 mm to allow 1 mm total stand-off leaves about 0.45 mm to
  the rear torso cover and 0.73 mm to the rear belly cover. Check the real board,
  insulation and solder joints with both covers seated.
- [Harness estimates](../cad/harness.py) give 17 short servo connections within
  215 mm, five 300 mm and five 400 mm leads. Hip pitch to yaw uses 391 of 400 mm
  on each side. First leg leads use 269 and 279 of 300 mm. The **separate** leg
  power routes are 365 and 339 mm. Check the actual terminal-to-terminal lengths,
  plug keying and pin order, routing through the waist and strain relief before trimming.
- The IMU route is **427 mm**. The [workbook](../bom/bom.xlsx) specifies at least
  450 mm and warns that the [linked example](https://www.adafruit.com/product/4397)
  is only 150 mm. Check the lead in hand. Verify the IMU orientation and 40-pin
  header end. Log sample timing and dropouts on the real host given the
  [BNO08x I²C limitations](https://learn.adafruit.com/i2c-addresses/troublesome-chips).
- The camera route uses 286 mm of a 300–400 mm ribbon. Verify connector pitch,
  contact side, latch, lens framing and a free neck loop. USB routes span 78–149 mm.
  Trial all three right-angle plugs together. The USB-A heads should project at most
  9 mm into about 10 mm of space. Verify all leads with the covers installed.

## What passed on the computer

| Check | Evidence and boundary |
|---|---|
| Description and kit | Both URDFs and CAD mass model matched. The 34 purchase lines remain unchanged. The model uses 14 STS3250 and 13 STS3215-C018 servos. The [fastener counts](../tests/test_reframe.py) include 192 M2 × 5 case screws, 60 / 104 / 4 M3 horn screws of length 6 / 8 / 12 mm and 32 shell insert pairs. |
| Print files | A clean export produced 60 STL designs and four optional two-colour 3MF alternatives. Print the finger pad four times for 63 pieces total. The [stock estimate](reframe.md#same-purchase-list) leaves 147 g black PETG and 220 g PAHT-CF before supports, purge or failed prints. Check sliced totals against remaining stock. |
| Mass | 3.859 kg bare exceeds the R2 target by 259 g. The estimated 4.213 kg covered leaves only 87 g against the 4.3 kg limit. |
| Static geometry | 76 sampled poses passed the configured checks. General overlap tolerance is 50 mm³ and drawn hardware and same-link cover checks use 0.3 mm³. Selected hardware checks grow the solids by 0.1 mm. These volume limits do not guarantee a positive running gap. |
| Installed thigh | In the 151-pose neutral sweep from −30° through +120°, minimum gap was 4.298 mm at +120°, left hip yaw case to torso. Other hip and waist angles can close it further. |
| Motion | The [recorded assisted gallery](skills.md#hand-clearance-in-the-replay) reports 6.35 mm minimum hand gap and 4.50 mm installed thigh gap at 11.1 V and 10 ms, over 140,430 physics samples. The hand screen covers 32 selected printed pairs. Unassisted v8b had overlaps in six clips. Never combine independent joint extrema or assume another clip cleared. |
| Loads | The bare and covered 10.5 V [torque cases](../sim/mujoco/check_torques.py) passed. For moving policies, [the model](../description/robot.yaml) allows excursions above 60% of empty-voltage stall for up to 50 ms and 5% of a segment, with RMS bounded by rated torque. Actual thermal, servo and supply behavior remain open. |

### Load limits to verify

The existing [structural screen](reframe.md#structural-screening) assumes isotropic
25 MPa yield with a target factor of 2.2. The moving PETG jaw at full blocked stall
**misses** that target (2.12 and 1.94 on two meshes). Its modeled 60% case gives 3.6
and 3.3 for centred, closed contact. Verify the limits and their units on the real
servos after power cycling, especially neck IDs 32/33 at 30% and grippers 46/56 at
60%. YAML cannot enforce a physical torque cap. Avoid extrapolating to sustained,
off-centre, open-jaw or full-pack loads.

Inspect the PAHT-CF shoulder tab beside the 0.11 mm relief. A local 25.18 MPa
neck-load peak varied substantially on remeshing. Check the actual layer direction,
moisture conditioning, insert retention, PETG creep near warm servos and load-bearing
mounts. Establish allowable loads on physical samples and verify the restraint
attachment independently before relying on it.

The new [split knee analysis](fit-kit.md#strength-of-the-split-parts) and
[torso analysis](#torso-driver-check) apply only to the alternate prints.
The reinforced cheek still has local stress peaks over twice the assumed
yield strength. With only screw support, the thigh’s modeled factor drops
to 1.22. Keep the trials unloaded until physical fit, material properties
and the load paths have been verified.

## Hold points before power and motion

1. **Verify the power path against actual part ratings.** The [electrical plan](../electrical/README.md)
   estimates 2.5–3.5 A RMS and 8–12 A pulses per leg. The first lead still carries
   that leg through 5264-type contacts estimated at about 3 A. Confirm the actual
   crimps, conductors, contacts, return paths and temperatures. Verify the bypass
   of adapter power distribution against the
   [adapter's 5 A limit](https://docs.waveshare.com/Bus_Servo_Adapter_A/FAQ).
   Adding two coincident leg pulse estimates gives 16–24 A before other loads.
   Actual pack current is unknown. The 10 A continuous pack spec,
   protection board, relay and 20 A servo fuse do not establish an allowed pulse.
   Confirm pack protection, allowable pulses, trip curves, branch protection,
   connector ratings and fault interruption with a qualified electrical review
   before energizing. Leave unknown pack internals and protection unmodified.
2. **Bench evidence first.** Follow the [safety plan](safety.md) and component
   instructions. Record current, voltage sag, temperature and fault behavior on
   a current-limited supply, starting with no servos, then one restrained servo
   per bus. Verify the independently fused compute branch and regulated 19 V.
   Demonstrate that stop and loss of the stop circuit cut every servo while
   logging continues. Reset must require deliberate re-enabling before motion.
   Verify overtemperature, overload, brownout, controller loss, stale commands
   and watchdog handling before testing on battery.
3. **Validate the actual control loop.** Check all 27 IDs, joint directions, offsets,
   configured limits and sensor timestamps. The predicted 6 / 6 / 15 servo buses
   take 3.70 / 3.70 / 6.04 ms per cycle. Measure latency and jitter under load
   against [R30](requirements.md) at 50 Hz and under 5 ms jitter. Fit the servo
   model and repeat simulation and clearance checks before restrained motion.
4. **Record runtime and performance separately.** One 3.3 Ah pack at nominal 11.1 V
   stores an estimated 36.6 Wh. Even using the entire nominal capacity, R40's
   25 minutes implies about 88 W average total input. Usable energy, losses and
   cutoff under load require measurement. Autonomous recovery and walking on the
   physical robot remain unverified.

## Reproduce the preflight

From the repository root with the development, CAD and simulation extras installed,
run the following read-only checks. The entry and driver audits are diagnostic. Add
`--require-clear` to `cad.case_access` or `cad.tool_access_audit` to fail on obstructions. Use the actual
`--pan-mm`, `--hex-mm` and `--reach-mm` for a tool comparison.

```sh
python tools/check_description.py
python tools/build_urdf.py --check
python tools/bom/book.py --check
python -m cad.build --check
python -m cad.export --check
python -m cad.harness --check
python -m cad.harness
python -m cad.check
python -m cad.check_thigh_clearance --sweep --installed --min-gap-mm 2
python sim/mujoco/check_torques.py
python sim/mujoco/check_torques.py --covers
python -m pytest -q tests/test_preflight_access.py tests/test_fit_kit.py tests/test_reframe.py tests/test_torso_access.py \
  tests/test_description.py tests/test_torque_support.py tests/test_fea.py tests/test_fea_quality.py
python -m cad.case_access
python -m cad.tool_access_audit --details
python -m cad.tool_access_audit --staged --details
python -m cad.tool_access_audit --staged --fit-kit --details
python -m cad.fit_kit --host torso
python -m cad.driver_trials
python -m cad.driver_trials --fit-kit
```

To repeat the optional regulator fit check, translate the nominal envelope along
the outward side-wall normal. These results assume rigid boxes and an uncompressed
1 mm mounting layer. The parts and hardware below share the torso link frame.

```python
from cad.build import all_parts

parts = {p.name: p for p in all_parts()}
items = parts["torso"].extra["hardware"]
boost = next(it.solid for it in items if it.name == "boost regulator")
trial = boost.translate([0, 0.9, 0])
for key in ("torso_cover_back", "torso_belly_back"):
    print(key, trial.min_gap(parts[key].solid, 5.0))
```

The export check validates quantities, budgets and the print comparison. To generate
actual slicer files follow [Printing](assembly.md#printing). For each new motion repeat
the [rollout checks](skills.md#hand-clearance-in-the-replay) with its own recorded joint
angles. Keep a local record of revision, component variants, printed masses, measured
dimensions, failing positions and photographs. Recheck affected steps after any change.
