# Power and wiring

How the pack feeds the servos and the computer, where the e-stop cuts in, which bus each servo
is on and how the computer reaches the servos, the IMU and the camera. Not yet built or
tested: every rating here is from a datasheet or a listing, and the currents are estimates from
the simulation, to measure on the bench (phase 2) and in the first powered build (phase 3).

> [!WARNING]
> **Hold powered assembly.** This is a proposed layout. Review the
> [hold points before power and motion](../docs/build-readiness.md#hold-points-before-power-and-motion)
> and [safety notes](../docs/safety.md). The onboard controller and fault responses
> are [planned for phase 2](../docs/plan.md#repository-growth).

```text
pack (3S, 10.5-12.6 V), in the chest ── BMS (in its negative) ── XT60
  │   (the lead back over the computer's top into the board bay, to the power board)
  ├─ 20 A fuse ─┬─ relay contact (normally open) ── servo rail, 12 V (terminal strip)
  │             │                                     ├─ the upper bus's four headers: arms, neck, waist
  │             │                                     └─ 18 AWG down through the waist:
  │             │                                        each leg's 12 V, spliced in at its hip roll servo
  │             └─ e-stop (normally closed) ── relay coil
  │
  └─ 5 A fuse ── boost regulator, 19 V (outside the left side frame) ── 5.5 x 2.5 mm plug ── Orin Nano dev kit
```

Where everything is (`cad/electronics.py` draws each board at its outline and height, and the
clearance check holds them clear of the frame, the shells, the servos and each other through
every pose; [docs/media/wiring.png](../docs/media/wiring.png) shows them with every cable):

| Where | What |
|---|---|
| The chest, on the chest plate in front of the computer's top | the pack, between two side lips on a ledge, held by two hook-and-loop straps round the lips' front edges; its BMS on its front between the straps (foam tape); its leads out of its right end |
| The board bay, behind the computer, on four printed standoffs each on the middle plate's back face (M2.5 x 8 screws), their parts facing back | low on the left the left leg's bus adapter, low on the right the right leg's, above the left one the upper body's, above the right one the power board (relay, the two fuse holders, terminal strip, the upper bus's four headers) |
| The back, in its pod | the e-stop switch, its contact block over the bay |
| Outside the left side frame, behind the computer's ports, under the belly shell | the boost regulator (foam tape) |
| Inside the pelvis's back wall, behind the waist servo, below the deck | the IMU (foam tape) |

## The servo rail

- The servos run straight off the pack (`description/robot.yaml`, `power.servo_rail`): 10.5 V
  empty to 12.6 V full, within both servos' ranges (STS3250 9-12.6 V, STS3215-C018 4-14 V).
- **Fuse:** 20 A mini blade fuse in a PCB holder on the power board, first thing after the
  pack's XT60. It protects
  the wiring, not the servos: a slow-blow blade fuse rides through a stall or a fall's spike of
  a second or two.
- **E-stop:** the e-stop switches the relay's coil, not the servo current. Its normally-closed
  contact sits between the fused 12 V and the coil, so pressing it, or a broken wire, drops the
  relay and cuts every servo. The computer stays powered (`docs/safety.md`). It is a 22 mm
  mushroom switch (latching, twist to release; 40 mm head) flush in a round bezel in the torso's
  back (`cad/frame.py`, `ESTOP_*`), between two steel eye bolts. Its head stands past them, so
  the robot lying on its back latches it off (`docs/decisions.md`, 2026-12-02). A switch with two normally-closed contacts takes both
  in series. A hand-held switch on a lead (for tethered tests) goes in series with it.
- **Relay:** a 12 V sub-miniature automotive relay for PCB mounting, such as Hongfa's HFKC
  (12.9 x 12 x 9.9 mm, 30 A switching, 20 A carried at 13.5 V: the fuse's rating; from a
  distributor's listing, so check the datasheet of the part bought). The board leaves room for a
  micro-ISO-footprint relay up to 22.5 x 15 x 16 mm instead. Its coil must pull in at the pack's
  empty voltage (10.5 V; most 12 V relays pull in at about 8 V). Put a diode across the coil
  (cathode to +) unless the relay has a resistor or diode built in.
- **Power board.** A 33 × 42 mm perfboard sits beside the upper bus adapter behind the computer,
  with its parts facing back. The relay sits along the outboard edge. The fuse holders run across
  the top (servos, 20 A) and bottom (computer, 5 A). Two pairs of bus headers flank the terminal
  strip, one pair above it and one below. The layout in [the electronics drawing](../cad/electronics.py)
  leaves a 5 mm diameter circle clear around each of the four M2.5 mounting axes, 3 mm from each edge.
  The computer's four USB ports take the three adapters.

  **Check the fit on the bench first.** The header rows are nine 2.54 mm pitches
  apart. The modeled fuse holders reach the board edges, with just 0.12 mm to each header
  pair. Treat this as an envelope study. Lay out the actual components, plugs, diode, wire bends and
  pins on the perfboard grid before drilling or soldering. Confirm the real fuse holders can be
  serviced and the screw heads and key clear all parts.

  **Trial assembly with the battery disconnected.** With the shells off, bring the detached
  switch contact block through the rear window and hold it in its pocket above the boards.
  Feed the two upper boards in 11.5 mm below their final height. Lift them inside the bay
  before seating them on their standoffs. Bring the lower boards straight in. Reach the two
  upper inboard screws through the small holes in the switch bezel. Slide the switch base up
  behind the panel through the rear window, then fit the switch head and latch the contact block.
  Verify this sequence with the particular switch and connectors. The [CAD tests](../tests/test_torso_access.py)
  cover the insertion paths of the loose envelopes and the screw paths through the frame.
  They omit the latch travel, solder pads, wiring and the internals of the bought adapters.
- **The upper bus's four chains** (each arm, the neck, the waist) start at four three-pin
  5267-type headers on the power board, wired in parallel: ground to the terminal strip's ground,
  V to the switched 12 V, and the data pins together to the upper adapter's data line. The
  adapter's own servo socket then carries only data and ground, as the legs' do.

### Feeding the legs around their adapters

Each bus adapter (Waveshare Bus Servo Adapter (A)) passes the servo power through, and its
maker rates it at 5 A in all. A leg's chain draws more than that at its peaks. Estimated from
the simulation (current about in proportion to torque, STS3250 4.2 A at its 4.9 N·m stall):

| | knee | whole leg (6 x STS3250) |
|---|---|---|
| walking, RMS | about 1 A | about 2.5-3.5 A |
| peaks (a step's push, a fall) | up to 4 A | 8-12 A for tens of ms |

So each leg takes its 12 V and ground from the power board's terminal strip on its own 18 AWG
pair, which runs beside the chain's first lead down through the waist and is spliced into that
lead at the hip roll servo's plug (cut the lead's V wire there and splice the feed onto the servo
side; the ground stays common). The adapter then carries only the data line and the ground
reference. The upper chains take power at the four board headers as described above.
Each shoulder pitch motor is an STS3250. The other upper body motors are STS3215s.
Validate the distribution and connectors under load before operating the assembled robot.

The first lead of each leg chain still carries the whole leg's current through its 5264-type
contacts (estimated at about 3 A each). Their suitability for the estimated peaks is
an [open electrical review item](../docs/build-readiness.md#hold-points-before-power-and-motion).

## The computer's rail

- **Fuse:** 5 A blade fuse (the same blade size as the servo fuse, so one assortment covers
  both), on its own branch from the pack, before the relay, so the e-stop leaves it powered.
- **Regulator:** a boost regulator, 2.9-20 V in, set to 19 V (Pololu U3V70A or similar). The
  Orin Nano dev kit's jack takes 9-20 V, but the pack sags below 10 V under load, so a boost
  keeps it steady. Set the output on the bench, with a meter, **before** connecting the computer.
  The U3V70A has no reverse-polarity or output short protection: hence the fuse.
- **Plug:** a 5.5 x 2.5 mm right-angle pigtail, 16 AWG, cut to about 15-20 cm. Check with a
  meter that the centre pin is positive.
- The Orin draws up to about 25 W, so about 2.5-3 A from the pack at 10 V.

## Wire and connectors

| run | wire | connector |
|---|---|---|
| pack to the power board (over the computer's top into the bay), fuse to relay, relay to the terminal strip | 16 AWG silicone | XT60 at the pack |
| the leg feeds, power board through the waist to each leg's first lead | 18 AWG silicone, twisted pair | spliced, heat-shrunk |
| to each adapter's terminal, for its logic | 22 AWG | its screw terminal |
| relay coil and e-stop | 22-24 AWG | — |
| computer branch: the 5 A fuse out through the left side frame's window to the boost regulator, then forward to the jack | 16-18 AWG | 5.5 x 2.5 mm plug |
| BMS sensing | the pack's balance lead | JST-XH 4-pin |

## Battery and BMS

- The pack (3S1P, 3.3 Ah, about 37 Wh, 10 A continuous) comes with an XT60 and a JST-XH 4-pin
  balance lead (black, then three red), and an LED charge-indicator board that plugs into the
  balance lead. It stays off the robot and goes on the balance lead only to read the charge.
- The pack's internal protection is [unverified](../docs/build-readiness.md#hold-points-before-power-and-motion).
  The design assumes the pack has no protection board of its own. In that case, a
  3S BMS (15-20 A continuous) goes in the pack's negative lead: the pack's − to the BMS's B-, the
  BMS's P- to the XT60's −. Its over-current trip must sit above the servo peaks (most 20 A
  boards trip at 30-40 A). The need for an external BMS remains subject to review.
- The BMS senses the cells by tapping its B-, B1, B2 and B+ off the balance lead's wires, not by
  taking its plug, so the plug stays free for the LED board or the charger. Find each wire by its
  voltage from the black one (about 0, 4, 8 and 12 V up the stack) and solder B- first. A
  3S balance extension makes a tidy tap: solder the BMS onto its wires, and its far plug goes to
  the LED board or the charger.
- Charging: a balance charger in Li-ion (or LiPo) balance mode at 4.2 V a cell (12.6 V), never
  LiHV, at about 1.5 A, attended (`docs/safety.md`), through the XT60 and the balance lead. The
  pack comes out of the front: take the chest shell off, undo the two straps, unplug the XT60.
- The planned control loop would read pack voltage from the servos (each reports its supply
  voltage) and sit the robot down below the empty voltage.

## The buses and their servos

Three Feetech serial buses, half-duplex TTL at 1 Mbit/s (`robot.yaml` `servo_bus`), each on its
own USB adapter. Every servo has its own ID (`robot.yaml` `servo_ids`), set on the bench before it
goes in (the assembly guide's preparation): the tens are the chain, the units its place along the
chain, and no ID is 1, the factory's. A chain is plugged servo to servo in this order, its leads'
lengths in [the assembly guide](../docs/assembly.md#wiring).

| Bus | Adapter | Chain, from the adapter or the power board | IDs |
|---|---|---|---|
| Left leg | in the board bay, low on the left | hip roll, hip pitch, hip yaw, knee, ankle pitch, ankle roll | 11-16 |
| Right leg | in the board bay, low on the right | the same | 21-26 |
| Upper | in the board bay, above the left leg's; its chains from the power board's headers | waist yaw | 31 |
| | | neck yaw, neck pitch | 32, 33 |
| | | left shoulder pitch, roll and yaw, elbow, wrist yaw, gripper | 41-46 |
| | | right: the same | 51-56 |

- Feetech's servos leave the factory at 1 Mbit/s and ID 1; set each ID with one servo alone on
  the adapter (Feetech's setup software, or the SDK), and write it on the servo's case.
- On the computer, set each adapter's USB latency timer to 1 ms (the bus timing in
  `tools/check_description.py` assumes it) and give each a fixed name by its USB serial number
  (a udev rule), so the left leg is always the left leg whichever port it is in.
- The Feetech bus has no terminators: a chain just ends at its last servo's free socket.

## The computer's connections

The Orin Nano developer kit, on end in the torso (`cad/frame.py`), its ports to one side.

| To | How | Where on the computer |
|---|---|---|
| The three bus adapters | USB-C to USB-A leads, about 0.3 m: from each adapter's USB-C (a right-angle head, its lead turned back between the board and the middle plate), out through the left side frame's window behind the computer and forward along the frame's outside, under the belly shell, to the ports (flat 90-degree USB-A heads: there are about 10 mm between the ports and the shell) | three of the four USB-A ports |
| The IMU (BNO085), inside the pelvis's back wall | its STEMMA QT (JST-SH 4-pin) socket to female sockets, at least 450 mm (0.42 m as routed): up through the deck's window and the waist (a loop round its axis) into the board bay, out through the right side frame's window and forward along its outside, then back in through the window's front corner beside the computer's bottom corner and along the board's face, under the module, to the header: black ground, red 3.3 V, blue SDA, yellow SCL | the 40-pin header, along the board's bottom edge: pin 1 (3.3 V), pin 3 (SDA), pin 5 (SCL), pin 6 (ground), an I2C bus |
| The camera (IMX219), in the head | a 22-pin 0.5 mm ribbon, 300-400 mm: down the head frame's spine, a loop round the neck pitch, a long loop round the neck yaw (it twists there, so leave it free), down into the torso | the CAM1 connector (the one nearer the ports), on the computer's top edge; camera 1 in software |
| Power | the boost regulator's 19 V lead, forward along the left side frame's outside | the DC jack (5.5 x 2.5 mm), at the top of the ports |

The routes run to the ports, the header and the camera connector where NVIDIA's carrier board
specification puts them (scaled off its figure, which dimensions only the outline: about 0.3 mm;
`cad/electronics.py`). Down the ports' edge from the top: the DC jack, DisplayPort, two stacks of
two USB-A, RJ45, USB-C; the 40-pin header runs along the bottom edge, the two camera connectors
along the top. Each cable is bought or cut with about 100 mm to spare.

- The IMU is fed from the computer's 3.3 V, not the servo rail, so it stays up when the e-stop
  cuts the servos. The BNO085 also talks over UART and SPI; the I2C wiring here is untested on
  this computer (the BNO08x's I2C needs clock stretching, which some hosts handle badly): if it
  drops readings, its UART on the header's pins 8 and 10 is the fallback.
- The fourth USB port is free: the keyboard at setup, or a USB stick.
- A ribbon does not like twisting: at the neck yaw lay it in a loose loop round the axis, flat
  side to the axis, so the yaw rolls it rather than twisting it.

## Bench and first power-up

These are proposed tests for a future build. The
[electrical review and bench checks](../docs/build-readiness.md#hold-points-before-power-and-motion)
are still outstanding.

1. On a bench supply at 12 V with a 2 A current limit, no servos: check the relay pulls in, the
   e-stop drops it, and the boost regulator gives 19 V. Then connect the computer.
2. One servo per bus, then the whole bus, raising the supply's limit (10 A at most): every servo
   answers at its ID and reads its supply voltage. Press the e-stop: every servo goes limp and
   stops answering; twist it out and they answer again.
3. On the pack, with the robot hung on its stand: a few minutes of the replayed trajectories,
   then feel the leg leads, the relay and the fuse holders for heat.
