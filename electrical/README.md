# Power wiring

How the pack feeds the servos and the computer, and where the e-stop cuts in. Not yet built or
tested: every rating here is from a datasheet or a listing, and the currents are estimates from
the simulation, to measure on the bench (phase 2) and in the first powered build (phase 3).

```text
pack (3S, 10.5-12.6 V) ── BMS (in its negative) ── XT60
  │
  ├─ 20 A fuse ─┬─ relay contact (normally open) ── servo rail, 12 V (power board)
  │             │                                     ├─ upper bus adapter: arms, neck, waist
  │             │                                     └─ 18 AWG down through the waist:
  │             │                                        each leg's 12 V, tapped in past its adapter
  │             └─ e-stop (normally closed) ── relay coil
  │
  └─ 5 A fuse ── boost regulator, 19 V ── 5.5 x 2.5 mm plug ── Orin Nano dev kit
```

## The servo rail

- The servos run straight off the pack (`description/robot.yaml`, `power.servo_rail`): 10.5 V
  empty to 12.6 V full, within both servos' ranges (STS3250 9-12.6 V, STS3215-C018 4-14 V).
- **Fuse:** 20 A blade fuse in an inline holder, first thing after the pack's XT60. It protects
  the wiring, not the servos: a slow-blow blade fuse rides through a stall or a fall's spike of
  a second or two.
- **E-stop:** the e-stop switches the relay's coil, not the servo current. Its normally-closed
  contact sits between the fused 12 V and the coil, so pressing it, or a broken wire, drops the
  relay and cuts every servo. The computer stays powered (`docs/safety.md`). It is a 22 mm
  mushroom switch (latching, twist to release; 40 mm head) flush in a round bezel in the torso's
  back (`cad/frame.py`, `ESTOP_*`), between two steel eye bolts. Its head stands past them, so
  the robot lying on its back latches it off (`docs/decisions.md`, 2026-12-02). A switch with two normally-closed contacts takes both
  in series. A hand-held switch on a lead (for tethered tests) goes in series with it.
- **Relay:** a 12 V automotive relay, normally open, contacts rated 30-40 A DC. Its coil must
  pull in at the pack's empty voltage (10.5 V; most 12 V relays pull in at about 8 V). Put a
  diode across the coil (cathode to +) unless the relay has a resistor or diode built in.
- **Power board:** on a plate in the chest, above the computer and in front of the shoulder
  servos (`cad/frame.py` `POWER_BOARD`, the room for it; `cad/harness.py` `POWER_BOARD`, where its
  leads start), under the front chest shell. It carries the fuse holders, the relay, a terminal
  strip splitting the servo rail and the upper bus adapter (the computer's four USB ports take the
  three adapters, so there is no hub). The plate has a 10 mm grid of 3.2 mm holes for a perfboard,
  screw terminal blocks and cable ties; the layout on it is not drawn yet.

### Feeding the legs around their adapters

Each bus adapter (Waveshare Bus Servo Adapter (A)) passes the servo power through, and its
maker rates it at 5 A in all. A leg's chain draws more than that at its peaks. Estimated from
the simulation (current about in proportion to torque, STS3250 4.2 A at its 4.9 N·m stall):

| | knee | whole leg (6 x STS3250) |
|---|---|---|
| walking, RMS | about 1 A | about 2.5-3.5 A |
| peaks (a step's push, a fall) | up to 4 A | 8-12 A for tens of ms |

So each leg takes its 12 V and ground from the power board's run down through the waist, and
taps it into the chain's first lead (cut the lead's V wire between the adapter and the first
servo and splice the feed onto the servo side; the ground stays common). The adapter then
carries only the data line and the ground reference. The arms, neck and waist stay on the upper
adapter: their servos are STS3215s and the arms rarely load more than two at a time.

The first lead of each leg chain still carries the whole leg's current through its 5264-type
contacts (about 3 A each). Check the lead's temperature after a few minutes of walking; if it
warms, add a second tap at the knee servo.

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
| pack to fuses, fuse to relay, relay to the terminal strip | 16 AWG silicone | XT60 at the pack |
| the leg feeds, power board through the waist to each leg's first lead | 18 AWG silicone, twisted pair | spliced, heat-shrunk |
| to the upper adapter | 18 AWG | its screw terminal |
| relay coil and e-stop | 22-24 AWG | — |
| computer branch | 16-18 AWG | 5.5 x 2.5 mm plug |
| BMS sensing | the pack's balance lead | JST-XH 4-pin |

## Battery and BMS

- The pack (3S1P, 3.3 Ah, about 37 Wh, 10 A continuous) comes with an XT60 and a JST-XH 4-pin
  balance lead (black, then three red), and an LED charge-indicator board that plugs into the
  balance lead. Where that board sits in the torso is not drawn yet; it needs a spot where its
  LEDs show, or it stays off the robot and goes on the lead only to read the charge.
- Protection: the pack is taken here to have no protection board of its own, which has not been
  checked against a real pack. Look under the shrink wrap or on the maker's page. Without one, a
  3S BMS (15-20 A continuous) goes in the pack's negative lead: the pack's − to the BMS's B-, the
  BMS's P- to the XT60's −. Its over-current trip must sit above the servo peaks (most 20 A
  boards trip at 30-40 A); check the board's figure. With one, the external BMS is optional.
- The BMS senses the cells by tapping its B-, B1, B2 and B+ off the balance lead's wires, not by
  taking its plug, so the plug stays free for the LED board or the charger. Find each wire by its
  voltage from the black one (about 0, 4, 8 and 12 V up the stack) and solder B- first. A
  3S balance extension makes a tidy tap: solder the BMS onto its wires, and its far plug goes to
  the LED board or the charger.
- Charging: a balance charger in Li-ion (or LiPo) balance mode at 4.2 V a cell (12.6 V), never
  LiHV, at about 1.5 A, attended (`docs/safety.md`), through the XT60 and the balance lead. With
  the pack in the torso, either take it out, or run a 3S JST-XH balance extension (20 AWG,
  long enough to reach out of the torso) from the balance lead to the charger beside the XT60.
- The control loop reads the pack voltage from the servos (each reports its supply voltage) and
  sits the robot down below the empty voltage.

## Bench and first power-up

1. On a bench supply at 12 V with a 2 A current limit, no servos: check the relay pulls in, the
   e-stop drops it, and the boost regulator gives 19 V. Then connect the computer.
2. One servo per bus, then the whole bus, raising the supply's limit (10 A at most).
3. On the pack, with the robot hung on its stand: a few minutes of the replayed trajectories,
   then feel the leg leads, the relay and the fuse holders for heat.
