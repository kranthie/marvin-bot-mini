# Bill of materials

The purchase workbook [bom.xlsx](bom.xlsx) lists quantities, prices and sources.
[Open the parts checklist](https://kranthie.github.io/marvin-bot-mini/build/checklist/)
to track orders, deliveries and printed parts in this browser. Its backups also work with
the [local checklist](#track-your-build).

> [!WARNING]
> **Hold the standard frame print run and powered assembly.** The
> [assembly audit](../docs/build-readiness.md#servo-insertion) found that 21 servo
> cases cannot enter their standard mounts. Measure the servos before trying the
> separate [unpowered knee fit kit](../docs/fit-kit.md).

## Workbook sheets

If you prefer tracking purchases in a spreadsheet, save a personal copy of the workbook.

- **Summary**: totals per group, each split into owned, ordered and still to buy. All are
  formulas, so they follow your edits.
- **One sheet per group** (Servos, Compute & sensors, Power, Structure & materials). Each item
  has one line: an id, the item, the servo model where it is one, a **Status** dropdown (owned or
  ordered; empty means to buy), the quantity the robot uses, spares, unit price, a line total
  (formula, quantity plus spares), where the price came from, a source link and notes. Every
  status ships empty: mark what you own or have ordered in your copy. Owned lines keep their
  price, so the total stays the full cost to replicate.
- **Sourcing**: where each priced item was seen, with links, prices, the date checked and
  whether the price was confirmed on the seller's page.
- **Made parts (CAD)** in `bom.xlsx` records the original Mini for comparison. Use the
  generated workbook below for the current print list.

## Export the standard design for review

Run `python -m cad.build` and `python -m cad.export` from the repository root with the CAD
dependencies installed. The export keeps the purchase workbook intact and writes
`outputs/reframe/reframe.xlsx` with the current **Made parts (CAD)** sheet. Each export
replaces this generated workbook. Keep progress in the local checklist.

The 60 STL designs are in `outputs/reframe/stl/`. The parts list calls for four copies of the finger pad.
The four optional two-colour 3MFs in `outputs/reframe/two-colour/` replace the matching
STLs. See the [printing guide](../docs/assembly.md#printing) for materials and quantities.

The centre pelvis cover and both hip pods have been removed. The export moves older copies
of those three designs into `outputs/reframe/retired/`. The [print comparison](../description/print_changes.csv)
marks them with quantity zero. The load-bearing pelvis and hip brackets remain in the build.

## Track your build

The website saves progress in your browser. Use **Back up** to download a JSON file
before clearing site data or moving to another device. Use **Restore** to load it.
The website and the local checklist exchange backups manually. Neither changes the workbook.

### Save progress in a checkout

From the repository root, with the project's Python environment active, run
`python tools/bom/checklist.py` and open the loopback address it prints. Leave the process
running while you use the checklist. It reads purchases from the workbook and applies
the print comparison on each page load. The checklist retains earlier print records in
the local JSON file and hides retired covers. Purchase progress carries over between designs.

Mark bought and printed items **Ordered** or **In hand**, and use notes for partial quantities.
Progress saves automatically in `bom/checklist.local.json` for this checkout. The HTML and BOM
are shared project files. Git ignores local progress and exported checklist backups.
To move progress between checkouts, use **Back up progress** and **Restore backup**.
The tracker can also restore a JSON backup from the earlier browser-only checklist.

## Editing

`tools/bom/book.py` (Marvin Bot's tool, without its Lite column) keeps the workbook consistent.
Either edit the workbook by hand and then tidy it:

```bash
python tools/bom/book.py            # re-sort, re-format, rebuild formulas, dropdowns and Summary
```

Or edit it from the command line, which tidies it as well:

```bash
python tools/bom/book.py set sts3250 unit_usd=45 "price_basis=dealer 2026-12-01"
python tools/bom/book.py add usb-hub group=compute "item=USB 3 hub" qty=1 unit_usd=15
python tools/bom/book.py source imu "vendor=Some dealer" url=https://example.com unit_usd=29.50
python tools/bom/book.py set camera status=ordered
python tools/bom/book.py remove usb-hub
```

`python tools/bom/book.py --check` (CI) fails if a line is invalid or the workbook isn't tidy.
`python tools/bom/summary.py` prints the totals, and `tools/check_description.py` checks that
the servo lines list as many of each model as `description/robot.yaml` uses.

## Cost

At listed prices of 2026-11-10 (the servos) to 2026-11-28 (the rest, many of them estimates) the
robot comes to about **$1,786** (`tools/bom/summary.py`): servos $901, compute and sensors $425
(the Jetson Orin Nano Super developer kit is $249 of it, its SSD about $100), power $286 (two packs
with their BMS boards, the charger, the boost regulator, the fuses, e-stop, relay, the power
board's parts and wiring), structure and materials $173 (two spools of white PETG and a little black, nylon-carbon and TPU,
the screws the frame takes, cable ties and hook-and-loop ties, foam tape, the two steel eye bolts on the back and threadlocker for the horn screws and the eye bolts: no bearings, the servos carry both sides of a joint on their own
horns). Both servo models are priced at WowRobo's shop, which sells them for SO-101 arms:
STS3215-C018s at $13.99 in tens and $14.99 in fives, STS3250-C002s (the C001 without its bracket,
which the printed frame does not use) at $43. Elsewhere STS3250s cost about $46 from a supplier
listing and $74-97 at retail. The order has one spare STS3250 (also the bench unit) and two spare
STS3215s beside the 13 the arms, wrists, pincers, waist and neck use. Not included: a desktop RTX GPU for
training, the 3D printer, shipping, import duties, tariffs and taxes.
