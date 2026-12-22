# Hardware

Everything you build. The CAD itself lives in Fusion 360 (`Full arm (no PCB)`);
this folder holds what comes out of it, plus the electronics.

| Folder | |
|---|---|
| [`mechanical/stl/`](mechanical/stl) | print files, one folder per gearbox plus the links |
| [`mechanical/as-built.json`](mechanical/as-built.json) | the clearances that fitted, and the printer they fitted on |
| [`mechanical/j1-collar/`](mechanical/j1-collar) | clamp-on second support for J1, generated from one Python file. Not printed yet |
| [`mechanical/gearbox-generator/`](mechanical/gearbox-generator) | Fusion 360 script: a complete cycloidal joint from one dialog (v7) |
| [`mechanical/calculators/`](mechanical/calculators) | sizing spreadsheets: arm torques, gearbox pins and screws |
| [`electronics/wiring/`](electronics/wiring) | as-built wiring schematic (KiCad 9 + PDF); the pin map is in [docs/wiring.md](../docs/wiring.md) |
| [`electronics/can-stepper-node/`](electronics/can-stepper-node) | per-joint CAN driver board (ESP32-C3, TMC2209, MT6701), designed, not built |

`datasheets/` stays on your disk only: vendor PDFs are not redistributed.
[docs/datasheets.md](../docs/datasheets.md) says where to get them.

## Print files

Each gearbox is split between two links: its drum (roller ring and bearing
seats) is printed into the link that turns, and its motor-side carrier into the
link that holds the motor ([docs/gearbox.md](../docs/gearbox.md)). So a
gearbox folder holds only the loose parts.

| Folder | Joint | Parts |
|---|---|---|
| [`gearbox-j1/`](mechanical/stl/gearbox-j1) | J1 base yaw, 16:1, one bearing | `disc-a` (with screw-head pockets), `disc-b`, `eccentric` |
| [`gearbox-j2/`](mechanical/stl/gearbox-j2) | J2 shoulder, 21:1, two bearings | `disc-a`, `disc-b`, `eccentric`, `far-carrier` |
| [`gearbox-j3/`](mechanical/stl/gearbox-j3) | J3 elbow, 16:1, two bearings | `disc-a`, `disc-b`, `eccentric`, `far-carrier` |
| [`links/`](mechanical/stl/links) | the structure | `base`, `turret`, `upper-arm`, `forearm`, `wrist-pitch`, `wrist-roll`, and `tool-mount` (optional plate for the J6 horn) |
| [`j1-collar/`](mechanical/stl/j1-collar) | J1, optional | `collar-left`, `collar-right`, `spacer-6x`, and the STEP file |

- **How to print and assemble them, and the parts to buy:**
  [docs/build-guide.md](../docs/build-guide.md).
- **The discs match [`as-built.json`](mechanical/as-built.json).** Check it, or
  make a set for your printer, with
  [`gearbox-generator/discs.py`](mechanical/gearbox-generator/discs.py). No
  Fusion needed.
- The links match `Full arm (no PCB)` v29 in Fusion, compared by volume on
  22 December 2026.
- No gripper is included. The arm ends at the J6 servo horn.

Names: lowercase, hyphens, no version numbers in file names. Git keeps the
history, and the release tag says which CAD version a file came from.
