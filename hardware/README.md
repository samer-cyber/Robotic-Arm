# Hardware

Everything you build. The CAD itself lives in Fusion 360 (`Full arm (no PCB)`);
this folder holds what comes out of it, plus the electronics.

| Folder | |
|---|---|
| [`mechanical/stl/`](mechanical/stl) | print files, one folder per gearbox plus the links |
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
| [`links/`](mechanical/stl/links) | the structure | `base`, `turret`, `forearm`, `wrist-pitch`, `wrist-roll`, `tool-mount` |

- **`links/upper-arm.stl` is missing on purpose.** The old file was the
  upper arm from before J2-J3 became 130 mm; it is in
  [`archive/old-prints/`](../archive/old-prints). A fresh one comes with the
  v1 export from the CAD ([docs/release-v1.md](../docs/release-v1.md)).
- J2 and J3 have the near-zero-clearance discs exported on 2 Dec 2026. J1 has
  the set from 7 Nov: if you reprint J1, export its discs again.
- Every gearbox needs bearings, screws and a NEMA 17 besides the printed
  parts. The bill of materials comes with v1.
- The hand is a third-party design and is not included.

Names: lowercase, hyphens, no version numbers in file names. Git keeps the
history, and the release tag says which CAD version a file came from.
