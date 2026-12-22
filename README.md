# Six-Axis Robot Arm

A six-axis arm built from scratch around 3D-printed cycloidal gearboxes. This
repo has everything: the gearbox generator for Fusion 360, print files,
ESP32 firmware, a browser control panel with a 3D digital twin and 6-DOF IK,
a MuJoCo simulation, the wiring schematic, and the September vision experiments.

**Building one? Start with the [build guide](docs/build-guide.md).** It has the
parts list, the clearances that really fitted, and what to check when something
does not line up.

![the digital twin: grey is the real arm, blue is the IK preview](docs/img/twin.jpg)

| [![reaching for the blue box](media/vision-reach.jpg)](media/2026-09-02-vision-reach-blue-box.mp4) | [![gearbox test](media/gearbox-test.jpg)](media/2026-09-02-gearbox-test.mp4) |
|---|---|
| Overhead camera + 3-DOF IK reaching for a box (Sept 2026) | Testing an inverted cycloidal gearbox |

More video and the story behind it: [samerhaddadin.me/work/robotic-arm](https://samerhaddadin.me/work/robotic-arm).

## The arm

| | |
|---|---|
| Axes | J1 base yaw, J2 shoulder, J3 elbow, J4 wrist pitch, J5 wrist roll, J6 wrist pitch. Ends at the J6 servo horn, ready for your gripper |
| J1-J3 | NEMA 17 (17HS4401S) + TMC2209 over UART, through printed **inverted cycloidal** boxes: **16:1, 21:1, 16:1** |
| J4-J6 | MG996R / MG995, 270° hobby servos |
| Printed on | Bambu Lab A1 Mini, PLA |
| Links | J2→J3 130 mm, J3→J4 140 mm |
| Controller | ESP32-WROOM-32, USB serial to a PC |
| Camera | Luxonis OAK-D SR, overhead (used by the vision pipeline) |

The gearbox housings are part of the links. Each joint's motor and pin carrier
sit in one link, and its roller drum is printed into the next. Because the
drum is the part that turns, the ratio is the **roller count**, and the drum
turns the same way as the motor. See [docs/gearbox.md](docs/gearbox.md).

## Status

- **Works:** all six joints, firmware 1.4 over USB serial, the browser panel
  and 3D twin with 6-DOF IK, and Quest 3 teleop on the real arm (hand
  following and the VR twin, see [software/](software/README.md#quest-3-teleop)).
- **Also works:** the [simulation](simulation) in MuJoCo, behind the same
  protocol as the real arm.
- **Weak spots:** hobby-servo wrist (backlash), no output encoders, and a base
  joint on a single bearing that can rock. An untested
  [clamp-on fix](docs/build-guide.md#5-optional-the-j1-collar) is included.
- **Left for v1:** a cleaned-up CAD file and a STEP export
  ([docs/release-v1.md](docs/release-v1.md)).

## Quick start

```bash
# firmware (PlatformIO)
cd firmware && pio run -t upload

# panel + twin, with or without the arm plugged in
pip install pyserial numpy
python software/control.py          # or: --simulate
# open the printed URL, then "3D twin"
```

Print files and the gearbox generator: [hardware/](hardware).
The wiring: [docs/wiring.md](docs/wiring.md).
Printing and assembly: [docs/build-guide.md](docs/build-guide.md).

## Repository map

| Folder | |
|---|---|
| [`hardware/`](hardware) | everything you build: print files per gearbox and link, the gearbox generator, sizing sheets, wiring, the joint-node PCB |
| [`firmware/`](firmware) | `arm-fw`: the ESP32 joint controller (PlatformIO) |
| [`software/`](software) | runs on the PC: `armlink` driver, kinematics, simulated controller, control panel, 3D twin, Quest 3 teleop |
| [`description/`](description) | the robot model everything shares: `arm.json`, link meshes from the CAD, generated URDF |
| [`simulation/`](simulation) | the arm in MuJoCo, driven through the same protocol as the real one |
| [`docs/`](docs) | build, wiring, calibration, testing, roadmap, release checklist |
| [`media/`](media) | photos and short clips (raw footage stays local in `media/raw/`) |
| [`archive/`](archive) | superseded work: the first test rig, old prints, the September ROS 2 pipeline |

Tests live next to what they test; [docs/testing.md](docs/testing.md) lists them.

## License

- Software (`firmware/`, `software/`, `description/tools/`, the generator
  scripts, code in `archive/`): [MIT](LICENSE)
- Hardware (CAD, STL, KiCad, `description/` meshes):
  [CERN-OHL-P-2.0](LICENSE-HARDWARE)

The hand in the older videos is a third-party design whose designer is unknown,
so its files are not here. Any gripper that bolts to an MG995 servo horn works.

Built by [Samer Haddadin](https://samerhaddadin.me).
