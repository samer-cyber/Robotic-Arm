# Testing

What "it works" means for each part of the arm, and how to check it. Tests
live next to what they test; this page is the index. Three kinds:

- **Automatic**: runs on any PC, no arm. Run before every commit; later in CI.
- **Bench**: needs the arm plugged in. Run after flashing firmware or
  reassembling a joint.
- **Measurements**: numbers that track the hardware over time (backlash,
  repeatability). Write the result in the log at the bottom.

## Automatic

| Check | Command | Proves |
|---|---|---|
| Gearbox maths | `python hardware/mechanical/gearbox-generator/CycloidalJoint/cyclo_core.py` | five configurations plan as expected, and both discs clear every roller for 11-25 rollers (exits 1 if one interferes) |
| Print files | `python hardware/mechanical/gearbox-generator/discs.py --check` | every disc STL was cut with the clearances in `as-built.json` |
| Kinematics | `cd software && python -m armlink.kinematics` | FK/IK self-test against `description/arm.json` |
| Teleop maths | `cd software && python -m armlink.teleop` | hand/VR targets turn into safe joint targets: reach, joint ranges, speed caps |
| Panel without hardware | `python software/control.py --simulate` | the panel, twin and Quest pages serve and drive the simulated controller |
| Simulation model | `simulation/.venv/Scripts/python simulation/check.py` | the MuJoCo tool point matches `armlink` FK for 300 random poses, and the arm holds the Ready pose under gravity |
| Simulation end to end | `simulation/.venv/Scripts/python simulation/demo_pick.py --headless` | `armlink` commands go through the firmware protocol into MuJoCo and pick up a cube |
| Firmware builds | `cd firmware && pio run` | it compiles |
| Wiring schematic | `kicad-cli sch erc hardware/electronics/wiring/arm-wiring.kicad_sch` | no electrical rule errors |

## Bench (arm connected, motors powered)

Through the panel's console or any serial monitor at 115200 baud:

| Check | Command | Pass |
|---|---|---|
| Drivers alive | `driver` | all three drivers answer; `lost` 0, `verify_fails` about 0 |
| Direction lines | `diag dirpin` | J2 (GPIO 22) and J3 (GPIO 27) toggle; J1 steers over UART |
| Steps reach the motor | `diag units <J>` then `diag joint <J>` | commanded and measured movement agree |
| Skipped steps | `diag skip <J> 20 20 0.6` with a tape mark on the joint | the mark is back on the line after the cycles |
| Signs and zero | [calibration.md](calibration.md) step 2 | the twin and the real joint turn the same way for +10° |

After a teleop session: `python software/tools/teleop_report.py --timeline`
reads the newest recording in `software/logs/`.

## Measurements

### Backlash, per joint

Backlash is the free play when the load reverses. Measure it with the motor
enabled, so the motor's holding torque is in the loop: then you measure the
gearbox, not the stepper's detents.

- **Now, without encoders:** tape a laser pointer to the link, with a wall
  about 2 m away. Push the link gently one way and mark the spot, then the
  other way and mark again. Angle in degrees = spot travel / distance x 57.3,
  so 1 mm at 2 m is 0.03°. A dial indicator on the link at a known radius
  works the same way. Push lightly first, then firmly: light pushes give the
  free play, firm pushes add the compliance (the arm bending).
- **With output encoders (v1.5):** step the motor slowly one way until the
  output encoder moves, then reverse. The motor turns some steps before the
  output encoder moves again, and those steps divided by the ratio are the
  lost motion. This can become a firmware command (`diag backlash <J>`) that
  measures every joint the same way each time.

### Repeatability

Send the same pose 20 times from different starting poses and mark where the
fingertip lands (pen on paper, or a camera on an AprilTag). The spread is the
accuracy floor for everything that learns from this arm.

### Gearbox fit, before a full print

Print a slice first: the bearing seat ring and one disc at the tolerance you
plan to use. The generator's `cj_tol_*` parameters change without re-running
it. Note what fit, so the next gearbox starts from known numbers.

## To build, in order

1. `software/tests/` with pytest: the protocol against the simulated
   controller, an FK/IK round trip, the teleop limits. Fast, no hardware.
2. Simulation: done as scripts (`simulation/check.py`, `demo_pick.py
   --headless`); they move into the test runner with step 1.
3. `firmware/test/`: PlatformIO native tests for the logic that needs no chip
   (command parsing, angle/step conversion, ratios).
4. CI on GitHub: the automatic checks above on every push.
5. A bench script, `software/tools/bench_check.py`: driver health, each joint
   +-10° and back, and the encoder comparison once fitted, saved as a dated
   report in `software/logs/`.

## Log

| Date | Test | Joint | Result | Notes |
|---|---|---|---|---|
| | | | | |
