# Simulation (MuJoCo)

The arm in [MuJoCo](https://mujoco.org), built from the same robot model as
the twin and the IK ([`description/`](../description)), on a table with three
cubes and three cameras. It runs behind the same firmware protocol as the real
arm, so the control panel, the twin, the Quest pages and any program written
against `armlink` drive it unchanged.

![the simulated arm in the Ready pose](../docs/img/sim-ready.png)

## Set up once

MuJoCo lives in its own environment here (`simulation/.venv`, not committed):

```powershell
py -3.14 -m venv simulation\.venv
simulation\.venv\Scripts\python -m pip install mujoco numpy pyserial
```

## Run

```powershell
# rebuild arm.xml after any change in description/
simulation\.venv\Scripts\python simulation\build_mjcf.py

# checks: tool point vs the IK, holding under gravity (exit 1 on failure);
# --render also writes camera images to simulation/outputs/
simulation\.venv\Scripts\python simulation\check.py --render

# play with it: sliders per joint in the viewer's Control panel
simulation\.venv\Scripts\python simulation\view.py

# a program picks up the green cube through armlink
simulation\.venv\Scripts\python simulation\demo_pick.py

# the control panel, twin and Quest pages, driving the simulation
simulation\.venv\Scripts\python software\control.py --simulate mujoco
```

`--simulate mujoco-headless` does the same without the viewer window, and
plain `--simulate` is still the old kinematic simulator that needs no MuJoCo.

## How close to the real arm

| | Status |
|---|---|
| Geometry, joint axes, limits, tool point | **exact**: read from `description/arm.json` and the CAD meshes. The tool point agrees with `armlink`'s FK to 0.0000 mm |
| Gear ratios, motion ramps, protocol | **exact**: the firmware's own ramps (`armlink/fake.py`) are the commands |
| Masses | estimates per link in `arm.json`; weigh the printed links to fix them |
| Inertias | computed from the meshes with those masses |
| Steppers (J1-J3) | stiff position servos with a torque limit from the 17HS4401S data at 1.2 A, 70 % gearbox efficiency (a guess), rotor inertia reflected through the ratio |
| Servos (J4-J6) | soft position servos, 1 N.m: they sag about 0.7° holding the wrist, roughly like the real ones |
| Backlash, printed-part flex, skipped steps | **not modelled** yet |
| Hand | **placeholder** parallel gripper at the tool point: the real tendon hand is not in the CAD |
| Cameras | `scene`, `overhead` and `wrist` are placed by eye, not where the real cameras are |
| Motors off | the simulated arm holds still; a real unpowered arm can sag |

Like the real arm today, the controller reports where its step counters are,
not where the joint really is. The viewer shows the real pose, and
`MujocoSerial.physical_angles()` gives it in code: that is what output encoders
would read.

## Making it closer, in order

1. Weigh each printed link and update `mass_kg` in `arm.json`, then rebuild
   the description and this model.
2. Measure backlash per joint ([docs/testing.md](../docs/testing.md)) and add
   it as a dead band between the command and the actuator.
3. With output encoders (v1.5): record real step responses and fit stiffness,
   damping and friction per joint.
4. Calibrate the real cameras (a ChArUco board for the lens, AprilTags for the
   pose) and put them at the same poses here.
5. Model the real hand from measurements, as its own joints coupled by one
   tendon actuator.

## Files

| | |
|---|---|
| `build_mjcf.py` | `description/` -> `arm.xml`. The guessed constants (torques, stiffness, gripper) are at its top |
| `arm.xml` | the generated model. Do not edit; rebuild |
| `check.py` | tool point vs `armlink` FK, holding under gravity, camera renders |
| `view.py` | MuJoCo's interactive viewer, starting in the Ready pose |
| `mujoco_serial.py` | the simulated controller: firmware protocol in front, MuJoCo physics behind |
| `demo_pick.py` | pick and lift a cube through `armlink`; `--headless` makes it a test |
