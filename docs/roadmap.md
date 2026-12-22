# Roadmap

Small steps, each one ending in something that works and is worth a short
video. Nothing here needs a new PCB.

## Where it stands (2026-12-22)

- Six axes built: three steppers through printed cycloidal boxes (16 / 21 /
  16) and three hobby servos. The arm ends at the J6 servo horn; the
  third-party hand of the first videos is retired.
- Firmware 1.4: joint-space control over USB serial, per-driver health checks,
  J2/J3 steering by DIR pin and J1 over UART.
- A **digital twin** from the CAD, 6-DOF IK, and click-and-drag control
  (`software/control.py` then `/twin`).
- **Quest 3 teleop works on the real arm**: hand following and the VR twin.
- Weak spots: backlash in the hobby-servo wrist, no true joint angles (open-loop
  steppers, zero = wherever the arm was at power-up), and J1's single bearing.
  The gearbox clearances are settled: [as-built.json](../hardware/mechanical/as-built.json).

## The plan, in order

1. **Release v1**: the print files, parts list and [build guide](build-guide.md)
   are done. Left: clean CAD, a STEP export, photos ([release-v1.md](release-v1.md)).
2. **MuJoCo simulation**: first version done ([simulation/](../simulation)),
   built from `description/` and behind the same protocol as the real arm, so
   the panel, twin and VR page drive either one. Next: real masses, backlash,
   camera poses.
3. **v1.5 upgrade, about 100 EUR**: a magnetic encoder (MT6701 / AS5600) on
   each stepper joint's output for true angles and the same zero every day,
   and Feetech STS3215 bus servos for J4-J6 and the gripper (position
   feedback, far less slop, supported by LeRobot).
4. **Tests that keep it working**: [testing.md](testing.md) lists what exists
   and what to build: pytest, simulation checks, firmware unit tests, CI, a
   bench script.
5. **Learning from demonstrations** (below): record teleop in the LeRobot
   format, train ACT, then fine-tune SmolVLA.

Each step ends in something that runs. Nothing here needs a new PCB.

## Teleoperation with the Quest 3 (works on the arm)

A page in the Quest browser reads hand tracking (WebXR), and the arm's hand
follows your palm; pinch closes the gripper. No app, no Unity, no install:
`python software/control.py`, open the printed link on the headset once and bookmark
it. How to use it is in [software/README.md](../software/README.md#quest-3-teleop).

- Clutch: the arm only follows while you pinch your other hand, so you can
  reposition your hand without dragging the arm along.
- Sampled, not streamed: the newest pose goes out about 20 times a second and
  the rest are dropped; the arm chases the latest target.
- Your eyes close the loop. No camera needed for this step.

Next: follow hand rotation too, once J4-J6 signs are checked
([calibration.md](calibration.md) step 2).

## Later: learning from demonstrations (the VLA path)

Cameras come in here, not before.

1. **Record** teleop sessions: camera frames + joint angles + gripper, in the
   [LeRobot](https://github.com/huggingface/lerobot) dataset format. 50-100
   demos of one simple task (pick up the block, drop it in the cup).
2. **Train ACT** on the laptop. ACT is small enough for an RTX 3050, and it
   learns the arm as it actually behaves, offsets included, as long as the arm
   is repeatable.
3. **Fine-tune SmolVLA** (450 M) on the same data on a 4090 / 5090 (there is
   access to one), an evening's run. Inference fits the laptop. That gives a
   language-conditioned policy: "pick up the red block".

What does **not** fit: OpenVLA (7 B) or pi0 running locally on a 4-6 GB card,
and any VLA used zero-shot on a custom arm without fine-tuning.

## Later, optional

- **LLM on top.** Claude plans ("tidy the desk"), the learned policies do the
  moving. Or, without training, Claude plus an open-vocabulary detector plus
  OAK depth plus IK. This one needs the camera calibration to be good.
- **ROS 2 / MoveIt 2** if you want collision-aware planning. The URDF is ready
  for it.

## Hardware upgrades worth their cost

| Upgrade | Why | Rough cost |
|---|---|---|
| Homing for J1-J3 (hall sensor + magnet, or a microswitch) | Today "zero" is wherever the arm sat at power-up. Every learned policy needs the same zero every day | < 5 EUR |
| AS5600 / MT6701 magnetic encoder on each stepper joint's output | Catches lost steps and gives true joint angles. The joint-node PCB already plans an MT6701 | ~3 EUR each |
| Feetech STS3215 bus servos for J4-J6 + gripper | Position and load feedback, one daisy-chained UART, natively supported by LeRobot. The gripper gets a real angle and a current limit | ~15-20 EUR each |
| Wrist camera (any small USB cam) | Imitation-learning policies work far better with a wrist view plus a scene view | ~15 EUR |
| Two-bearing gearbox on J1 | J2 and J3 already have it; the one-bearing drum is the source of the wobble | a bearing |
| 24 V motor supply | More speed headroom for the steppers (TMC2209 takes up to 28 V) | - |

On the MCU: the ESP32 is not the bottleneck. When you outgrow it, build the
CAN joint node (`hardware/electronics/can-stepper-node`), with one controller
and one encoder per joint, rather than a bigger central chip.
