# Build guide

How to print, assemble and check the arm, with the numbers it was really built
with. Lengths are in mm and angles in degrees. `z` heights are above the
underside of the base with the arm straight up, as in
[`description/arm.json`](../description/arm.json).

If you built from this repo **before 22 December 2026**, read
[what changed](#what-changed-on-22-december-2026) first: four print files were wrong.

## 1. Parts to buy

| Part | Qty | Where |
|---|---|---|
| NEMA 17 stepper, 17HS4401S (40 mm body, 5 mm D-shaft) | 3 | J1, J2, J3 |
| TMC2209 driver module | 3 | one per stepper |
| ESP32-WROOM-32 dev board | 1 | controller |
| MG996R servo, 270° | 1 | J4 |
| MG995 servo, 270° | 2 | J5, J6 |
| 6808 bearing, 40 x 52 x 7 | 5 | one in J1, two each in J2 and J3 |
| 608 bearing, 8 x 22 x 7 | 6 | two per gearbox, on the eccentric |
| M4 x 30 socket cap screw, partly threaded | 18 | six per gearbox. The discs run on the smooth shank |
| M4 x 30 socket cap screw + nut | 12 | four per servo |
| M3 x 16 socket cap screw | 4 | J1 motor (13 mm of plastic under the head) |
| M3 x 6 socket cap screw | 8 | J2 and J3 motors (3 mm of plastic under the head) |
| 100 µF electrolytic | 3 | one per driver, across the motor supply |
| 1000 µF electrolytic | 1 | servo supply |
| 1 kΩ and 10 kΩ resistors | 1 each | driver UART, driver enable |
| 12-24 V supply, and 6 V supply of at least 5 A | 1 each | motors, servos |

For the [J1 collar](#5-optional-the-j1-collar), add three 608 bearings, three
M8 x 20 socket cap screws with nuts, and five M3 x 16 screws with nuts.

Screw lengths are worked out from the CAD. Nothing here includes a gripper: the arm
ends at the J6 servo horn ([section 4](#4-wrist)).

## 2. Print

Printed on a **Bambu Lab A1 Mini in PLA**. A few parts were PETG at first and
were reprinted in PLA later.

| File | Qty | On a 180 mm bed (suggested: the way that needs least support) |
|---|---|---|
| [`links/base`](../hardware/mechanical/stl/links) | 1 | plate down |
| `links/turret` | 1 | upside down, gearbox drum opening upwards, supports under the round motor housing |
| `links/upper-arm` | 1 | flat, drum axis up, **turned 45°** (195 long, needs 157) |
| `links/forearm` | 1 | on its side, motor axis up, **turned 45°** (197 long, needs 159) |
| `links/wrist-pitch`, `links/wrist-roll` | 1 each | upside down compared to how the file opens |
| `gearbox-j1`, `gearbox-j2`, `gearbox-j3` | every file once | discs flat, eccentrics standing |

The slicer settings and orientations of the original were not written down. A
sensible start: 0.2 mm layers, 4
walls, 20 % infill for the links; 0.12-0.16 mm layers and solid for discs,
eccentrics and far carriers.

### The fits, and how to find yours

These are what fitted on that printer. They are in
[`hardware/mechanical/as-built.json`](../hardware/mechanical/as-built.json).

| Fit | Value | Between |
|---|---|---|
| Disc bore | +0.10 | disc and the 608's outside |
| Journal | 0.05 | eccentric and the 608's bore |
| Big seat | +0.06 | drum and the 6808's outside |
| Motor bore | +0.27 | eccentric and the motor shaft |
| Output holes | 0.00 | on top of the screw plus twice the eccentricity |
| **Profile clearance** | **J1 -0.08, J2 -0.07, J3 0.00** | disc and rollers |

The profile clearance decides backlash, and it is the number that changes most
from printer to printer. Negative means the disc is drawn slightly larger than
the ideal shape to make up for what the printer takes off.

**Print one disc and try it before printing a set.** It should drop into the
drum by hand and roll round with no click and no free play. Then:

```bash
# tighter: lower the number. Looser: raise it. 0.03 is a real step.
python hardware/mechanical/gearbox-generator/discs.py J3 --clearance 0.05 --out trial/
```

When it fits, put your numbers in `as-built.json` and run `discs.py` with no
arguments. `discs.py --check` confirms that the files on disk match.

## 3. Gearboxes

All three are inverted cycloids: the motor and the screws stay still and the
**drum** turns ([gearbox.md](gearbox.md)). Two rules for all of them:

- **The discs must stay free.** The six screws hold the carriers, never the
  discs. If the gearbox gets stiff as you tighten, a disc is being clamped.
- **Disc A and disc B are different parts.** Their teeth are half a tooth
  apart. The eccentric pushes them in opposite directions.

First chase the six M4 holes in each motor plate with a tap or a spare screw.

### J1, base (one bearing)

From the motor up: motor, 6808, disc B, disc A, turret.

1. Motor into the base from below, shaft up. Four M3 x 16 from above, sunk in
   their pockets.
2. Press a 6808 onto the 40 mm journal on top of the base.
3. Slide two 608s onto the eccentric so that they touch: one on the short lobe,
   one on the long lobe. Then push the eccentric onto the shaft, flat on flat,
   **long lobe towards the motor**.
4. Disc B onto the lower 608, disc A onto the upper one, pockets facing up.
5. Six M4 x 30 down through both discs into the base. The heads sit **in** disc
   A's pockets and disc A runs around them. Stop as soon as they touch, then
   back off a quarter turn.
6. Lower the turret over it, turning it gently until the rollers find the
   teeth, and press it onto the bearing. This closes the box, so turn the motor
   by hand first and check that both discs move freely.

### J2, shoulder, and J3, elbow (two bearings)

The motor plate of J2 is in the turret and that of J3 in the forearm. Both
drums are in the upper arm, and everything goes in from its open side.

1. Motor into the turret (or forearm), four M3 x 6 from the gearbox side.
2. Press a 6808 onto the motor plate's journal.
3. Push the upper arm's drum onto that bearing. J2's drum has **21** rollers,
   J3's has **16**.
4. Eccentric with its two 608s onto the shaft, then disc B, then disc A. J3's
   eccentric has a long lobe that goes towards the motor; J2's lobes are equal.
5. Press the second 6808 into the open end of the drum, and the far carrier
   into the bearing.
6. Six M4 x 30 through the far carrier and both discs into the motor plate.
   Tighten evenly, in a star, until the carrier sits on the bearing.

Check each one before going on: turn the drum by hand with the motor
unplugged. It should be even all the way round, without a tight spot.

## 4. Wrist

Hobby servos do not turn about their middle: the splined shaft sits **10 mm
off the centre of the body**. That sets where each part goes.

| Joint | Servo sits in | Splined end points | Turns about |
|---|---|---|---|
| J4 pitch | forearm | towards the hand | z = 388.65 (140 past the elbow) |
| J5 roll | wrist-pitch | towards -x | x = -10, y = 54.5 |
| J6 pitch | wrist-roll | towards the hand | z = 498.65, y = 54.5 |

1. **Centre each servo first.** Power it, run `python software/servo_test.py`
   and type `center`, so it can turn 120° both ways.
2. Bolt it in with four M4 x 30 and nuts.
3. Press the horn into the pocket of the next part, fix it with the horn's own
   small screws, then push it onto the spline with both parts in line, and fit
   the centre screw.

The arm ends at the J6 horn: any gripper that bolts to an MG995 horn works.
`links/tool-mount.stl` is an optional plate for that horn with four M3 holes.
Then put your gripper's tip into `tcp` in
[`arm.json`](../description/arm.json), because the inverse kinematics aims it.

## 5. Optional: the J1 collar

J1 hangs on one 7 mm wide bearing. With 0.06 of clearance in its seat the arm
can tip by about ±0.25°, which is about ±2 mm at half a metre of reach. J2 and
J3 have two bearings and do not do this.

![the J1 collar, apart and fitted](img/j1-collar.png)

The collar gives J1 a second support without reprinting anything or taking the
arm apart. It clamps around the turret and runs three 608 bearings on the base
tower, 35 mm below the main bearing.

> **Designed on 22 December 2026 and not printed yet.** In the CAD it clears
> the base, the turret and the upper arm at every J2 angle. If you try it,
> please open an issue and say how it went.

1. Print [`stl/j1-collar`](../hardware/mechanical/stl/j1-collar) with the
   flanges down: both halves, and the spacer six times.
2. Close the halves around the turret with the high opening on the upper-arm
   side, and tighten the five M3 x 16. It must grip the turret and not touch the
   tower.
3. Under each slot: M8 x 20 from above, spacer, 608, spacer, nut. Leave it loose.
4. Push each bearing against the tower and tighten it. All three should turn
   when you turn J1, and the arm should no longer rock.
5. If the collar creeps round, drill 2.5 mm through its four small holes into
   the solid part of the turret and add M3 x 8 screws.

The lasting fix is a two-bearing J1, like J2 and J3. That needs a new turret.

## 6. Wire it and wake it up

1. Wire it as in [wiring.md](wiring.md), with one common ground.
2. Flash the firmware: `cd firmware && pio run -t upload`.
3. Before anything turns: `driver` in the console. All three must answer.
4. Follow [calibration.md](calibration.md), steps 1 and 2: gear ratios
   16 / 21 / 16, then the direction of every joint against the 3D twin.

## If something does not line up

| What you see | Why | Fix |
|---|---|---|
| J1 turns but clicks or has play, J2 is fine | old J1 `disc-b` was 0.10 smaller than `disc-a` | print the current `disc-b` |
| J3 is stiff or will not go together | old J3 discs were drawn 0.10 oversize | print the current pair, or tune the clearance |
| J2 has a tight spot every turn | a `disc-b` from before December cuts into the ring | print the current `disc-b` |
| The J4 horn does not fit its pocket | the old pocket was 37.0 across; it is 38.9 now | print the current `wrist-pitch` |
| The tool is 10 mm higher than the model says | the CAD drew the wrist on the middle of the J4 servo | update `description/` |
| The elbow is 70 mm too far out | that is the old 200 mm upper arm | print the current `upper-arm` |
| Joints stop 5-6 % short | the gear ratio is the roller count: 16 / 21 / 16 | [calibration.md](calibration.md) step 1 |
| The whole arm rocks on the base | one bearing in J1 | the [collar](#5-optional-the-j1-collar) |

## What changed on 22 December 2026

- `gearbox-j1/disc-b`: profile clearance was +0.02, now -0.08 like `disc-a`.
- `gearbox-j3/disc-a` and `disc-b`: clearance was -0.10, now 0.00.
- `links/wrist-pitch`: larger horn pocket, as in the current CAD.
- `links/upper-arm`: added. It was missing.
- The robot model now has J4 on the servo's shaft, 10 mm higher than before, so
  the elbow-to-wrist distance is **140**, not 130.
