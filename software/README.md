# Host software

Talks to `arm-fw` over USB serial. Layers, deliberately separate:

```
armlink/link.py        transport + protocol framing   <- the only code that knows the wire
armlink/arm.py         Arm API in floats and names    <- what ROS 2 / teleop / policies wrap
armlink/kinematics.py  FK + IK from description/arm.json (numpy)
armlink/teleop.py      hand pose -> joint targets, for the Quest page
armlink/fake.py        simulated controller           <- develop with no hardware
control.py             browser control panel + 3D twin + Quest endpoint
web/twin.html          the twin page (three.js)
web/quest.html         Quest 3 hand-tracking teleop (WebXR)
web/vr.html            Quest 3: the arm as a 3D twin in VR, drag its tip
```

## Run it

```bash
pip install pyserial numpy
python control.py                 # auto-detect port
python control.py --port COM3
python control.py --simulate      # no hardware needed
# MuJoCo physics + viewer instead (simulation/README.md sets it up):
../simulation/.venv/Scripts/python control.py --simulate mujoco
python control.py --list          # show serial ports
```

Close any serial monitor first: one program per COM port. Space bar is E-STOP
on both pages.

**Panel** (`/`): sliders and jog buttons per joint, feed, enable / stop /
E-STOP, gripper buttons, named poses (`poses.json`), and a raw command console.

**Twin** (`/twin`): the arm drawn from the CAD, mirroring the real joint
angles. Drag the gizmo and a translucent **ghost** solves IK to follow it
(position only, or position + orientation with `R`). Nothing moves until you
press **Go**, or tick *follow on release*. A red target means it is out of reach. The twin
needs internet once, to load three.js from a CDN.

## Quest 3 teleop

The arm's hand follows your hand. It runs in the Quest browser: no Unity, no
app, nothing to install on the headset. The page uses WebXR hand tracking,
works out where your palm is and how it is turned, and sends that to this
panel about 20 times a second, over one kept-open connection; the panel turns
it into joint targets (`armlink/teleop.py`) and sends `follow` (firmware 1.3.1;
older firmware gets `goto`, which crawls after streamed targets). Targets never
run further ahead than the motors can follow, so when your hand stops the arm
stops a moment later. Passthrough stays on, so you watch the
real arm while you drive it.

- **Hold a pinch on your other hand**: the arm follows your palm. This is a
  clutch: let go and the arm stops where it is, move your hand somewhere
  comfortable, pinch again and carry on.
- **Pinch on the arm hand** closes the gripper; releasing it opens it.
- It is relative, so there is nothing to calibrate between headset and arm.
  "Forward" is the way you face when you pinch. *Where you stand* on the page
  asks something you can see: with J1 at 0, which way does the arm lean when
  you jog J2 + on the panel - away from you, towards you, to your right or
  left? That answer stays right even while the joint signs in arm.json are
  unchecked (`lean_heading` in `armlink/teleop.py` says why).
- Position only: the wrist holds still and J1-J3 move the tool. *Follow hand
  rotation* is ignored until J4-J6 are marked `"checked": true` in
  `description/arm.json` ([calibration step 2](../docs/calibration.md)): with
  guessed wrist zeros and directions the 22 cm wrist puts the gripper 10 cm or
  more from where the maths thinks it is.
- Press **Ready pose** first (on the page or the panel): elbow bent 90, tool
  about 30 cm out and 33 cm up, with room every way. It will not start from a
  straight arm (J3 within 15 degrees of 0): straight up cannot go higher, and
  everything else has to bend it first. Nor while the arm is still moving:
  pinch once it has stopped.
- The arm is small: from the ready pose, roughly 15 cm up, 15 down, 12 out and
  8 back. A hand that goes further moves the target to the nearest point the
  arm can reach and the status says *edge of reach* (amber). It also stays on
  its side of the base (about +-70 degrees of J1 per pinch; pinch again to go
  further) and keeps the elbow bent the way it started.
- Before trusting it on the real arm, check every joint's direction against
  the twin ([calibration step 2](../docs/calibration.md)). If a sign in
  `description/arm.json` is wrong, the maths is right and the arm still goes
  somewhere else.

**VR twin** (`/vr`, linked from the Quest page): instead of copying your hand,
a full-size 3D copy of the arm stands in front of you in passthrough, posed
from the real joint angles. Pinch the blue ball on its tip and drag it; the
real arm follows (`Teleop.track_to`). Pinch the ring at its base to move the
twin and twist your wrist to turn it - for example to stand it exactly on the
real arm, where any difference between the two is the arm's position being
wrong (the counters drifted, or the zero was taught off). A drag moves the arm
by how far the ball moved since you grabbed it, so a ball drawn slightly off
the tip can never make the arm jump. The target is a point in the arm's own
frame, so there is no hand mapping, heading or scale to get wrong, and you can
see exactly where its reach ends (an amber dot marks the nearest point it can
reach). Same Ready pose, reach, joint-range and speed rules as the hand mode.
All six joints: turn your hand while pinching the ball and the tool turns by
the same amount (J4-J6, with J1-J3 keeping the tip where the ball is). The
wrist is pitch (J4) - roll (J5) - pitch (J6), so tilting and rolling the tool
are cheap, but yawing it about the vertical with the tip held still makes the
whole arm swing round; expect big J4/J6 moves for a small hand yaw near the
Ready pose (J5 = 0 lines J4 and J6 up). J4-J6 signs are still unchecked in
`arm.json`: if the real wrist turns the opposite way to the twin, that joint's
sign is wrong. Recordings get `"kind": "twin"` lines.

WebXR only runs on https or on localhost, so there are two ways in.

**Over Wi-Fi** (the default, nothing to add):

```bash
python control.py
```

It prints a link like `https://192.168.1.20:8443/?k=...`. Open it in the Quest
browser **once** and bookmark it: the link is the same every run. The `k` is a
key kept in `software/.cert/quest-key.txt` (from the network nothing can move the
arm without it; delete the file to change it), and the page remembers it, so
`https://192.168.1.20:8443` alone works after the first visit. The browser
warns about the certificate once, because it is self-signed: *Advanced* ->
*Proceed*. Windows may ask to let Python through the firewall: allow private
networks. The link only changes if the PC's address on the Wi-Fi changes; a
reserved address on the router stops that. If the Quest is plugged in by USB
with developer mode on and `adb` on PATH, the panel opens the page on it by
itself. `--no-quest` turns the Wi-Fi page off. The certificate lives in
`software/.cert/` and is not committed.

**Over USB** (needs developer mode on the Quest and `adb`):

```bash
adb reverse tcp:8080 tcp:8080
```

then open `http://localhost:8080/quest` in the Quest browser.

Then **Start**, enable the motors on the laptop's panel, and pinch. The panel
shows a *quest* pill with what the teleop is doing. Try it first with
`--simulate` and watch the twin.

Safety, built in: nothing moves without the clutch held; a lost hand or a
dropped connection stops following; no joint target moves more than 6 degrees
per sample; the tool point is never aimed below 40 mm; the upper arm never tips past
horizontal and J1 within +-150. The page sends its settings with every
sample, so a restarted panel never runs on its own defaults. The firmware's own
speed limits and E-STOP still apply (space bar on the panel).
`python -m armlink.teleop` runs the teleop self-test.

**Recordings.** Every run writes what the Quest sent, what the teleop made of
it, what the arm was told and where its step counters were, to
`software/logs/teleop-<date>-<time>.jsonl` (`--no-record` turns it off), and the
console prints one line a second while the Quest is sending. To read one:

```bash
python tools/teleop_report.py --timeline
```

It says per clutch hold how far the hand moved, how far the tool was told to
move, whether those match, how often the hand went past the reach, whether a
joint was rocking back and forth (+a, -a, +a: a tracker that cannot settle,
never a hand), how far the counters lagged, every stretch where the hand held
still and how far the arm kept going meanwhile, and a once-a-second timeline
of the raw coordinates. It cannot see whether the real arm went where
its counters say: skipped steps and wrong signs only show up against the twin.

## Use it as a library

```python
from armlink import connect
from armlink.kinematics import ArmModel

arm = connect()                     # or connect(simulate=True)
model = ArmModel()                  # reads ../description/arm.json

arm.enable(True)
sol = model.ik([200, 40, 180], seed=model.to_model(arm.state().by_name()))
if sol:
    arm.goto_named(model.to_firmware(sol.q), feed=0.3)
    arm.wait_idle()

arm.grip_close()                    # wind until stalled, then hold
arm.grip_open()                     # unwind as far as it wound, then stop
print(arm.grip_state())             # {'mode': 'open', 'wind': 0.0, ...}
```

Errors come back as data, not exceptions, unless you ask:

```python
r = arm.jog("J2", 999)
if not r:
    print(r.err_code, r.err_name, r.err_detail)     # 4 out-of-range J2 target=999.00 ...
```

`arm.cmd("diag units 0", strict=True)` raises `ArmError` instead.

`python -m armlink.kinematics` runs the IK self-test (300 random poses,
seeded the way a drag or a teleop stream would be).

## The simulator

`armlink/fake.py` speaks the same protocol, including the gripper verbs, with
linear joint motion and the same error codes. It is the reference: if host
code works against the simulator and fails on hardware, the difference is
mechanical, not logical. It deliberately does **not** model lost steps.
