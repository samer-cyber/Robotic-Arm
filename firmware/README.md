# arm-fw — joint controller firmware (ESP32)

Joint-space only: it owns the joints, turns degrees into steps and pulses,
enforces limits, and never claims to have done something it did not.
Kinematics run on the host.

- ESP32-WROOM-32 (`esp32dev`), Arduino framework, PlatformIO
- 3 steppers through TMC2209s (STEP + UART, direction over UART), FastAccelStepper
- 3 hobby servos + a continuous-rotation gripper on LEDC PWM
- line protocol over USB at 115200 baud

## Build and flash

```bash
pio run -t upload           # from this folder
pio device monitor          # then type: help
```

Flash **before** handing the USB port to WSL. A device attached to WSL is
invisible to Windows.

## Protocol

One command per line. Every command ends with exactly one `ok` or
`err <code> <name> <detail>`. Data lines start with `< ` (key=value), notes with
`# `, and unsolicited events with `! ` (e.g. `! idle`). Nothing blocks: moves
return at once, so a host can always send `stop`.

| Command | |
|---|---|
| `info`, `state`, `config [j]`, `pins` | inventory, positions, settings, pin audit |
| `enable 0\|1`, `stop`, `estop`, `estop clear` | power and safety |
| `move <j> <deg> [feed]`, `jog ...`, `goto <d1..d7> [feed]` | motion; `-` skips a joint in `goto`. Send all seven values (J1-J6, GRIP) before a feed, or the feed is read as the next joint's target |
| `follow <d1..d7> [feed]` | like `goto` for a live stream (teleop): each joint re-targets on its own full ramp instead of all being slowed to arrive together (1.3.1) |
| `teach <j\|all> <deg>` | redefine where a joint is, no motion |
| `set <j\|all> <key> <value>`, `save`, `load`, `defaults` | tuning, kept in flash |
| `grip`, `grip close [power]`, `grip open`, `grip stop`, `grip run <speed> [ms]`, `grip zero`, `grip set <key> <value>` | the continuous-rotation gripper (1.3.0) |
| `probe`, `driver [j]`, `bus echo\|scan`, `diag joint\|units\|skip ...` | TMC2209 and step-path diagnostics. `driver` also prints each driver's direction writes, failed checks and writes the chip never received (1.3.1) |

`help` on the device lists everything with arguments.

## 1.4.1

- **J1 no longer keeps turning the old way after a reversal at high feed.**
  FastAccelStepper 1.2.7 bug: when a joint with an external (UART) direction
  pin has to reverse while steps are still queued, the library inserts a 2 ms
  pause tagged with the *new* direction. On the retry it then believes the
  direction already changed, never calls the direction callback, and sends the
  new steps with the driver still set the old way. Higher feed = more steps
  queued at the reversal = more often. `scripts/patch_fas.py` (a PlatformIO
  pre-build script) tags the pause with the old direction so every retry goes
  through the callback. It patches the downloaded library on each build and
  stops the build if the library source no longer matches.
- J2 and J3 were never affected (real DIR pins take the other code path).

## 1.4.0

- **J2 and J3 steer with their DIR pins again** (GPIO 22 / 27). `diag dirpin`
  showed both lines reach their drivers; only J1's driver never sees its DIR
  line (tried GPIO 32 and 33) - that module is what pushed every joint onto
  UART direction in 1.2.0. J1 keeps the `GCONF.shaft` bit over UART; J2/J3
  keep shaft fixed at `invert` and FastAccelStepper drives DIR (LOW = positive,
  200 us settle after a reversal). GPIO 32/33 are held LOW.
- `diag dirpin [gpio ...]`: drives each given GPIO LOW then HIGH and reports
  what every driver reads on DIR (IOIN). No steps, nothing moves.

## 1.3.2

- **The old DIR lines are held LOW.** GPIO 32/22/27 still run to the drivers'
  DIR inputs but were left undriven, so they floated. Direction is
  `DIR XOR GCONF.shaft`, so a floating DIR flipped by noise (the STEP line runs
  beside it) turns a joint the wrong way with the step counter none the wiser:
  intermittent reversals on J2/J3 and drift without skipped steps. Skipped for
  any of those GPIOs that `setpin` gave to a joint.
- `driver` prints `dir_pin` (what the chip reads on DIR; must stay 0) and the
  shaft bit, per driver.

## 1.3.1

Fixes for position drift after teleop, with no skipped steps.

- **One talker on the TMC UART.** Direction is set over the UART from two
  places: the main loop (a joint about to start) and FastAccelStepper's
  StepperTask (a joint reversing mid-move, at top priority, on either core).
  Nothing kept them apart, so during teleop their datagrams could interleave
  and a driver would throw a direction write away. Every transaction now holds
  one lock; the StepperTask never waits for it (busy = "not yet", retried
  2 ms later).
- **A failed read no longer confirms a direction.** TMCStepper returns 0 when
  a reply fails its CRC, and the shaft check read that 0 as "shaft = 0,
  confirmed". So a lost write that wanted shaft = 0 passed: the joint kept
  turning the old way while the step counter counted the new way, until its
  next reversal. Now an unreadable GCONF is a failure and the write is
  retried.
- **Driver resets are caught.** GSTAT is cleared after the config is pushed
  and checked twice a second. A set reset bit (the motor supply dipped, say)
  means the driver is back on power-up microsteps, current and direction, so
  the firmware restores the settings, latches E-STOP and says which joint's
  position is lost.
- `follow`, for streaming (see the table). `goto` slows every joint so they
  all arrive together, which is right for a pose but makes a stream of short
  moves crawl: the teleop arm ran up to 50 degrees behind and kept moving
  after the hand stopped.
- `driver` reports `direction writes`, `verify_fails`, `bus_busy` and `lost`
  (writes the chip never accepted, from its own IFCNT; since the last report).

## 1.3.0

- **Gear ratios 16 / 21 / 16** (were 15 / 20 / 15). The boxes are inverted
  cycloids, so the ratio is the roller count. Saved settings override the
  defaults: see [docs/calibration.md](../docs/calibration.md) step 1.
- **Gripper** as a continuous-rotation servo: timed close-then-hold, timed
  open-then-stop, every drive capped at `max_run_ms`. Settings live in their
  own flash key, so adding them did not discard anyone's joint config.
  `stop` never releases a held object; `grip open` and E-STOP do.
- GRIP's position is now the wind estimate in percent (0 open, 100 closed).

Earlier history: [docs/notes/direction-over-uart.md](../docs/notes/direction-over-uart.md) (1.2.0).
