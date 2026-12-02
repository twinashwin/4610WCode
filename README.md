# 4610W — VEX V5 Competition Code

Robot code for team 4610W. C++ on VEX V5, built with the VEXcode toolchain.

The code is split in two halves that are maintained very differently:

- **`custom/`** — everything about *this* robot: ports, tuning, subsystems, driver controls, autonomous routines. This is where you work.
- **the motion library** — odometry, PID, `driveTo`/`turnToAngle`/`moveToPoint`/`boomerang`/`curveCircle`, distance-sensor pose resets. Its public API is `include/motor-control.h`; its implementation is one file per concern in `custom/src/motion/`. Not robot-specific, and normally should not be edited — but every number it works against is in `config/tuning.cpp`, which is.

---

## Building and uploading

Easiest path is the VEXcode extension in VS Code — hit **Build** or **Download**.

From a terminal:

```sh
make T="$HOME/Library/Application Support/Code/User/globalStorage/vexrobotics.vexcode/sdk/cpp/V5/V5_20240802_15_00_00"
```

with the VEXcode `clang`, `gcc`, and `tools` `bin` directories on your `PATH`. `make clean` wipes `build/`.

A successful build ends with a `LINK` line and a size table. **It should produce zero warnings** — if you see one, something is wrong, don't ignore it.

---

## How a match runs

```
power on  ──▶  runPreAutonomous()     pre-auton.cpp
                 calibrate inertial, start odometry,
                 put the selector on the brain, and RETURN
                        │
                        ▼
              (operator picks alliance, then routine)
                        │
match start ──▶ runAutonomous()       autons.cpp
                 runs whichever routine the selector holds
                        │
                        ▼
driver period ─▶ runDriver()          driver.cpp
                 spawns one thread per behavior, then
                 loops on the sticks forever
```

`runPreAutonomous()` **must return** or the competition tasks never start. Anything that runs continuously is started as a thread, never looped there.

### The selector

One screen on the brain: a grid of routines, one per cell. Tap one; it highlights. Tap another to change your mind. Stays up until the match starts. The DEVICES, SYSTEM and DEBUG tabs sit alongside it.

**Pick the alliance first.** Until a side is tapped, the AUTON tab is a big RED / BLUE chooser. After that, the pill at the right of the tab bar flips sides. The alliance sets the color the toggle macro (B) turns the toggle mech to.

**If nobody touches the screen**, `default_routine` and `default_alliance` (Blue) from `custom/src/config/tuning.cpp` are used. Forgetting to select runs a real auton, not nothing.

> ⚠️ **`debug` in `config/tuning.cpp` currently does nothing.** No code reads it since the rebuild. The touchscreen UI always runs and alliance and routine taps always count, and a debug-only routine (sysid, the Ramsete/LTV and PID tuners, PathTest) runs whenever `default_routine` names it and nobody taps a routine. **Before a competition, set `default_routine` to a match routine.**

---

## Removed on the 2026-09-22 rebuild

The intake, the color sorter, every pneumatic (claw pistons, pin swap, wing) and the lift lidar are gone from the robot. Their code lives under [archive/](archive/README.md): not compiled, history preserved, with an index of what came from where.

---

## Driver controls

| Input | Action | Lives in |
|---|---|---|
| Sticks | Normalized split arcade: left stick up/down drives (Axis3), right stick left/right turns (Axis1), deadbanded. Same directions as auton | `subsystems/chassis.cpp` |
| **L2** | Cascade up, 12 V; refused at the top | `subsystems/cascade.cpp` |
| **L1** | Cascade down, 8 V; refused at the bottom | `subsystems/cascade.cpp` |
| **R2** | Ratchet claw, one press each, alternating between two states. **OPEN:** constantly opening; stops and holds once the motor's torque stays over `claw_open_stop_torque_nm` (all the way open). **INTAKE:** closes, then runs the rollers until the next press. Every stop holds | `subsystems/claw.cpp` |
| **B** | Toggle macro, on/off. Lift to 0° (±22° coming down) and look. While neither `toggle_sensor1` nor `toggle_sensor2` sees our alliance color and at least one sees red, yellow or blue: spin the winch out to −200 lift degrees, past the floor on purpose, and back to 0° — one flip of the toggle — then look again. Only looks at 0°. Holds still at 0° while either sees our color, or neither sees any of the three. Stroke, speeds and limits are `toggle_*` in `config/tuning.cpp`. Driver control only | `macros.cpp` |
| **X** | Print the current pose to the console | `macros.cpp` |

Unbound: **A**, **Y**, **R1**, **Left**, **Right**, **Up**, **Down**.

**L1/L2 override an auton lift move**; the loser abandons without a final motor command. They also turn the toggle macro off. The claw's worker thread owns its motor; R2 and autons only tell it open, close or stop, and the newest call wins.

---

## Layout

```
include/                     the motion library's public API
  motor-control.h            driveTo / turnToAngle / moveToPoint / boomerang /
                             curveCircle / swing / setPos / resetPosition*
  pid.h, utils.h, vex.h
src/
  main.cpp                   the competition template's three callbacks
  pid.cpp, utils.cpp

custom/
  include/
    robot.h                  the three entry points, and a map of everything else
    config/
      devices.h              every device — the port map
      tuning.h               every tunable number
      types.h                shared enums (Alliance, Routine, Follower)
    motion/
      internal.h             motion library internals (not for outside use)
      mcl.h                  Monte Carlo Localization — enable/seed API
    subsystems/
      cascade.h              the lift (motor-encoder height, 12 V moves)
      claw.h                 the ratchet claw: one motor, open / close+rollers
      chassis.h              driver driving + odometry startup
    path/                    trajectory generation (trajectory/ramsete/ltv)
    tuner/                   on-field characterization and gain search
    macros.h                 driver button macros
    autons.h                 autonomous routines
    auton-helpers.h          building blocks the routines share (drive-through
                             grab, background lift moves, loader reset)
    selector.h               pre-match alliance + routine picker
    telemetry.h              debug screen and logging
  src/                       one .cpp per header above, plus:
    driver.cpp               driver control period
    pre-auton.cpp            power-on setup
    motion/                  the motion library's implementation, by concern:
      chassis-io.cpp           motor commands, encoders, output scaling, slew
      odometry.cpp             the four pose trackers, setPos, chassis velocity
      drive.cpp                driveTo
      turn.cpp                 turnToAngle, swing, turnToPoint, swingToPoint,
                               correctHeading
      curve.cpp                curveCircle
      point.cpp                moveToPoint, boomerang
      stall.cpp                the stall watchdog
      field-model.cpp          the four-wall ray-cast + sensor table, shared below
      wall-reset.cpp           resetPosition* — snapping the pose off a wall
      mcl.cpp                  the particle filter — continuous pose correction
```

Every file opens with a header block explaining what it owns and anything you need to know before editing it. **Read the header before changing a file** — several of them document non-obvious hardware behavior that will bite you otherwise.

---

## Common tasks

### Add an autonomous routine

1. Add a value to `enum class Routine` in `config/types.h`.
2. Declare it in `autons.h`, write it in `autons.cpp`.
3. Add one row to the `table[]` at the top of `autons.cpp`.

The selector picks it up automatically. The grid fits **10 routines** (2 columns × `GRID_ROWS` = 5) and the table currently fills all 10 — Skills, SAWP, Close: 2 Wall, Close: 2 Line, Far: 2 Wall, Far: 2 Line, Elims 1–3 and Toggle (the default). Skills is written (route and tuning notes in [docs/skills.md](docs/skills.md)); the other nine have been empty slots since 2026-11-16, and the routines they replaced are in `archive/custom/src/autons-2026-11-16.cpp`. Past 10, grow `GRID_ROWS` in `selector.cpp`.

Routine bodies in `autons.cpp` carry no comments beyond a short phase marker (`// delivery 3: ...`); explanations and tuning notes go in the routine's doc under `docs/`, and anything two routines share goes in `auton-helpers.h`.

Routines drive the robot through the library directly:

```cpp
setPos(12, -60, 180);       // tell odometry where we're starting -- always first
cascade::moveTo(13, 3000);  // non-blocking; add `true` as a third argument to wait
driveTo(3, 500, false);     // false = don't settle, chain into the next move
```

Field coordinates are inches from field center, +Y toward the far side, +X to the right. Headings are degrees, 0 = facing +Y, increasing clockwise.

The `resetPosition*()` snaps (skills uses Back at the start and Left + Front in the loader) do **not** require the robot to be square to the wall. Each one ray-casts its sensor's beam to find the wall it actually reaches, corrects the range for the beam's incidence angle, and returns `false` instead of moving the pose when the geometry cannot vouch for the reading — too steep, too near a corner, too noisy, still moving, or a jump big enough that the beam more likely found a robot than a wall. Turn on `motion_log` and every rejection prints its reason. The gates are all in `config/tuning.cpp` under "Wall-reset gates".

**MCL is available but currently off** — a particle filter that fuses all four wall sensors into the pose continuously instead of once per call, correcting both axes rather than one. The old `skills1()` was the only routine that turned it on, and it has been deleted; the `skills` routine does not enable it. It has **not been run on the robot yet**: validate it in shadow mode (`mcl_gain = 0`, which reports without correcting) before trusting it. Everything about it is in `docs/overview.md` §14, and its knobs are in `config/tuning.cpp` under "Monte Carlo Localization".

To capture waypoints: drive the robot where you want it by hand, tap **X**, and copy the printed `(x, y, heading)` out of the terminal.

### Move a port

`config/devices.cpp`, and nowhere else.

### Tune anything

`config/tuning.cpp`. Every constant has its units and which direction to move it. You should not have to open an implementation file to tune the robot.

For PID specifically, there are two tuning routines — **Tune: Drive**, **Tune: Turn** — that run a fixed test move and report where the robot actually ended up. **Tune: Odom** is the third: it spins the robot ten turns each way and prints the two tracking-wheel offsets for `config/tuning.cpp`, computed from how far each wheel rolled per radian of inertial rotation (see `tuner/trackers.h` for what limits the accuracy). The lift has no PID: every move is 12 V and ends on the motor-encoder height or the clock (`cascade::moveTo` / `cascade::moveFor`).

**Every PID on the robot has a fully automated tuner** (debug-only — set `debug = true` and `default_routine`). Put the robot down, start it, walk away. Each runs the same move over and over, scores it by **ITAE** (the integral of time × |error| over a fixed window, so lingering error costs more than early error), and searches the gains by coordinate descent. Results go to the console *and* the brain screen, so a tune is readable off the robot without a laptop.

**Run them in this order** — each loop is measured *through* the ones above it, so tuning one against a bad upstream loop fits it to that loop's mistakes. Paste each result in and rebuild before the next:

| # | Routine | Tunes | Needs |
|---|---|---|---|
| 1 | `TunePidTurn` | `turn_kp/ki/kd` | nothing — `turnToAngle` runs one PID | 
| 2 | `TunePidHeading` | `heading_correction_kp/ki/kd` | a clear lane; good turn gains |
| 3 | `TunePidDrive` | `distance_kp/ki/kd` | a clear lane; good heading gains |

The heading trial deliberately starts the robot a few degrees **off** its heading before driving — a drive that starts square gives the heading loop nothing to reject, and every candidate would score the same near-zero number.

Two things make it trustworthy rather than superstition:

- Before searching anything it runs the **same** gains three times and measures how far apart the scores land. Nothing is ever accepted unless it beats the incumbent by more than that spread. If the noise floor comes back large next to the score, it says so and expects to find nothing — which is a real answer about the robot, not a failed search.
- The score window is **fixed**, so a configuration cannot win by quitting early through the big-tolerance arrival path. A move that stops short is charged for the error it left until the window closes.

It never reconfigures the robot — every gain is restored on every exit path, and what comes out is a paste-ready block. Everything about it is under "PID autotuner" in `config/tuning.cpp`; see `tuner/pidtune.h`.

### About the PID itself

`include/pid.h` documents three things worth knowing before you touch a gain:

- **`ki` and `kd` are per nominal tick, not per second.** The loop measures its real interval and normalizes to `pid_nominal_tick_s`, so jitter no longer rides on the derivative — but the gains stay in the magnitudes this file documents rather than being rescaled into SI.
- **The derivative is taken on the measurement, not the error.** Identical while the target is still; immune to target steps when it moves. That is what stops `boomerang()`'s heading-source switches from injecting the 113 V and 230 V spikes they used to.
- **Arrival is decided on the error *rate*** (`*_settle_rate_*` in `tuning.cpp`), not on the gain-scaled derivative term. Re-tuning `kd` no longer moves the finish line — which it silently did before, and which left the distance PID's settle gate demanding 62 in/s from a robot that does 48, i.e. never firing.

There is also a first-order derivative filter, `pid_d_filter_alpha`, **disabled by default (1.0)**. Enable it only after the gains are settled, and re-tune `kd` when you do — filtering adds lag, and lag is what `kd` is fighting.

**Trajectory following is tuned separately** and uses none of the PID gains. `path::follow()` runs a feedforward plus a pose controller — LTV by default, Ramsete alongside it — and there is a **fully automated tuner** for it (`Routine::TuneAutoLTV`): place the robot, start it, walk away for four minutes, come back to a paste-ready block. It measures the robot's own run-to-run noise first and refuses to report an improvement smaller than it. See [docs/ltv-tuning.md](docs/ltv-tuning.md).

Both controllers are live at once and either can drive any path. The choice is made at whichever level is most specific: `path_follower` for the project, a column in the routine table for one routine, an argument to `follow()` for one path. What separates the two and when to prefer each is [docs/path-followers.md](docs/path-followers.md).

**Writing the paths themselves** — why a waypoint's heading is a direction of travel and not a glance, when to override the automatic tangent length, and what a tight corner actually costs in top speed — is [docs/waypoints.md](docs/waypoints.md).

---

## Things that will catch you out

**The cascade lift's height comes from the four cascade motors' encoders, zeroed at power-on.** There is no winch sensor. The lift must be fully down when the program starts. The only re-zeroes are `cascade::zeroHere()` (zero where it is, no motion) and `cascade::zeroAtBottom()` (drive down onto the chain's bottom hard stop until it stalls, then zero), and skills calls both. Since 2026-11-26 the lift is a **chain** with a bottom hard stop, not a string winch. Each motor's degrees become inches through its own calibration reading in `config/tuning.cpp` (`cascade_*_ref_deg` at `cascade_ref_in`; re-measured 2026-11-26 on the chain: all four 2500 deg at 50 in), and the height is the median of the motors that are plugged in, so every `cascade::moveTo()` height is only as right as those readings. Degree settings are in *lift degrees*, a blue cascade motor's degrees. Every down command is refused at or below `cascade_bottom_deg`: that is the anti-backdrive — past the floor the winch string goes slack, re-wraps the other way, and "down" lifts the cascade. The one exception is the toggle macro's (B) stroke, which spins the winch past the floor to `toggle_stroke_deg` (−200 lift degrees) on purpose and winds back. If it is stopped mid-stroke, tap L2 before powering off, or the next power-on zero lands below the real floor. Every up command is refused at or above `cascade_top_deg` (2500 lift degrees, 50 in), which keeps the lift off its hard stop and caps `moveTo()` targets.

**The claw is a ratchet claw on one motor.** Forward opens it; reverse closes it and, once it is shut, runs the rollers — so stopping the rollers means stopping the motor. Nothing measures "shut", so it is a time: `claw_close_msec` of reverse from open. `claw::open()`, `claw::close()` (shut and stop — no rollers), `claw::intake(ms)` (shut, then rollers; `ms` optional) and `claw::stop()` only set what the claw's worker thread does. The claw has no sensor. `claw::score()` opens the claw and closes it when the next drive move (the `driveTo` / `moveToPoint` off the goal) ends.

**Only one thing may drive a mechanism's motors at a time.** The lift's move worker and the driver's L1/L2 loop coordinate through `cascade::isMoving()` / `cascade::cancelMove()`; the claw sidesteps it, because only its worker thread ever commands its motor and the newest request simply wins. Whoever wants the motors cancels first; the loser abandons *without* a final motor command. If you add something that drives those motors, follow the same protocol or you will get stuttering as two loops fight at 10 ms intervals.

**Some names are load-bearing.** The drivetrain devices, odometry sensors, and drive tuning constants are referenced by name from the motion library in `custom/src/motion/`. They're marked `LIBRARY-REFERENCED NAMES, DO NOT RENAME` in `config/devices.h` and `config/tuning.h`. Everything else in `custom/` is ours and safe to rename.

**Heading is `rotation()`, not `heading()`.** The library steers by `inertial_sensor.rotation()`, a free-running accumulator. `setHeading()` does **not** reset it — use `setPos()` or `setRotation()`.

**Don't name a namespace `drivetrain`.** It collides with `vex::drivetrain` from the SDK, which is why the driving namespace is `chassis`.

---

## Port map

**Every port is real** (re-motored 2026-11-19, rewired 2026-11-26); 4 and 21 are free, and 17 is a bad port — don't use it. `config/devices.cpp` is the source of truth. The DEVICES tab on the brain prints the same table live.

| Device | Port | Notes |
|---|---|---|
| `left_chassis1` / `2` | 2 / 3 | `1` reversed; both 6:1 (blue), geared 36:48 to 450 rpm |
| `right_chassis1` / `2` | 9 / 10 | `1` reversed; both 6:1 (blue), geared 36:48 to 450 rpm. Driver and auton agree: stick up = forward, stick right = clockwise |
| `left_cascade` / `mid_cascade` / `right_cascade` / `half_cascade` | 18 / 13 / 20 / 12 | `half` is a 5.5 W (18:1); `mid` and `right` reversed; **`reverse` = up**; their encoders are THE lift height, zeroed at power-on with the lift down |
| `claw_motor` | 7 | ratchet claw, 5.5 W (18:1); `fwd` = open, `reverse` = close then rollers. No sensor (the claw lidar was removed 2026-11-29) |
| `inertial_sensor` | 1 | |
| `horizontal_tracker` / `vertical_tracker` | 16 / 19 | odom pods; both reversed |
| `front` / `left` / `right` / `back_sensor` | 6 / 14 / 8 / 15 | wall distance sensors; offsets set 2026-11-23 (front/back Y unmeasured, likely body not face) |
| `toggle_sensor1` / `toggle_sensor2` | 11 / 5 | optical, LEDs on from pre-auton; the toggle macro (B) |

**3-wire:** none. There are no pneumatics on the rebuilt robot.
