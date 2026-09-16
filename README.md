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

Two screens on the brain:

1. **Alliance** — red on the left half, blue on the right. Tap a side. This sets which color the sorter keeps.
2. **Routine** — a grid of routines, one per cell. Tap one; it highlights. Tap another to change your mind. Stays up until the match starts.
3. **Sort policy** — reached from the **SORT** chip in the routine screen's header. Optional; see below. **BACK** returns to the routine grid with your pick intact.

**If nobody touches the screen**, `default_routine` and `default_alliance` from `custom/src/config/tuning.cpp` are used. Forgetting to select runs a real auton, not nothing.

> ⚠️ **`debug` in `config/tuning.cpp` skips the selector.** When `true`, the brain shows live telemetry instead and the defaults are used. **Set it to `false` before a competition.**

---

## Color sorting

Pins are two-tone and there are exactly four of them — **red/blue, yellow/blue, yellow/red, yellow/yellow** — and each can be intaked either end first. The sorter reads **both** ends as the pin crosses `pin_color`, which tells it which type of pin it is and which way round, then fires `pin_swap` to turn the pin around if it is facing the wrong way.

What "the wrong way" means is a **table**, not a rule — `colorsort_policy[]` in `custom/src/config/tuning.cpp`:

```
//                          Red ally             Blue ally            Yellow mode
PinPolicy colorsort_policy[COLORSORT_PIN_TYPES] = {
  {PinType::RedBlue,      PieceColor::Red,     PieceColor::Blue,    PieceColor::None  },
  {PinType::YellowBlue,   PieceColor::Yellow,  PieceColor::Blue,    PieceColor::Yellow},
  {PinType::YellowRed,    PieceColor::Red,     PieceColor::Yellow,  PieceColor::Yellow},
  {PinType::YellowYellow, PieceColor::None,    PieceColor::None,    PieceColor::None  },
};
```

Each cell is **the end you want LEADING** once the pin is through the intake. `PieceColor::None` means *never flip this type*. The column comes from what the sorter is keeping: R1 selects your alliance's column, **Y** the neutral one.

The default keeps your alliance color forward when the pin has an end in that color, and otherwise puts the yellow end forward. Yellow/yellow is symmetric, so it is `None` everywhere — a flip cannot change it.

**To change it at the field**, use the SORT screen on the brain. Tap a row to cycle that pin's setting; tap the header to switch which column you are editing. Changes take effect on the very next pin. **They are not saved** — nothing in this project writes to the SD card, so copy anything worth keeping back into `tuning.cpp`.

**When a pin does the wrong thing**, read the console trace (`colorsort_log`, on by default, **turn it off for competition**). It separates the failure modes that look identical from across the field:

| Trace line | Means |
|---|---|
| no line at all | the optical never tripped — a proximity problem, not a hue one |
| `type=Unknown` + `CUT SHORT` | the pin hit the flip point before both ends were read — lower `colorsort_read_power_pct` |
| `type=Unknown` + `MULTI-BAND` | all three bands in one crossing — raise `colorsort_confirm_ticks`, or re-check the hue band edges |
| `POLICY IMPOSSIBLE` | a cell names an end that pin does not have — fix the table, not the tuning |
| `piston -> … NO CHANGE` | the sorter ran the whole sequence but the solenoid never stroked |

---

## Driver controls

| Input | Action | Lives in |
|---|---|---|
| Left stick | Normalized arcade (Axis3 fwd/back, Axis1 turn), deadbanded | `subsystems/chassis.cpp` |
| **R1** | Intake, sorting for our alliance color | `subsystems/intake.cpp` |
| **Y** | Intake, sorting for neutral (yellow) | `subsystems/intake.cpp` |
| **Down** | Intake reverse — unjam / spit a pin back out | `subsystems/intake.cpp` |
| **L2** | Cascade up | `subsystems/cascade.cpp` |
| **L1** | Cascade down | `subsystems/cascade.cpp` |
| **R2** | Claw open/closed | `subsystems/claw.cpp` |
| **B** | Claw up/down | `subsystems/claw.cpp` |
| **Left** | Horizontal wing deploy/retract | `macros.cpp` |
| **X** | Print the current pose to the console | `macros.cpp` |

Unbound: **A**, **Right**, **Up**.

**R1 and Y differ only in which column of the sort policy is used** — both run the roller the same way. R1 is always "our color" whichever alliance you picked, so it stays correct without the driver thinking about it.

**Down beats both and bypasses the sorter entirely.** That is deliberate: it is the unjam button, so the sorter's idea of what the roller should be doing is exactly what it is overriding.

**R2, B and Left are toggles** — one press-and-release flips the state and it stays there.

**L1/L2 override an auton lift move.** Either bumper cancels a running PID move and hands the motors to you.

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
      types.h                shared enums (Alliance, Routine, PieceColor)
    motion/
      internal.h             motion library internals (not for outside use)
      mcl.h                  Monte Carlo Localization — enable/seed API
    subsystems/
      cascade.h              the lift
      intake.h               the intake roller
      claw.h                 claw grab + claw position
      colorsort.h            game-piece color sorting
      chassis.h              driver driving + odometry startup
    path/                    trajectory generation (trajectory/ramsete/ltv)
    tuner/                   on-field characterization and gain search
    macros.h                 driver button macros
    autons.h                 autonomous routines
    selector.h               pre-match alliance + routine picker
    telemetry.h              debug screen and logging
  src/                       one .cpp per header above, plus:
    driver.cpp               driver control period
    pre-auton.cpp            power-on setup
    motion/                  the motion library's implementation, by concern:
      chassis-io.cpp           motor commands, encoders, output scaling, slew
      odometry.cpp             the four pose trackers, setPos, chassis velocity
      drive.cpp                driveTo
      turn.cpp                 turnToAngle, swing, turnToPoint, correctHeading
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

The selector picks it up automatically. The grid fits **10 routines** (2 columns × `GRID_ROWS` = 5) and the table currently fills all 10; past that, grow `GRID_ROWS` in `selector.cpp`.

Routines drive the robot through the library directly:

```cpp
setPos(12, -60, 180);       // tell odometry where we're starting -- always first
resetPositionBack();        // snap the pose off the back wall
cascade::moveBy(13, 5000);  // non-blocking: returns immediately
driveTo(3, 500, false);     // false = don't settle, chain into the next move
```

Field coordinates are inches from field center, +Y toward the far side, +X to the right. Headings are degrees, 0 = facing +Y, increasing clockwise.

The `resetPosition*()` snaps do **not** require the robot to be square to the wall. Each one ray-casts its sensor's beam to find the wall it actually reaches, corrects the range for the beam's incidence angle, and returns `false` instead of moving the pose when the geometry cannot vouch for the reading — too steep, too near a corner, too noisy, still moving, or a jump big enough that the beam more likely found a robot than a wall. Turn on `motion_log` and every rejection prints its reason. The gates are all in `config/tuning.cpp` under "Wall-reset gates".

**MCL is available but currently off** — a particle filter that fuses all four wall sensors into the pose continuously instead of once per call, correcting both axes rather than one. The old `skills1()` was the only routine that turned it on, and it has been deleted; the `skills` routine does not enable it. It has **not been run on the robot yet**: validate it in shadow mode (`mcl_gain = 0`, which reports without correcting) before trusting it. Everything about it is in `docs/overview.md` §14, and its knobs are in `config/tuning.cpp` under "Monte Carlo Localization".

To capture waypoints: drive the robot where you want it by hand, tap **X**, and copy the printed `(x, y, heading)` out of the terminal.

### Move a port

`config/devices.cpp`, and nowhere else.

### Tune anything

`config/tuning.cpp`. Every constant has its units and which direction to move it. You should not have to open an implementation file to tune the robot.

For PID specifically, the selector has three tuning routines — **Tune: Drive**, **Tune: Turn**, **Tune: Lift** — that run a fixed test move and report where the robot actually ended up. Note the lift is **not on a PID by default**: the lift runs on timed moves and the only knob is the speed, in volts, defaulting to full (`cascade::moveFor(ms, volts)`). Set `cascade_pid_moves` to run the gains; the step-by-step procedure is in the comment above `cascade_kp`.

**Every PID on the robot has a fully automated tuner** (debug-only — set `debug = true` and `default_routine`). Put the robot down, start it, walk away. Each runs the same move over and over, scores it by **ITAE** (the integral of time × |error| over a fixed window, so lingering error costs more than early error), and searches the gains by coordinate descent. Results go to the console *and* the brain screen, so a tune is readable off the robot without a laptop.

**Run them in this order** — each loop is measured *through* the ones above it, so tuning one against a bad upstream loop fits it to that loop's mistakes. Paste each result in and rebuild before the next:

| # | Routine | Tunes | Needs |
|---|---|---|---|
| 1 | `TunePidTurn` | `turn_kp/ki/kd` | nothing — `turnToAngle` runs one PID | 
| 2 | `TunePidHeading` | `heading_correction_kp/ki/kd` | a clear lane; good turn gains |
| 3 | `TunePidDrive` | `distance_kp/ki/kd` | a clear lane; good heading gains |
| 4 | `TunePidCascade` | `cascade_kp/kf/ki/kd` | clear space around the lift; needs `cascade_pid_moves = true` |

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

**The cascade lift has no height feedback above ~3 inches.** The lidar is aimed at the second moving stage of the telescopic cascade and loses it a few inches up, so it is a **bottom detector**, not a height signal — no encoder behind it, no limit switch under it. Autons drive the lift with **`cascade::moveFor(msec)`** (positive up, negative down, full speed): a descent ends early on the floor, a raise ends on the clock. `cascade::moveTo(height)` still exists for the bottom few inches, but above the band it can only end on its own timeout. Never read `cascade_height_sensor` directly — it reports ~9999 mm when it sees nothing, which reads as *very high*, not *very low*, and that has already caused one real bug: macros comparing raw millimetres against `< 15` never ran their raise loop.

**Only one thing may drive the cascade motors at a time.** The move worker, `dropToPin()`, and the driver's L1/L2 loop all coordinate through `cascade::isPidActive()` / `cascade::cancelMove()`. Whoever wants the motors cancels first; the loser abandons *without* a final motor command. If you add something that drives those motors, follow the same protocol or you will get stuttering as two loops fight at 10 ms intervals.

**Some names are load-bearing.** The drivetrain devices, odometry sensors, and drive tuning constants are referenced by name from the motion library in `custom/src/motion/`. They're marked `LIBRARY-REFERENCED NAMES, DO NOT RENAME` in `config/devices.h` and `config/tuning.h`. Everything else in `custom/` is ours and safe to rename.

**Heading is `rotation()`, not `heading()`.** The library steers by `inertial_sensor.rotation()`, a free-running accumulator. `setHeading()` does **not** reset it — use `setPos()` or `setRotation()`.

**Don't name a namespace `drivetrain`.** It collides with `vex::drivetrain` from the SDK, which is why the driving namespace is `chassis`.

---

## Port map

| Device | Port | Notes |
|---|---|---|
| `left_chassis1` / `2` / `3` | 13 / 4 / 8 | reversed; `2` is an 18:1 cartridge, the others 6:1 |
| `right_chassis1` / `2` / `3` | 18 / 6 / 7 | `2` is an 18:1 cartridge |
| `left_cascade` / `right_cascade` | 9 / 10 | `right` reversed; **`reverse` = up** |
| `intake_motor` | 1 | reversed; independent of the lift |
| `inertial_sensor` | 12 | |
| `horizontal_tracker` / `vertical_tracker` | 17 / 19 | odometry tracking wheels |
| `front` / `left` / `right` / `back_sensor` | 16 / 21 / 14 / 5 | wall distance sensors for pose resets |
| `cascade_height_sensor` | 11 | lift bottom detector, aimed at the 2nd moving stage — good for ~3 in |
| `pin_color` | 2 | optical — reads both ends of a pin as it crosses |
| `post_flip_sensor` | 20 | gates the intake during a color flip |

**3-wire:** `pin_swap` D · `claw_piston` F · `claw_position` G · `wing` A  *(E is free — the lift's limit switch came off with the anti-backdrive string)*

The pistons keep their suffix — the bare names `claw` and `cascade` are already subsystem namespaces, and a global of the same name will not compile.

**Right** and **Up** are unbound because they ran the two cup-flip macros, since removed.
