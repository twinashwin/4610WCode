# 4610W — VEX V5 Competition Code

Robot code for team 4610W. C++ on VEX V5, built with the VEXcode toolchain.

The code is split in two halves that are maintained very differently:

- **`custom/`** — everything about *this* robot: ports, tuning, subsystems, driver controls, autonomous routines. This is where you work.
- **`src/` + `include/`** — a general-purpose motion library (odometry, PID, `driveTo`/`turnToAngle`/`moveToPoint`/`boomerang`, distance-sensor pose resets). Treat it as a dependency; it is not robot-specific and normally should not be edited.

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

**If nobody touches the screen**, `default_routine` and `default_alliance` from `custom/src/config/tuning.cpp` are used. Forgetting to select runs a real auton, not nothing.

> ⚠️ **`debug` in `config/tuning.cpp` skips the selector.** When `true`, the brain shows live telemetry instead and the defaults are used. **Set it to `false` before a competition.**

---

## Driver controls

| Input | Action | Lives in |
|---|---|---|
| Left stick | Arcade drive (Axis3 fwd/back, Axis1 turn) | `subsystems/chassis.cpp` |
| **R2** | Cascade up | `subsystems/cascade.cpp` |
| **R1** | Intake / cascade down, and sort for our alliance color | `subsystems/cascade.cpp` |
| **L1** | Sort for yellow instead | `subsystems/cascade.cpp` |
| **L2** | Claw open/closed | `macros.cpp` |
| **Y** | Toggle piston | `macros.cpp` |
| **B** | Change grab point — release, raise, re-grip, lower | `macros.cpp` |
| **Down** | Flip cup — raise clear, rotate the claw over | `macros.cpp` |
| **Right** | Flip pin cup — same, but raises higher first | `macros.cpp` |
| **X** | Print the current pose to the console | `macros.cpp` |
| *(none)* | Cup up — automatically keeps a held cup off the floor | `macros.cpp` |

Every macro gives up the lift the instant you touch R1 or R2.

---

## Layout

```
custom/
  include/
    robot.h                  the three entry points, and a map of everything else
    config/
      devices.h              every device — the port map
      tuning.h               every tunable number
      types.h                shared enums (Alliance, Routine, PieceColor)
    subsystems/
      cascade.h              lift + ratcheted intake
      colorsort.h            game-piece color sorting
      hood.h                 intake hood
      chassis.h              driver driving + odometry startup
    macros.h                 driver button macros
    autons.h                 autonomous routines
    selector.h               pre-match alliance + routine picker
    telemetry.h              debug screen and logging
  src/                       one .cpp per header above, plus:
    driver.cpp               driver control period
    pre-auton.cpp            power-on setup
```

Every file opens with a header block explaining what it owns and anything you need to know before editing it. **Read the header before changing a file** — several of them document non-obvious hardware behavior that will bite you otherwise.

---

## Common tasks

### Add an autonomous routine

1. Add a value to `enum class Routine` in `config/types.h`.
2. Declare it in `autons.h`, write it in `autons.cpp`.
3. Add one row to the `table[]` at the top of `autons.cpp`.

The selector picks it up automatically. The grid fits **8 routines**; past that, grow `GRID_ROWS` in `selector.cpp`.

Routines drive the robot through the library directly:

```cpp
setPos(12, -60, 180);       // tell odometry where we're starting -- always first
resetPositionBack();        // snap the pose off the back wall
cascade::moveBy(13, 5000);  // non-blocking: returns immediately
driveTo(3, 500, false);     // false = don't settle, chain into the next move
```

Field coordinates are inches from field center, +Y toward the far side, +X to the right. Headings are degrees, 0 = facing +Y, increasing clockwise.

To capture waypoints: drive the robot where you want it by hand, tap **X**, and copy the printed `(x, y, heading)` out of the terminal.

### Move a port

`config/devices.cpp`, and nowhere else.

### Tune anything

`config/tuning.cpp`. Every constant has its units and which direction to move it. You should not have to open an implementation file to tune the robot.

For PID specifically, the selector has three tuning routines — **Tune: Drive**, **Tune: Turn**, **Tune: Lift** — that run a fixed test move and report where the robot actually ended up. The step-by-step lift procedure is in the comment above `cascade_kp`.

---

## Things that will catch you out

**The cascade height sensor lies at the bottom.** The lidar reads ~9999 mm when the claw sits inside its minimum range — which is exactly where the lift rests. That reads as *very high*, not *very low*. **Always call `cascade::height()`** (inches, blind zone handled), never `cascade_height_sensor` directly. This bug previously made the flip macros fire their piston without ever raising the lift.

**Only one thing may drive the cascade motors at a time.** The PID worker, `dropToPin()`, `raiseTo()`, and the driver's R1/R2 loop all coordinate through `cascade::isPidActive()` / `cascade::cancelMove()`. Whoever wants the motors cancels first; the loser abandons *without* a final motor command. If you add something that drives those motors, follow the same protocol or you will get stuttering as two loops fight at 10 ms intervals.

**Some names are load-bearing.** The drivetrain devices, odometry sensors, and drive tuning constants are referenced by name from `src/motor-control.cpp`. They're marked `LIBRARY-REFERENCED NAMES, DO NOT RENAME` in `config/devices.h` and `config/tuning.h`. Everything else in `custom/` is ours and safe to rename.

**Heading is `rotation()`, not `heading()`.** The library steers by `inertial_sensor.rotation()`, a free-running accumulator. `setHeading()` does **not** reset it — use `setPos()` or `setRotation()`.

**Don't name a namespace `drivetrain`.** It collides with `vex::drivetrain` from the SDK, which is why the driving namespace is `chassis`.

---

## Port map

| Device | Port | Notes |
|---|---|---|
| `left_chassis1` / `2` / `3` | 13 / 4 / 8 | reversed; `2` is an 18:1 cartridge, the others 6:1 |
| `right_chassis1` / `2` / `3` | 18 / 6 / 7 | `2` is an 18:1 cartridge |
| `left_cascade` / `right_cascade` | 9 / 10 | `right` reversed; **`reverse` = up** |
| `intake_motor` | 1 | reversed; ratcheted to the cascade |
| `inertial_sensor` | 12 | |
| `horizontal_tracker` / `vertical_tracker` | 17 / 19 | odometry tracking wheels |
| `front` / `left` / `right` / `back_sensor` | 16 / 21 / 14 / 5 | wall distance sensors for pose resets |
| `cascade_height_sensor` | 11 | lift height lidar — read via `cascade::height()` |
| `pin_color1` / `pin_color2` | 3 / 2 | optical, averaged for color sorting |
| `post_flip_sensor` | 20 | gates the intake during a color flip |

**3-wire:** `claw_piston` G · `claw_flip_piston` F · `pin_swap_piston` D · `hood_piston` H · `toggle_piston` A
