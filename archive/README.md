# archive/ — code retired by the 2026-09-22 rebuild

The robot was rebuilt on 2026-09-22. The new robot has a six-motor drive, a
three-motor cascade on ports 5/6/7 with a **rotation sensor on the winch** for
height, and a **two-motor roller claw** (one 5.5 W motor opens and closes the
jaw, one runs the rollers). It has **no intake, no color sorter, no pneumatics
and no lift lidar**. Everything that only existed for those is here.

**Nothing in this folder is compiled.** The makefile globs only `src/`,
`custom/src/` and their immediate subdirectories, and `archive/` is not on the
include path. Nothing in the live tree may `#include` anything from here.

**Whole files were moved with `git mv`**, so their history follows them:
`git log --follow archive/custom/src/subsystems/cascade.cpp` shows every commit
the old lift went through. The live files at the same paths (`cascade.cpp`,
`claw.cpp` and their headers) are new implementations, not edits.

**Excerpts** under `excerpts/` are cut-outs from files that stayed live. Each
starts with a banner saying where it came from and why. They are not compilable
on their own and are kept so the numbers, comments and failure history are not
lost.

To bring something back: `git mv` the whole file back, then re-add whatever its
devices, tunables and types were from the matching excerpt.

| Archived file | Came from | Kind | Why removed |
|---|---|---|---|
| `custom/src/subsystems/intake.cpp` | same path | whole file (git mv) | no intake motor on the rebuilt robot |
| `custom/include/subsystems/intake.h` | same path | whole file (git mv) | same |
| `custom/src/subsystems/colorsort.cpp` | same path | whole file (git mv) | optical sensor, post-flip sensor and pin-swap piston removed |
| `custom/include/subsystems/colorsort.h` | same path | whole file (git mv) | same |
| `custom/src/subsystems/cascade.cpp` | same path (rewritten in place) | whole file (git mv) | lidar bottom-detector lift with PID, timed moves, Y park macro, raw mode and dropToPin, replaced by the winch-rotation-sensor lift |
| `custom/include/subsystems/cascade.h` | same path (rewritten in place) | whole file (git mv) | same |
| `custom/src/subsystems/claw.cpp` | same path (rewritten in place) | whole file (git mv) | two-piston pneumatic claw, replaced by the two-motor roller claw |
| `custom/include/subsystems/claw.h` | same path (rewritten in place) | whole file (git mv) | same |
| `excerpts/devices-removed.h` / `.cpp` | `config/devices.h`, `.cpp` | excerpt | `intake_motor`, `cascade_height_sensor`, `pin_color`, `post_flip_sensor`, all four `digital_out` pistons, the limit-switch history note |
| `excerpts/types-removed.h` | `config/types.h` | excerpt | `Alliance` (fed only the color sorter), `TuneCascade`, `TunePidCascade`, `PieceColor`, `PinType`, `PinPolicy` |
| `excerpts/tuning-removed.h` / `.cpp` | `config/tuning.h`, `.cpp` | excerpt | lidar/PID cascade tunables, color-sort tunables and the flip-policy table, intake tunables, the cascade autotune bounds, `default_alliance`, the duplicate routine-table comment |
| `excerpts/selector-sort-alliance.cpp` | `selector.cpp`, `selector.h` | excerpt | the alliance picker (pill, first-boot overlay, SYSTEM row), the SORT policy editor, the COLOR SORT debug card, DEVICES rows for removed sensors |
| `excerpts/telemetry-cascade.cpp` | `telemetry.cpp`, `telemetry.h` | excerpt | the lidar cascade CSV log and the PID move watcher |
| `excerpts/pidtune-cascade.cpp` | `tuner/pidtune.cpp`, `.h` | excerpt | the `TRIAL_CASCADE` mode of the PID autotuner |
| `excerpts/autons-removed.cpp` | `autons.cpp` | excerpt | every `resetPosition*()` call, `wing.set()`, `intake_motor` line and `claw::down()` in the routines, the `Tune: Lift` routine and `calibratePID` mode 3, with their original line numbers |
| `excerpts/macros-wing.cpp` | `macros.cpp`, `macros.h` | excerpt | the wing piston toggle (Left button) |
| `excerpts/driver-preauton-removed.cpp` | `driver.cpp`, `pre-auton.cpp` | excerpt | intake, color-sort, wing and claw-piston threads and init |

All entries: 2026-09-22.

**Brought back, 2026-10-11:** `Alliance`, `default_alliance` and the alliance picker (the pill, the first-boot RED / BLUE overlay, the SYSTEM "Side" row) are live again, for the toggle macro (B) in `macros.cpp`. The excerpts above still hold them, but the live copies in `config/types.h`, `config/tuning.*` and `selector.*` are now the ones to change. The SORT editor, the COLOR SORT card and the rest of those excerpts are still archived.

**Added 2026-11-16:**

| Archived file | Came from | Kind | Why removed |
|---|---|---|---|
| `custom/src/autons-2026-11-16.cpp` | `custom/src/autons.cpp` (lines 170–808), plus the matching `autons.h` declarations, routine-table rows and `selector.cpp` minimap previews | excerpt (not `git mv`: the live file stayed) | the selector was reset to ten new, empty routine slots. The routines were written before that day's drive-direction flip and ratchet-claw rebuild, so they drive the wrong end first and call a claw API that no longer exists |
