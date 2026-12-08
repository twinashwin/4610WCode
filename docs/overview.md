# 4610W — Complete Codebase Overview

**VEX V5 competition robot code. Team 4610W. C++ / VEXcode.**

> **REBUILD NOTE (2026-09-22).** The robot was rebuilt after this document was written. What changed: a
> 3-motor cascade on ports 5/6/7 with a **rotation sensor on the winch** as the height (no lidar, no PID,
> every move 12 V, anti-backdrive stop at 0 deg); a **two-motor roller claw** (jaw + rollers, 5.5 W motors)
> replacing the pneumatic claw; a **four-motor drive, two blue 6:1 motors per side at 450 rpm**,
> replacing the six-motor mixed-cartridge drive (§1.2 is current); **no intake, no color sorter, no pneumatics**; every other device on
> placeholder port 21; and no wall-reset calls in any routine (the library stays). The following sections
> describe removed hardware and are historical: §1's device table, §19 (cascade), §20 (color sorting),
> §21.1 (intake), §21.2 (claw), §22.4 (sort-policy editor), the cascade parts of §23 and §24, and the
> matching Appendix A/B/C entries. The removed code is under `archive/` with an index in
> `archive/README.md`.
>
> **UPDATE (2026-11-08).** The winch rotation sensor is gone too: the cascade (now four motors, ports
> 18/21/5/2) reads its height from its own motor encoders, the median of each motor's calibrated
> estimate. The README's "Things that will catch you out" has the current details.

---

## 0. About this document

This is a complete, self-contained technical description of the 4610W robot codebase: every
file, every algorithm, every derivation, and the design rationale and failure history behind
each decision.

It is written to be read **without access to the repository**. Every claim is accompanied by
the code it is based on, so nothing needs to be looked up elsewhere. Where a design choice was
made because something previously failed, the failure is recorded with its measured numbers —
that history is the most useful part of the document and is collected again in
[Appendix B](#appendix-b--design-decision-and-failure-log).

**Scale of the system being described:** 61 C++ source files, 15,377 lines, split into a
robot-specific layer (`custom/`) and a reusable motion library.

| Category | Lines | Files |
| --- | ---: | ---: |
| Tuning configuration + device map + shared enums | 2,511 | 5 |
| Motion library (odometry, PID moves, wall resets, MCL) | 2,981 | 12 |
| Path following (trajectory, Ramsete, LTV) | 1,688 | 8 |
| Subsystems (cascade, colorsort, intake, claw, chassis) | 2,067 | 10 |
| Tuners (sysid, sweep, autotune, pidtune) | 2,365 | 8 |
| Application layer (autons, selector, telemetry, driver, macros, pre-auton) | 2,864 | 11 |
| PID class, utilities, public motion API, entry point | 740 | 7 |
| **Total** | **15,859** | **61** |

### Conventions used in this document

- **Math is written in LaTeX.** Display equations use `$$…$$` and render on GitHub.
- **Code is quoted verbatim** from the source with the file it came from named above it.
- Two angle conventions appear throughout and are constantly confused; **§3 defines both**, and
  every later section states which one it is in.
- Units are stated on every quantity. This project works in **inches**, **degrees** (project
  frame) or **radians** (math frame), **seconds**, and **volts**.

---

## Table of contents

1. [The robot](#1--the-robot)
2. [Repository layout and build](#2--repository-layout-and-build)
3. [The two coordinate frames](#3--the-two-coordinate-frames)
4. [Program lifecycle and threading model](#4--program-lifecycle-and-threading-model)
5. [Odometry — where the robot thinks it is](#5--odometry--where-the-robot-thinks-it-is)
6. [The PID controller](#6--the-pid-controller)
7. [Chassis I/O: output shaping, slew, and chaining](#7--chassis-io-output-shaping-slew-and-chaining)
8. [`driveTo` — straight-line motion](#8--driveto--straight-line-motion)
9. [Turning: `turnToAngle`, `swing`, `turnToPoint`, `correctHeading`](#9--turning-turntoangle-swing-turntopoint-correctheading)
10. [`curveCircle` — constant-radius arcs](#10--curvecircle--constant-radius-arcs)
11. [`moveToPoint` and `boomerang` — odometry-driven moves](#11--movetopoint-and-boomerang--odometry-driven-moves)
12. [The stall watchdog](#12--the-stall-watchdog)
13. [Wall resets — snapping the pose off a field wall](#13--wall-resets--snapping-the-pose-off-a-field-wall)
14. [Monte Carlo Localization — continuous pose correction from four walls](#14--monte-carlo-localization--continuous-pose-correction-from-four-walls)
15. [Trajectory generation](#15--trajectory-generation)
16. [The feedforward model and the follower loop](#16--the-feedforward-model-and-the-follower-loop)
17. [Ramsete](#17--ramsete)
18. [LTV — the LQR-based follower](#18--ltv--the-lqr-based-follower)
19. [The cascade lift](#19--the-cascade-lift)
20. [Color sorting](#20--color-sorting)
21. [Intake, claw, and driver chassis control](#21--intake-claw-and-driver-chassis-control)
22. [The selector (the touchscreen UI)](#22--the-selector-the-touchscreen-ui)
23. [Telemetry and scoring](#23--telemetry-and-scoring)
24. [The tuners](#24--the-tuners)
25. [Autonomous routines](#25--autonomous-routines)
26. [The SD card](#26--the-sd-card)
27. [Appendix A — complete constant reference](#appendix-a--complete-constant-reference)
28. [Appendix B — design decision and failure log](#appendix-b--design-decision-and-failure-log)
29. [Appendix C — known issues and documentation drift](#appendix-c--known-issues-and-documentation-drift)
30. [Appendix D — glossary](#appendix-d--glossary)

---

## 1 · The robot

### 1.1 Physical configuration

| Property | Value | Source |
| --- | --- | --- |
| Drivetrain | 4-motor tank, all blue (6:1) cartridges, 450 rpm at the wheel | `config/devices.cpp` |
| Track width | 11.25 in (wheel centre to wheel centre) | `distance_between_wheels` |
| Wheel diameter | 2.75 in | `wheel_distance_in` |
| Drive gearing | 36:48 (motor:wheel) | `wheel_distance_in` |
| Travel per motor revolution | 6.4795 in | computed, see below |
| Tracking wheels | 2 (horizontal + vertical), 2.012 in diameter | `*_tracker_diameter` |
| Field half-size | 70.25 in (centre to wall) | `field_half_size` |
| Free speed | 64.8 in/s (600 rpm × 6.4795 in/rev); `path_max_vel` budgets 40 | `tuning.cpp` notes |

The travel-per-revolution constant is computed rather than typed:

```cpp
// custom/src/config/tuning.cpp
double wheel_distance_in = (36.0 / 48.0) * 2.75 * M_PI;
```

$$
\text{wheel\_distance\_in} = \frac{36}{48} \times 2.75\,\text{in} \times \pi = 0.75 \times 8.6394 = 6.4795\ \text{in/rev}
$$

### 1.2 The drivetrain, and the mixed-cartridge drive it replaced

The rebuilt drive (2026-09-22) is **four motors, two per side, all blue (6:1, 600 rpm) cartridges,
geared 36:48 to 450 rpm at the wheel**:

```cpp
// custom/src/config/devices.cpp
motor left_chassis1  = motor(PORT21, ratio6_1, true);    // placeholder port
motor left_chassis2  = motor(PORT21, ratio6_1, true);    // placeholder port
motor right_chassis1 = motor(PORT21, ratio6_1, false);   // placeholder port
motor right_chassis2 = motor(PORT21, ratio6_1, false);   // placeholder port

motor_group left_chassis  = motor_group(left_chassis1, left_chassis2);
motor_group right_chassis = motor_group(right_chassis1, right_chassis2);
```

Every motor is on the same gearing, so `motor_group.position()` averaged through
`getLeftRotationDegree()` / `getRightRotationDegree()` is on a **true inches scale** via
`wheel_distance_in`, and `driveTo`, `curveCircle`, the path follower's per-side velocity and the
characterization routine all read the groups directly.

**The previous robot was not like this, and it shaped the code.** Each side had three motors, and
the middle one was a green (18:1) cartridge geared up ~2.25× on the same shaft as two blues. Its
encoder turned 2.25× slower per inch, so the group average read about **22% short of true inches**,
and every `driveTo` distance in the old routines was calibrated against that scale — the routines
carried over into `autons.cpp` still carry those numbers, so on this drive they travel about 0.78×
what they used to. Three things in the codebase are the way they are because of that drive:

- **Chassis velocity comes from odometry, not the motors** (§5.3). The original reason was that
  `motor_group.velocity()` averaged two scales; the reason it stays is that tracking wheels measure
  travel over the floor and driven wheels measure themselves.
- **The characterization routine has a knee diagnostic** (§24.1). The green motors free-ran slower
  than the blues and back-drove as a brake above their own free speed, a kink no single $k_V$ can
  describe. The rebuilt drive should show no knee; the report is how you know.
- **The drive PID gains and the feedforward placeholders in `tuning.cpp` were tuned on the old
  drive.** A real inch of error used to reach the distance PID as 0.78 in, and six motors moved the
  robot instead of four. Re-run `TunePidDrive` and `TuneSysId`.

The debug telemetry still prints the group average and a single motor side by side
(`printPosController()`, §22); on this drive they should agree with each other and with `odomY`.

### 1.3 Complete port map

| Device | Port | Type | Notes |
| --- | --- | --- | --- |
| `left_chassis1` | 13 | motor 6:1 | reversed |
| `left_chassis2` | 4 | motor 18:1 | reversed, geared up |
| `left_chassis3` | 8 | motor 6:1 | reversed |
| `right_chassis1` | 18 | motor 6:1 | |
| `right_chassis2` | 6 | motor 18:1 | geared up |
| `right_chassis3` | 7 | motor 6:1 | |
| `left_cascade` | 5 | motor 6:1 | lift |
| `mid_cascade` | 6 | motor 6:1 | lift, reversed |
| `right_cascade` | 7 | motor 6:1 | lift; **`spin(reverse)` = up** on all three |
| `intake_motor` | 1 | motor 6:1 | reversed so positive intakes |
| `inertial_sensor` | 12 | inertial | heading source for everything |
| `horizontal_tracker` | 17 | rotation | odometry, 2.012 in wheel |
| `vertical_tracker` | 19 | rotation | odometry, 2.012 in wheel |
| `front_sensor` | 21 | distance | wall reset |
| `left_sensor` | 21 | distance | wall reset |
| `right_sensor` | 21 | distance | wall reset |
| `back_sensor` | 21 | distance | wall reset |
| `cascade_height_sensor` | 21 | distance | lift height lidar |
| `pin_color` | 2 | optical | reads both ends of a pin |
| `post_flip_sensor` | 21 | distance | gates the intake during a flip |
| `pin_swap` | 3-wire **D** | digital_out | flips a pin around |
| `claw_piston` | 3-wire **F** | digital_out | `true` = open |
| `claw_position` | 3-wire **G** | digital_out | `true` = up |
| `wing` | 3-wire **A** | digital_out | driver-toggled |

Two naming rules are enforced by the code:

1. **`claw_piston` / `claw_position` keep their suffix** because the bare name `claw` is already
   a namespace, and a global at the same scope will not compile.
2. **Never name a namespace `drivetrain`** — it collides with `vex::drivetrain` from the SDK.
   That is why the driving namespace is `chassis`.

### 1.4 Sensor pathologies you must know about

Three sensors on this robot lie in specific, documented ways. Every one of them caused a real
bug before it was handled.

**The cascade height lidar reads ~9999 mm when it sees nothing.** That reads as *very high*, not
*very low*. Several macros once compared the raw millimetre reading against thresholds like `< 15`;
`9999 < 15` was false, their raise loop never ran, and they carried on with the lift still down. The
rule is: **always call `cascade::height()`**, never the sensor — and check `cascade::sensorValid()`
before believing it, because the beam only reaches the bottom ~3 in of travel (§19.2).

**The cascade lidar measures one stage, not the claw.** The lift is telescopic — a stationary
section and three moving stages — and the beam is aimed at the **second** moving stage. Its travel is
proportional to the claw's height, not equal to it, and every height in the code is written in the
sensor's units, so nothing converts.

**It used to range on the wrong stage above ~13 in.** Logged evidence: between two points the lidar
moved 4.97 in while the encoder moved 8.6 in of lift — a ratio of 0.58, exactly half-speed, exactly
what a different stage of a continuously-rigged cascade does. **The mount was rebuilt to hold the
second stage through the whole travel**, which is what let the encoder fusion go. If it regresses,
the height comes back with a wrong *slope* rather than a dropout, and nothing in software is
watching — see §19.7.

**The V5 distance sensors report ~9999 mm on target loss** generally, and are specified only to
about 78 in. `wall_reset_max_range_in = 100.0` rejects anything beyond.

**The four wall sensors sit below the height of a stack of blocks**, so a beam can range on a
stack, a goal or another robot instead of the wall it is aimed at — and the field model both the
wall resets and MCL use is four bare planes with nothing in between. The saving asymmetry is that
an obstruction can only ever make a reading **shorter**, never longer, which is what every defence
in §14.8 is built on.

---

## 2 · Repository layout and build

### 2.1 Directory structure

```
include/                     the motion library's PUBLIC API
  motor-control.h            driveTo / turnToAngle / moveToPoint / boomerang /
                             curveCircle / swing / setPos / resetPosition*
  pid.h                      the PID class every loop uses
  utils.h                    degToRad, radToDeg, getRadius, deadband
  vex.h                      SDK header + config/devices.h + waitUntil/repeat macros
src/
  main.cpp                   competition template: 3 callbacks
  pid.cpp                    PID implementation
  utils.cpp                  math helpers

custom/
  include/
    robot.h                  the three entry points, and a map of everything else
    config/
      devices.h              every device -- the port map
      tuning.h               every tunable number (declarations)
      types.h                shared enums: Alliance, Routine, PieceColor, PinType,
                             Follower, PinPolicy
    motion/
      internal.h             motion library internals (not for outside use)
      mcl.h                  Monte Carlo Localization -- the public enable/seed API
      replay.h               the localization black box: MCL/odometry inputs to SD
    subsystems/
      cascade.h  intake.h  claw.h  colorsort.h  chassis.h
    path/
      trajectory.h  ramsete.h  ltv.h  follower.h
    tuner/
      sysid.h  sweep.h  autotune.h  pidtune.h
    macros.h  autons.h  selector.h  telemetry.h
    sdcard.h               buffered append-only writer + run numbering (SD)
    sdimage.h              BMP -> screen pixels, for brain-screen artwork
  src/
    config/devices.cpp       constructs every device -- THE port map
    config/tuning.cpp        EVERY tunable number, with units and tuning notes
    motion/
      chassis-io.cpp         motor commands, encoders, output scaling, slew
      odometry.cpp           the four pose trackers, setPos, chassis velocity
      drive.cpp              driveTo
      turn.cpp               turnToAngle, swing, turnToPoint, swingToPoint,
                             correctHeading
      curve.cpp              curveCircle
      point.cpp              moveToPoint, boomerang
      stall.cpp              the stall watchdog
      field-model.cpp        the four-wall ray-cast + sensor table, shared below
      wall-reset.cpp         resetPosition* -- snapping the pose off a wall
      mcl.cpp                the particle filter -- continuous pose correction
      replay.cpp             the SD capture format the offline replay reads
    path/                    trajectory.cpp  ramsete.cpp  ltv.cpp  follower.cpp
    subsystems/              cascade.cpp  intake.cpp  claw.cpp  colorsort.cpp  chassis.cpp
    tuner/                   sysid.cpp  sweep.cpp  autotune.cpp  pidtune.cpp
    autons.cpp  driver.cpp  pre-auton.cpp  macros.cpp  selector.cpp  telemetry.cpp
    sdcard.cpp  sdimage.cpp

docs/
  overview.md         this document
  pid-tuning.md       retuning the four PID loops
  ltv-tuning.md       the LTV follower and its automated tuner
  curve-circle.md     curveCircle geometry and sign conventions
  auton-archive.md    retired auton routes, kept for their coordinates
  sd-card.md          the SD card: replay captures, sysid captures, artwork
  ltv-reference.py    off-robot verification of the LTV solver

tools/                       OFF-ROBOT analysis of SD captures. Plain Python, no
                             numpy -- the machine that runs these is whatever
                             laptop is at the competition.
  replay-mcl.py       re-run a logged MCL/odometry run with different parameters
  fit-sysid.py        re-fit kS/kV/kA from the characterization samples
```

The organising principle is stated in the README: `custom/` is everything about *this* robot
(ports, tuning, subsystems, driver controls, routines) and is where work happens; the motion
library is not robot-specific and normally should not be edited — but **every number it works
against lives in `config/tuning.cpp`**, which is.

### 2.2 The include chain

There is one deliberate, load-bearing include chain that makes devices and tuning constants
globally visible without any file including anything:

```
vex.h  ──includes──▶  config/devices.h  ──includes──▶  config/tuning.h  ──includes──▶  config/types.h
```

`config/devices.h` also carries `using namespace vex;`, which is what lets the rest of the code
write `motor`, `thread`, `msec`, `fwd` unqualified. `config/types.h` deliberately **includes
nothing at all** — that is what makes it safe for anything to include.

### 2.3 Build

```sh
make T="$HOME/Library/Application Support/Code/User/globalStorage/vexrobotics.vexcode/sdk/cpp/V5/V5_20240802_15_00_00"
```

The makefile globs `src/*.cpp`, `src/*/*.cpp`, `custom/src/*.cpp`, `custom/src/*/*.cpp`, so a new
file in an existing directory needs no makefile edit. **A successful build produces zero
warnings** — a warning is treated as a defect.

### 2.4 Memory discipline

The project **allocates nothing dynamically anywhere**. Two static allocations dominate:

- `path::Trajectory the_buffer` — 512 samples × 32 bytes = **16 KB in `.bss`**. It is file-static
  rather than a local because a VEX thread stack is nowhere near 16 KB; a `Trajectory` on the
  stack silently corrupts whatever is below it. A `static_assert` guards the size:
  ```cpp
  static_assert(sizeof(Trajectory) < 20000, "Trajectory too large for .bss budget");
  ```
- `path::Row table_rows[41]` — the LTV gain table, 41 rows × 24 bytes ≈ 1 KB.

`Sample` uses `float`, not `double`, purely for that budget: 512 samples is 16 KB as floats and
32 KB as doubles. Nothing there needs the precision — odometry underneath is good to maybe 0.1 in.
This is contrasted explicitly with `tuner::Regression`, which **must** be `double` (§24.1).

---

## 3 · The two coordinate frames

This is the section to read before any other. **Two angle conventions coexist in this codebase,
and confusing them produces controllers that are stable turning one way and divergent turning the
other** — which passes a straight-line test and then leaves the field on the first curve.

### 3.1 The project frame (compass)

Everything outside `path::` uses a **compass** convention:

| Quantity | Convention |
| --- | --- |
| Origin | Centre of the field |
| $+X$ | To the right |
| $+Y$ | Toward the far side |
| Heading $h$ | **Degrees**, $0 = +Y$, **clockwise positive** |
| Forward unit vector | $(\sin h,\ \cos h)$ |
| Right-hand normal | $(\cos h,\ -\sin h)$ |
| Bearing to a point | $\operatorname{atan2}(\Delta x,\ \Delta y)$ — note the **argument order** |

So heading 90 faces $+X$, heading 180 faces $-Y$, heading $-90$ (or 270) faces $-X$. The field is
140.5 in across, so coordinates run roughly $\pm 70.25$ in on each axis.

This is why, throughout the odometry and motion code, **$x$ picks up the sine and $y$ the cosine**:

```cpp
// custom/src/motion/odometry.cpp -- trackNoOdomWheel()
x_pos += polar_radius_in * sin(polar_angle_rad);
y_pos += polar_radius_in * cos(polar_angle_rad);
```

and why bearings are `atan2(dx, dy)` rather than the usual `atan2(dy, dx)`:

```cpp
// custom/src/motion/turn.cpp -- turnToPoint()
double turn_angle = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
```

### 3.2 The math frame

Everything inside `namespace path` uses the **standard math** convention: **radians**, $0 = +X$,
**counter-clockwise positive**. This is not a stylistic choice. The reasoning, from
`path/trajectory.h`:

> Every published Ramsete derivation assumes … a standard MATH frame. Rather than re-derive
> Ramsete in compass form (one sign error there gives a controller that is stable turning one way
> and divergent turning the other — it passes a straight-line test and then leaves the field on
> the first curve), everything inside `path::` works in the math frame and the conversion happens
> at the boundary.

### 3.3 The conversion, and why it is an involution

Forward directions must agree between the two frames. The compass forward vector is
$(\sin h, \cos h)$; the math forward vector is $(\cos\theta, \sin\theta)$. Equating them:

$$
\cos\theta = \sin h, \qquad \sin\theta = \cos h
\quad\Longrightarrow\quad
\boxed{\ \theta = 90^\circ - h\ }
$$

This map is an **involution** — applying it twice returns the original — so *the same formula
converts both ways and there is no wrong direction to apply it*:

```cpp
// custom/include/path/trajectory.h
inline double compassToMath(double h_deg)  { return degToRad(90.0 - h_deg); }
inline double mathToCompass(double th_rad) { return 90.0 - radToDeg(th_rad); }
```

Being a **reflection**, it flips the sign of every *angular* quantity but leaves *positions*
untouched. Hence:

```cpp
inline double omegaToCompass(double w_rad_s) { return -radToDeg(w_rad_s); }
inline double omegaToMath(double w_deg_s)    { return -degToRad(w_deg_s); }
```

and `x_pos` / `y_pos` are used **raw** throughout `path::` with no conversion at all.

### 3.4 Curvature needs no conversion

A subtle and important point, documented in `trajectory.h`:

> Curvature likewise needs no conversion: $(x, y) = (\text{right}, \text{far})$ is already a
> right-handed pair, so $\kappa = (x'y'' - y'x'')/(x'^2+y'^2)^{3/2}$ computed in the project's own
> coordinates is already math-frame, CCW-positive curvature. **Only the HEADING was ever
> mirrored.**

### 3.5 Angle wrapping — two different operations

These are **not** the same and are used in different places.

**`normalizeTarget(angle)`** wraps a target to within ±180° **of the current inertial reading**.
It is used on PID targets so a turn always takes the short way round:

```cpp
// custom/src/motion/chassis-io.cpp
double normalizeTarget(double angle) {
  if (angle - getInertialHeading() > 180) {
    while (angle - getInertialHeading() > 180) angle -= 360;
  } else if (angle - getInertialHeading() < -180) {
    while (angle - getInertialHeading() < -180) angle += 360;
  }
  return angle;
}
```

**`wrapPi(a)`** wraps a value to $(-\pi, \pi]$. It belongs on an angular **error**, never on a pose:

```cpp
// custom/include/path/trajectory.h
inline double wrapPi(double a) {
  while (a >  M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
```

> This belongs on an angular ERROR, never on a pose: `getInertialHeading()` is deliberately
> unwrapped and wrapping it would break every heading PID in the project.

**A signed delta between two angles is a third operation**, and `boomerang()` does it by hand
because `normalizeTarget()` wraps against the inertial rather than against the other angle:

```cpp
// custom/src/motion/point.cpp
double head_delta = normalizeTarget(a) - blended_head;
while(head_delta > 180)  { head_delta -= 360; }
while(head_delta < -180) { head_delta += 360; }
```

### 3.6 Heading is `rotation()`, not `heading()`

```cpp
// custom/src/motion/chassis-io.cpp
double getInertialHeading() {
  return inertial_sensor.rotation(degrees);
}
```

The library steers by `inertial_sensor.rotation()` — a **free-running accumulator that does not
wrap at 360**. Consequences:

- `setHeading()` does **not** reset it. Use `setPos()` (which calls `setRotation()` internally)
  or `setRotation()` directly.
- This has bitten the codebase before: `trackingTest()` and `calibratePID()` once called
  `setHeading()`, which moves a *different* accumulator, so the heading never actually zeroed.
- `curveCircle` exploits the non-wrapping: an arc past a half-circle is simply a further target,
  and a delta over 360° is a legitimate multi-turn arc.

---

## 4 · Program lifecycle and threading model

### 4.1 The three entry points

`src/main.cpp` is the stock VEXcode competition template and does nothing but forward:

```cpp
// src/main.cpp
competition Competition;

void pre_auton(void)   { runPreAutonomous(); }
void autonomous(void)  { runAutonomous();    }
void usercontrol(void) { runDriver();        }

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  pre_auton();
  while (true) { wait(100, msec); }   // prevent main from exiting
}
```

The three implementations are declared in `custom/include/robot.h` and live in `pre-auton.cpp`,
`autons.cpp`, and `driver.cpp`.

```
power on  ──▶  runPreAutonomous()          pre-auton.cpp
                 vexcodeInit
                 colorsort::init()          LED on, piston retracted
                 claw::down()
                 cascade::start()           move worker; samples the height
                 path::ltvBuildTable()      Riccati solve, ~ms, off the clock
                 inertial calibrate + wait
                 chassis::startTracking()   spawns THE odometry thread
                 selector::start()          spawns the touchscreen UI thread
                 colorsort::setAlliance(...)
                 rumble  →  RETURN
                        │
                        ▼
              (operator taps alliance, then routine)
                        │
match start ──▶ runAutonomous()             autons.cpp
                 startTracking (no-op)
                 cascade::start()           move worker thread
                 spawn correctHeading()     if heading_correction
                 autons::run(selector::routine())
                 report elapsed time on the controller screen
                        │
                        ▼
driver period ─▶ runDriver()                driver.cpp
                 heading_correction = false  → ends the heading-hold thread
                 setPos(driver_start_*)
                 spawn 6 behaviour threads + colorsort's 4
                 loop forever on chassis::arcadeTick()
```

**`runPreAutonomous()` must return** or the competition tasks never start. Anything continuous is
started as a thread, never looped there. This was a real defect once: the old debug screen
used to block forever, so pre-auton never returned and the screen kept redrawing straight through
autonomous and driver control.

### 4.2 The `static thread` idiom

Almost every thread in this project is spawned like this:

```cpp
// custom/src/subsystems/chassis.cpp
void startTracking() {
  if (using_horizontal_tracker && using_vertical_tracker) {
    static thread odom = thread(trackXYOdomWheel);
  } else if (using_horizontal_tracker) {
    static thread odom = thread(trackXOdomWheel);
  } ...
}
```

A function-local `static` initializes **exactly once**, so the first call wins and every later
call is a no-op. This is what makes `startTracking()`, `cascade::start()`, `colorsort::start()`,
`selector::start()` and `telemetry::startCascadeLog()` all safe to call from several places —
`runPreAutonomous`, `runAutonomous` *and* `runDriver` each call several of them as a safety net
in case an earlier phase was skipped.

### 4.3 Complete thread inventory

| Thread | Spawned by | Period | Purpose |
| --- | --- | --- | --- |
| `trackXYOdomWheel` (or the 3 alternates) | `chassis::startTracking()` | 10 ms | integrate the pose; **exactly one ever runs** |
| `correctHeading` | `runAutonomous()` | 10 ms | hold `correct_angle` when nothing owns the chassis |
| `mcl::mclTask` | `mcl::setEnabled(true)` | **40 ms** | the particle filter (§14); idles cheaply while disabled |
| `cascade::pidTask` | `cascade::start()` | 10 ms | the lift's move worker (bang-bang, or the height PID) |
| `intake::loadTask` | first `loadUntilPiece()` | 10 ms | non-blocking auto-load |
| `colorsort::sortTask` | `colorsort::start()` | 10 ms | identify and flip pins |
| `colorsort::timerTask` | `colorsort::start()` | 10 ms | ticks the sort clock |
| `colorsort::watchdogTask` | `colorsort::start()` | 10 ms | retract the swap piston when idle |
| `colorsort::monitorTask` | `colorsort::start()` | 5 ms | read-only console trace of every crossing |
| `cascade::manualControl` | `runDriver()` | 10 ms | L1/L2 |
| `intake::manualControl` | `runDriver()` | 10 ms | R1/Y/Down |
| `claw::grabControl` | `runDriver()` | 10 ms | R2 |
| `claw::positionControl` | `runDriver()` | 10 ms | B |
| `macros::wingToggle` | `runDriver()` | 10 ms | Left |
| `macros::printPoint` | `runDriver()` | 10 ms | X |
| `telemetry::cascadeLogTask` | `startCascadeLog()` | 50 ms | CSV lift trace, `debug` only |
| `selector::uiTask` | `selector::start()` | 40 ms | the tabbed touchscreen UI (auton / devices / system / debug tabs), always on |

**Every loop waits.** `macros.cpp` carries the warning explicitly:

> A `while(1)` with no wait pins a task at 100% CPU and starves the other threads `driver.cpp`
> spawns — **that was a real defect in this file, not a hypothetical one.**

The claw's two watch loops are deliberately **separate threads**: each blocks while its button is
held (they fire on release, so a held button cannot retrigger), and one combined loop would mean
holding R2 froze B.

### 4.4 Loop-time contention — why it matters to the control math

All of these threads share one core. The 10 ms tick is *10 ms on average and something else in
particular*. This is not a footnote; it drove two significant design decisions:

1. **The PID normalizes its measured interval** rather than differencing per tick (§6.2), because
   differencing without dividing by the interval turns every scheduling hiccup into a spike on the
   D term.
2. **Odometry divides by the measured interval, not a nominal 10 ms** (§5.3): a nominal tick that
   actually took 12 ms would report a speed 20% low. The comment is explicit that the dominant
   error is *loop jitter*, not encoder quantisation — a 0.088° rotation-sensor count is 0.0015 in
   on a 2.012 in wheel, i.e. 0.15 in/s, which is nothing.

3. **MCL runs at 40 ms, not 10** (§14.13). It is by far the heaviest thing on the core — 800
   ray-casts and 800 `exp` calls per update — and it is deliberately kept off the 10 ms grid
   everything else shares. Its log carries an `update_ms` column precisely so that budget can be
   checked rather than assumed.

Two throttles exist purely to reduce that jitter:

- the turn functions draw their heading graph one tick in `graph_draw_stride` (3);
- the motion log prints one tick in 5, i.e. 20 Hz out of a 100 Hz loop.

Both are now belt-and-braces rather than necessary, since the PID normalizes — but they are kept.

### 4.5 Global shared state

The motion library carries a small amount of genuinely global mutable state, declared in
`include/motor-control.h` and defined in `motion/chassis-io.cpp` and `motion/odometry.cpp`:

```cpp
extern bool   is_turning;                    // a motion function owns the chassis
extern double x_pos, y_pos;                  // the pose, inches, field frame
extern double correct_angle;                 // the heading moves steer against, degrees
extern double robot_vel_in_s;                // SIGNED body-forward velocity
extern double robot_omega_deg_s;             // CW-positive turn rate
extern double prev_left_output, prev_right_output;   // last volts, carried ACROSS calls
```

Three of these have non-obvious semantics worth stating precisely:

- **`is_turning`** is true while *any* motion primitive owns the chassis. `correctHeading()` reads
  it to stay off the motors.
- **`correct_angle`** is the heading every movement steers against. Each movement writes where it
  believes it finished; the next one picks it up. Two moves deliberately refuse to claim a heading
  they did not reach — see §11.4.
- **`prev_left_output` / `prev_right_output`** persist *across* motion calls. That persistence is
  the entire mechanism behind an `exit = false` hand-off: the next movement picks up from the
  voltage this one left behind instead of restarting from zero.

`robot_vel_in_s` is **signed** along the robot's forward axis (backing up reads negative), which
matters because the feedforward's $\operatorname{sgn}(v)$ term would otherwise push $k_S$ the
wrong way. Both velocities are zeroed by `setPos()`, because a pose override makes the
pre-override deltas meaningless.
---

## 5 · Odometry — where the robot thinks it is

**File:** `custom/src/motion/odometry.cpp` (461 lines)

Odometry maintains `x_pos`, `y_pos` (inches, field frame) by integrating sensor deltas every
10 ms. Heading is **not** integrated — it is read directly from the inertial sensor, which is
the single best sensor on the robot and needs no dead reckoning.

Four tracker threads exist, one per combination of tracking wheels that might be installed.
**Exactly one ever runs**, chosen at startup:

```cpp
// custom/src/subsystems/chassis.cpp
if (using_horizontal_tracker && using_vertical_tracker)  static thread odom = thread(trackXYOdomWheel);
else if (using_horizontal_tracker)                       static thread odom = thread(trackXOdomWheel);
else if (using_vertical_tracker)                         static thread odom = thread(trackYOdomWheel);
else                                                     static thread odom = thread(trackNoOdomWheel);
```

Both flags are currently `true`, so **`trackXYOdomWheel` is the live one**.

### 5.1 The arc-integration model

The core assumption is that within one 10 ms tick the robot follows an **arc of constant
curvature**. This is far better than assuming a straight line: at 48 in/s and 100 Hz the robot
covers about half an inch per tick, and during a turn the chord and the arc differ measurably.

**Step 1 — a wheel's arc radius.** During the tick the robot rotates by $\Delta\theta$ about some
instantaneous centre of rotation (ICR). Any point rigidly attached to the robot at signed lateral
distance $\rho$ from the ICR sweeps an arc of length

$$
\Delta d = \rho\,\Delta\theta \quad\Longrightarrow\quad \rho = \frac{\Delta d}{\Delta\theta}
$$

So a tracking wheel that measured $\Delta d$ inches of travel while the robot turned
$\Delta\theta$ radians tells you its own radius from the ICR, for free.

**Step 2 — from radius to chord.** What the pose integrator needs is not the arc length but the
straight-line **chord** from where the point started to where it ended. For an arc of radius
$\rho$ subtending $\Delta\theta$, the chord has length

$$
c = 2\rho\sin\!\left(\frac{\Delta\theta}{2}\right)
$$

and is directed at $\Delta\theta/2$ from the initial heading — i.e. it lies exactly along the
**mid-tick heading**. That last fact is what makes the whole scheme work with a single rotation
at the end.

**Step 3 — transferring to the robot centre.** A tracking wheel is not at the robot's centre.
If the wheel sits at signed offset $s$ from the centre, measured along the perpendicular to its
own direction of travel, then the centre's radius from the ICR is $\rho_c = \rho + s$, and

$$
\boxed{\ \Delta_{\text{local}} = 2\sin\!\left(\frac{\Delta\theta}{2}\right)\left(\frac{\Delta d}{\Delta\theta} + s\right)\ }
$$

This is the formula that appears, in one form or another, in all four trackers. In code:

```cpp
// custom/src/motion/odometry.cpp -- trackXYOdomWheel()
double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
delta_local_x_in = sin_multiplier * ((delta_horizontal_in / delta_heading_rad) + horizontal_tracker_dist_from_center);
delta_local_y_in = sin_multiplier * ((delta_vertical_in   / delta_heading_rad) + vertical_tracker_dist_from_center);
```

with the offsets defined as:

| Constant | Value | Meaning |
| --- | --- | --- |
| `horizontal_tracker_dist_from_center` | 3.0 in | **+ = the wheel is behind centre** |
| `vertical_tracker_dist_from_center` | 0.0 in | **+ = the wheel is right of centre** |

The horizontal tracker's 3-inch offset is why it matters: mounted 3 in behind the centre, a pure
rotation of $\Delta\theta$ drags it sideways by $2\sin(\Delta\theta/2)\times 3$ inches, and
without the $+s$ term the robot would report translating sideways every time it turned.

**Step 4 — the small-angle escape hatch.** The formula divides by $\Delta\theta$. As
$\Delta\theta\to0$ the limit is well-behaved,

$$
\lim_{\Delta\theta\to0} 2\sin\!\left(\tfrac{\Delta\theta}{2}\right)\left(\tfrac{\Delta d}{\Delta\theta}+s\right) = \Delta d
$$

but the floating-point evaluation is not. So the code branches:

```cpp
if (fabs(delta_heading_rad) < odom_heading_epsilon_rad) {   // 1e-6
  delta_local_x_in = delta_horizontal_in;
  delta_local_y_in = delta_vertical_in;
} else {
  // the arc formula above
}
```

`odom_heading_epsilon_rad = 1e-6` rad ≈ $5.7\times10^{-5}$ degrees — far below inertial noise, so
in practice the arc branch runs essentially always.

**Step 5 — encoder counts to inches.** A rotation sensor reports degrees; the tracking wheel
converts:

$$
\Delta d = \frac{\Delta(\text{sensor degrees})}{360} \times \pi D
$$

```cpp
double delta_horizontal_in = (horizontal_pos_deg - prev_horizontal_pos_deg) * horizontal_tracker_diameter * M_PI / 360.0;
double delta_vertical_in   = (vertical_pos_deg   - prev_vertical_pos_deg)   * vertical_tracker_diameter   * M_PI / 360.0;
```

Both diameters are `2.012` in. A wrong diameter scales odometry **linearly** — if the pose drifts
by a constant percentage over a long drive, this is the number to re-measure.

**Step 6 — rotating the local step into the field frame.** The local displacement
$(\Delta x_\ell, \Delta y_\ell)$ is expressed in polar form and then rotated by the **mid-tick
heading**:

```cpp
if (fabs(delta_local_x_in) < odom_min_delta_in && fabs(delta_local_y_in) < odom_min_delta_in) {
  local_polar_angle_rad = 0;                                   // atan2(0,0) is undefined
} else {
  local_polar_angle_rad = atan2(delta_local_y_in, delta_local_x_in);
}
double polar_radius_in = sqrt(pow(delta_local_x_in, 2) + pow(delta_local_y_in, 2));
double polar_angle_rad = local_polar_angle_rad - heading_rad - (delta_heading_rad / 2);

x_pos += polar_radius_in * cos(polar_angle_rad);
y_pos += polar_radius_in * sin(polar_angle_rad);
```

This looks like it has $\sin$ and $\cos$ swapped relative to §3.1, and it does not. Here is the
derivation.

Write $r = \lVert(\Delta x_\ell, \Delta y_\ell)\rVert$ and $\varphi = \operatorname{atan2}(\Delta y_\ell, \Delta x_\ell)$, so
$\Delta x_\ell = r\cos\varphi$ and $\Delta y_\ell = r\sin\varphi$. In the project's compass frame at
heading $h$, the body axes map to the field as

$$
\hat{y}_{\text{body}} = (\sin h,\ \cos h), \qquad \hat{x}_{\text{body}} = (\cos h,\ -\sin h)
$$

so the field-frame displacement is

$$
\begin{aligned}
\Delta X &= \Delta x_\ell \cos h + \Delta y_\ell \sin h = r(\cos\varphi\cos h + \sin\varphi\sin h) = r\cos(\varphi - h)\\
\Delta Y &= -\Delta x_\ell \sin h + \Delta y_\ell \cos h = r(-\cos\varphi\sin h + \sin\varphi\cos h) = r\sin(\varphi - h)
\end{aligned}
$$

which is exactly `x_pos += r*cos(φ − h)`, `y_pos += r*sin(φ − h)`. The code uses
$h = \text{heading} - \Delta\theta/2$, and since `heading_rad` is the **new** heading,

$$
h_{\text{mid}} = \theta_{\text{new}} - \tfrac{\Delta\theta}{2} = \theta_{\text{prev}} + \tfrac{\Delta\theta}{2}
$$

— the mid-tick heading, which is the direction the chord actually points. ✔

**Sanity check against the simpler tracker.** `trackNoOdomWheel` has no lateral measurement, so
$\Delta x_\ell = 0$, giving $\varphi = \pi/2$, and the general form collapses to

$$
\Delta X = r\cos(\tfrac{\pi}{2} - h) = r\sin h, \qquad \Delta Y = r\sin(\tfrac{\pi}{2} - h) = r\cos h
$$

which is precisely what that tracker writes:

```cpp
// custom/src/motion/odometry.cpp -- trackNoOdomWheel()
double polar_angle_rad = prev_heading_rad + delta_heading_rad / 2.0;
x_pos += polar_radius_in * sin(polar_angle_rad);
y_pos += polar_radius_in * cos(polar_angle_rad);
```

The two forms agree, which is the check that the frame convention is applied consistently. (It is
*not* applied consistently in `trackYOdomWheel` — see §5.6.)

### 5.2 The four trackers compared

| Tracker | Sources of $\Delta x_\ell$ | Sources of $\Delta y_\ell$ | Status |
| --- | --- | --- | --- |
| `trackXYOdomWheel` | horizontal tracker | vertical tracker | **LIVE** |
| `trackXOdomWheel` | horizontal tracker | drive encoders (both sides averaged) | dormant |
| `trackYOdomWheel` | none | vertical tracker | dormant, **has a known bug** |
| `trackNoOdomWheel` | none | drive encoders | dormant |

The drive-encoder variants compute forward travel from both sides:

```cpp
double delta_left_in  = (left_deg  - prev_left_deg)  * wheel_distance_in / 360.0;
double delta_right_in = (right_deg - prev_right_deg) * wheel_distance_in / 360.0;
...
double delta_local_y_left_in  = sin_multiplier * (delta_left_in  / delta_heading_rad + distance_between_wheels / 2.0);
double delta_local_y_right_in = sin_multiplier * (delta_right_in / delta_heading_rad + distance_between_wheels / 2.0);
delta_local_y_in = (delta_local_y_left_in + delta_local_y_right_in) / 2.0;
```

### 5.3 Velocity estimation

Nothing in this project had a velocity until the path follower needed one, and the obvious source
was rejected — a driven wheel measures itself rather than the floor, and on the previous
mixed-cartridge drive `left_chassis.velocity()` also averaged two different scales (§1.2). The
odometry loop, however, already computes the body-frame forward step and the heading step every
tick, and **velocity is those same two numbers divided by time**:

```cpp
// custom/src/motion/odometry.cpp
static void updateVelocity(double delta_fwd_in, double delta_heading_rad) {
  double now_msec = Brain.timer(msec);
  double vel_dt = (now_msec - prev_vel_t_msec) / 1000.0;
  if (vel_dt <= vel_min_dt_s) return;         // 0.002 s -- clock hasn't ticked

  double raw_v = delta_fwd_in / vel_dt;
  double raw_w = radToDeg(delta_heading_rad) / vel_dt;

  robot_vel_in_s    += vel_filter_alpha * (raw_v - robot_vel_in_s);
  robot_omega_deg_s += vel_filter_alpha * (raw_w - robot_omega_deg_s);
  prev_vel_t_msec = now_msec;
}
```

Three decisions worth stating:

**(a) It divides by the MEASURED interval.** The comment is explicit about why: the dominant error
is not encoder quantisation (a 0.088° rotation-sensor count is 0.0015 in on a 2.012 in wheel, i.e.
0.15 in/s — nothing) but **loop jitter**. A nominal 10 ms tick that actually took 12 ms would
report a speed 20% low.

**(b) It is a first-order IIR filter.** The recurrence

$$
v_k = v_{k-1} + \alpha\,(v_{\text{raw}} - v_{k-1}) = (1-\alpha)v_{k-1} + \alpha\,v_{\text{raw}}
$$

is a one-pole low-pass. At $\alpha = 0.30$ running at 100 Hz, the effective time constant is

$$
\tau = \frac{T}{\alpha} \approx \frac{0.010}{0.30} \approx 33\ \text{ms}
$$

(the tuning file quotes ≈28 ms, from $\tau = -T/\ln(1-\alpha) = 0.010/0.357 = 28$ ms — the exact
form). The guidance in `tuning.cpp`: above ~0.5 there is no filtering left; below ~0.15 the lag
starts showing up as a $k_A$ fit that is too large.

**(c) `delta_fwd_in` must be SIGNED.** The header warns: pass the local-Y component, not
`hypot()`, or reversing reads as driving forward and the feedforward's $\operatorname{sgn}(v)$
term pushes $k_S$ the wrong way.

That 28 ms lag has a real downstream consequence: the wall-reset motion gate has to **wait** for
the filtered velocity to catch up with the robot's real stop (§13.3).

### 5.4 `setPos` — the pose-override protocol

`setPos(x, y, theta)` does **not** write `x_pos`/`y_pos` directly. It posts a request that the
running odom thread picks up:

```cpp
// custom/src/motion/odometry.cpp
void setPos(double x, double y, double theta) {
  odom_set_x = x;  odom_set_y = y;  odom_set_theta = theta;
  odom_set_pending = true;

  double start = Brain.timer(msec);
  while (odom_set_pending && Brain.timer(msec) - start < odom_request_timeout_msec) {  // 60 ms
    wait(5, msec);
  }
  if (odom_set_pending) {                    // nothing consumed it -- no tracker running
    inertial_sensor.setRotation(theta, degrees);
    correct_angle = theta;
    x_pos = x;  y_pos = y;
    odom_set_pending = false;
  }
}
```

and every tracker handles it at the top of its loop:

```cpp
if (odom_set_pending) {
  inertial_sensor.setRotation(odom_set_theta, degrees);
  correct_angle = odom_set_theta;
  x_pos = odom_set_x;   y_pos = odom_set_y;
  prev_heading_rad = degToRad(getInertialHeading());     // re-seed from the NEW state
  prev_horizontal_pos_deg = horizontal_tracker.position(degrees);
  prev_vertical_pos_deg   = vertical_tracker.position(degrees);
  resetVelocity();
  odom_set_pending = false;
  wait(motion_tick_msec, msec);
  continue;
}
```

**Why the indirection matters.** Writing the pose directly leaves the tracker's `prev_heading_rad`
holding the *old* heading. On its next iteration it computes a huge $\Delta\theta$, and because
the tracker offsets are non-zero the arc formula converts that phantom rotation into a phantom
**translation**. Handing the request to the loop lets it apply the change and re-seed its own
`prev_*` state in the same iteration, so that iteration integrates exactly zero.

`resetVelocity()` is called because a pose override makes the deltas either side of it describe
nothing the robot did; carrying the old velocity across would leave the feedforward commanding
volts for a motion that is not happening.

Note also that `setPos` uses **`setRotation`, not `setHeading`** — see §3.6.

### 5.5 The pose-*correction* protocol (wall resets, and MCL)

A wall reset is **not** a `setPos()`. It nudges **one axis** and leaves the heading, the encoders
and the velocity estimate alone, so it must not go through `odom_set_pending` — that path
re-seeds the trackers and zeroes the velocity, which is exactly the wrong thing to do to a move
that is still running.

There are **two** such channels, structurally identical and deliberately separate:

```cpp
// custom/include/motion/internal.h
extern bool pose_fix_pending;                 // posted by wall-reset.cpp (§13.11)
extern double pose_fix_dx, pose_fix_dy;

extern bool mcl_fix_pending;                  // posted by mcl.cpp (§14.11)
extern double mcl_fix_dx, mcl_fix_dy;
```

```cpp
// custom/src/motion/odometry.cpp -- called once per iteration by every tracker
static void applyPendingPoseFix() {
  if (motion::pose_fix_pending) {
    x_pos += motion::pose_fix_dx;
    y_pos += motion::pose_fix_dy;
    motion::pose_fix_dx = 0;
    motion::pose_fix_dy = 0;
    motion::pose_fix_pending = false;
  }
  if (motion::mcl_fix_pending) {
    x_pos += motion::mcl_fix_dx;
    y_pos += motion::mcl_fix_dy;
    motion::mcl_fix_dx = 0;
    motion::mcl_fix_dy = 0;
    motion::mcl_fix_pending = false;
  }
}
```

Either is posted as a **delta rather than an absolute position** on purpose: a wall reset spends a
few milliseconds sampling, and MCL a few milliseconds computing, and anything the odom loop
integrates in that window is real motion that an absolute write would throw away.

Because the fix is pure translation, unlike `odom_set_pending` there is nothing to re-seed — a
position offset does not change any encoder or heading delta.

**Why two channels and not one flag.** A wall reset *blocks* on its flag until a tracker consumes
it (§13.11), while MCL posts every 40 ms. Sharing one flag would let MCL overwrite a reset's
`dx`/`dy` in the window before the odom loop picked it up — and the old `skills1()` genuinely called both.
The separation also gives MCL something the shared flag could not: a **consumption receipt**. MCL
must subtract its own corrections back out of the odometry delta or it would mistake them for
robot motion and chase itself, and the cleared flag is what tells it the correction has landed
(§14.6).

### 5.6 The documented bug in `trackYOdomWheel`

The file carries this warning verbatim:

> ```
> ** KNOWN BUG, DELIBERATELY NOT FIXED -- X AND Y ARE SWAPPED IN THIS LOOP. **
> ```

```cpp
// custom/src/motion/odometry.cpp -- trackYOdomWheel(), lines 451-452
x_pos += polar_radius_in * cos(polar_angle_rad);
y_pos += polar_radius_in * sin(polar_angle_rad);
```

Every other tracker, and the frame convention, require the opposite for a `polar_angle` that is a
mid-tick **heading**: `x += r*sin`, `y += r*cos`. As written, this tracker's pose is **mirrored
about the 45° line** — drive straight ahead on heading 0 and it reports motion along $+X$ instead
of $+Y$.

It is dormant: `startTracking()` only selects it when `using_vertical_tracker` is true **and**
`using_horizontal_tracker` is false, and both are currently true. The comment records that fixing
it is a two-character change, left alone because nothing exercises it and the change was not
authorized. **If `using_horizontal_tracker` is ever set false, fix this first.**

A second, undocumented sign issue in the two drive-encoder trackers is analysed in
[Appendix C](#appendix-c--known-issues-and-documentation-drift); it is also dormant.

---

## 6 · The PID controller

**Files:** `include/pid.h` (175 lines), `src/pid.cpp` (267 lines)

One class serves every closed loop on the robot: the distance PID, the heading PID that rides
inside every straight move, the turn PID, and the cascade lift's height PID.

### 6.1 The five things that make this PID unusual

Before any equations, these are the five behaviours that surprise people, all documented at the
top of `pid.h`:

1. **`ki` and `kd` are per *nominal tick*, not per second.** The loop measures its real interval
   and normalizes to `pid_nominal_tick_s` (10 ms) rather than expressing gains in SI.
2. **The derivative is taken on the *measurement*, not the error.**
3. **Arrival is decided on the *error rate*** in error-units/second, and is therefore
   **independent of `kd`**.
4. **`setIntegralMax(0)` means NO INTEGRAL AT ALL.** It used to mean the opposite
   ("accumulate without limit").
5. **The integral is thrown away constantly, on purpose** — outside its range, on a sign change,
   and inside the small tolerance.

### 6.2 Timing normalization

```cpp
// src/pid.cpp -- update()
double now_msec = Brain.timer(msec);
double dt = (now_msec - prev_update_msec) / 1000.0;

current_error = target - input;

if (first_time) {
  first_time = false;
  previous_error = current_error;
  previous_input = input;
  sum_error = 0;
  derivative = 0;
  dt = pid_nominal_tick_s;          // charge the first tick the nominal interval
  small_check_time = now_msec;
  big_check_time   = now_msec;
}

if (dt < pid_min_dt_s) dt = pid_min_dt_s;    // 0.002
if (dt > pid_max_dt_s) dt = pid_max_dt_s;    // 0.100
prev_update_msec = now_msec;

double scale = pid_nominal_tick_s / dt;
```

Define the nominal tick $T = 0.010$ s and the measured interval $\Delta t$, clamped to
$[0.002, 0.100]$ s. Then

$$
\text{scale} = \frac{T}{\Delta t}
$$

is exactly 1.0 at the nominal tick, $>1$ when the loop ran short, $<1$ when it ran long.

**The clamps are asymmetric in purpose.** The floor stops a double-call in the same millisecond
from dividing a real error difference by ≈0 and producing an enormous derivative. The ceiling
catches the loop being descheduled — after 100 ms the robot has moved somewhere the last sample
knows nothing about, and pretending otherwise is worse than charging the tick a bounded amount.

### 6.3 The proportional term

```cpp
proportional = kp * current_error;
```

$$
P = k_p\,e, \qquad e = \text{target} - \text{input}
$$

Units: $k_p$ is output-units per error-unit — volts per inch for the drive loops, volts per degree
for the turn and heading loops.

### 6.4 The derivative term — on measurement, and why

```cpp
double d_raw = -kd * (input - previous_input) * scale;
```

$$
D = -k_d\,\bigl(u_k - u_{k-1}\bigr)\cdot\frac{T}{\Delta t}
   = -k_d\,T\,\frac{\mathrm{d}u}{\mathrm{d}t}
$$

where $u$ is the **measurement**. Compare with the textbook derivative-on-error:

$$
D_{\text{error}} = k_d\,\frac{\mathrm{d}e}{\mathrm{d}t} = k_d\left(\frac{\mathrm{d}(\text{target})}{\mathrm{d}t} - \frac{\mathrm{d}u}{\mathrm{d}t}\right)
$$

**With a stationary target the two are identical.** They differ only when the target moves, and
there the error form treats a target *step* as an infinite rate.

That is not hypothetical here. `boomerang()` used to switch its heading target between three
sources mid-move, and the logged result was **113 V and then 230 V of heading correction in a
single tick**. Derivative-on-measurement makes those spikes structurally impossible: a target
change contributes nothing to $D$.

The normalization is what makes $k_d$ meaningful under jitter. Without it, $u_k - u_{k-1}$ is
proportional to $\Delta t$, so a tick that ran 50% long produces a 50% larger D term for the same
physical speed. Multiplying by $T/\Delta t$ converts the raw difference into
$T \times$ (true rate), which is jitter-independent while leaving the gains in the magnitudes the
tuning notes were written around.

**Optional derivative filter:**

```cpp
if (pid_d_filter_alpha >= 1.0) {
  derivative = d_raw;
} else {
  derivative += pid_d_filter_alpha * (d_raw - derivative);
}
```

$$
D_k = D_{k-1} + \alpha_d\,(D_{\text{raw}} - D_{k-1})
$$

Same one-pole IIR as the velocity filter. **`pid_d_filter_alpha = 1.0` (no filtering) is the
default on purpose** — it means the filter cannot quietly become part of a tune that did not ask
for it. Guidance: introduce it only after the gains are settled, and re-tune $k_d$ when you do,
because filtering adds lag and lag is what $k_d$ is fighting. 0.5 is a gentle start; below ~0.2
the lag costs more than the noise it removes.

### 6.5 The error rate — the gain-independent settle signal

```cpp
error_rate = (current_error - previous_error) / dt;
previous_error = current_error;
previous_input = input;
```

$$
\dot{e} = \frac{e_k - e_{k-1}}{\Delta t} \quad [\text{error-units/second}]
$$

This is a **real rate**, not scaled by $k_d$, and it is what the arrival tests below measure.

**Why this exists.** The arrival check used to compare the *gain-scaled D term* against a
tolerance, which meant re-tuning $k_d$ silently changed what "arrived" meant. Two concrete
failures resulted:

| Old parameter | Value | Gain | Implied real rate | Reality |
| --- | ---: | ---: | ---: | --- |
| `drive_derivative_tolerance` | 5 | `distance_kd = 8` | **62 in/s** | robot does ~48 in/s → gate **always** passed; arrival had no speed condition at all, and a move could be declared arrived while still rolling |
| `turn_derivative_scale` | 4.5 | `turn_kd = 2.13` | **211 °/s** | a turn does exceed this early on, so it was doing *something* — but by accident |
| `cascade_derivative_tolerance` | 0.5 | `cascade_kd = 18` | **2.8 in/s** | a real, fairly tight gate on a lift that free-falls at ~16 in/s |

The replacements are stated honestly in the units they actually mean:

```cpp
double drive_settle_rate_in_s   = 2.0;    // in/s
double turn_settle_rate_deg_s   = 15;     // deg/s
double cascade_settle_rate_in_s = 2.8;    // in/s -- the same 2.8 as before, said honestly
```

### 6.6 The integral term and its four kill switches

```cpp
if (integral_max <= 0 || ki == 0) {
  sum_error = 0;                                     // (1) no integral was asked for
} else if (fabs(current_error) >= integral_range && integral_range != 0) {
  sum_error = 0;                                     // (2) outside the acting window
} else {
  sum_error += current_error / scale;
  if (fabs(sum_error) * ki > integral_max) {
    sum_error = sign(sum_error) * integral_max / ki; // (3) clamp the CONTRIBUTION
  }
}

if (sign(sum_error) != sign(current_error) ||
    (fabs(current_error) <= small_error_tolerance)) {
  sum_error = 0;                                     // (4) overshoot, or arrived
}

integral = ki * sum_error;
```

**The accumulation.** `sum_error += current_error / scale` is

$$
S_k = S_{k-1} + e_k\cdot\frac{\Delta t}{T} \quad\Longrightarrow\quad k_i S = \frac{k_i}{T}\int e\,\mathrm{d}t
$$

a genuine time integral, expressed per nominal tick. A tick that lasted twice as long accumulates
twice as much — which is the correct behaviour and is the mirror image of the derivative's
multiplication by `scale`.

**The clamp is in output units.** `integral_max` is **volts**, not accumulator units, so the
clamp is applied to $|k_i S|$ and back-solved: $S \leftarrow \operatorname{sgn}(S)\cdot
\text{integral\_max}/k_i$. This means changing $k_i$ does not change the maximum authority the
integral has, which is the useful invariant.

**Kill switch (1) reversed meaning at some point** and is the single most dangerous trap in this
class. `setIntegralMax(0)` used to mean *accumulate without limit*; it now means *no integral*.
Under the old meaning, `turnToAngle()`, `swing()` and `turnToPoint()` all passed 0 while
`turn_ki = 0.02`, so **the turn integral was genuinely unbounded**, held back only by
`turn_integral_range_deg` gating it to the last few degrees. `turn_integral_max_volts = 2` now
exists to give them a real ceiling.

**Kill switches (2) and (4) are why `ki` is small and works anyway.** The integral only acts in
the band between "arrived" (`small_error_tolerance`) and "too far out to bother"
(`integral_range`), and it is thrown away entirely on any overshoot. Its **whole job is to break
static friction at the end of a move**. The evidence: without it, a stopped robot with an inch of
error is asked for $1.1 \times 1 = 1.1$ V and simply does not move — logged doing exactly that on
a `driveTo(-1)`, which travelled **0.00 inches**.

The windows, per loop:

| Loop | `integral_range` | `integral_max` | Reasoning |
| --- | --- | --- | --- |
| drive | 3 in | 3 V | break stiction in the last few inches |
| turn | 3° (5° for `swing`) | 2 V | `swing` pivots about one wheel and starts slower |
| heading | 1° | **0 → no integral** | `heading_correction_ki` is 0 today anyway |
| cascade | 5 in | **8 V** | holding voltage grows with extension (~2.7 V low, 6+ V high) |

### 6.7 Arrival — two independent tests

```cpp
if (arrive && fabs(current_error) <= small_error_tolerance &&
    fabs(error_rate) <= settle_rate) {
  if (now_msec - small_check_time >= small_error_duration) arrived = true;
} else {
  small_check_time = now_msec;
}

if (arrive && fabs(current_error) <= big_error_tolerance &&
    fabs(error_rate) <= settle_rate) {
  if (now_msec - big_check_time >= big_error_duration) arrived = true;
} else {
  big_check_time = now_msec;
}
```

Either test alone is sufficient. Both require **error small AND error rate small**, for a
**sustained duration**:

$$
\text{arrived} \iff
\Bigl(|e| \le \varepsilon_{\text{small}} \wedge |\dot e| \le \dot e_{\max}\Bigr)\ \text{held for } t_{\text{small}}
\ \ \vee\ \
\Bigl(|e| \le \varepsilon_{\text{big}} \wedge |\dot e| \le \dot e_{\max}\Bigr)\ \text{held for } t_{\text{big}}
$$

The `*_check_time` variables are reset to *now* whenever the condition fails, so the duration
measures an **unbroken** stay, not a cumulative one.

| Loop | $\varepsilon_{\text{small}}$ | $\varepsilon_{\text{big}}$ | $t_{\text{small}}$ | $t_{\text{big}}$ | $\dot e_{\max}$ |
| --- | ---: | ---: | ---: | ---: | ---: |
| drive | 0.5 in | 1.5 in ($3\times$) | 50 ms | 500 ms | 2.0 in/s |
| turn | 1° | 3° ($3\times$) | 50 ms | 250 ms | 15 °/s |
| `turnToPoint` | 1° | 3° | 100 ms | 500 ms | 15 °/s |
| `curveCircle` (arc) | 0.5 in | 1.5 in (absolute) | 50 ms | 500 ms | 2.0 in/s |
| cascade | 0.25 in | 0.75 in | 50 ms | 250 ms | 2.8 in/s |

**The big-tolerance path is the "close enough, stop trying" escape** — it stops a move burning its
whole time limit over a fraction of an inch. `drive_big_settle_msec` was raised from 250 ms to
**500 ms** because at 250 ms it fired *before the integral had built enough voltage to break
static friction*: a `driveTo(-1)` declared itself arrived after 261 ms having travelled 0.00
inches. 500 ms gives the integral room to either move the robot or hand over to the stall
watchdog.

`turnToPoint` settles longer than `turnToAngle` because **its target moves** as the pose updates,
so a brief agreement is not evidence of convergence.

### 6.8 The output, and the state-management API

```cpp
output = proportional + integral + derivative;
return output;
```

$$
u = k_p e \;+\; \frac{k_i}{T}\!\int\! e\,\mathrm{d}t \;-\; k_d T \frac{\mathrm{d}(\text{measurement})}{\mathrm{d}t}
$$

The PID itself applies **no clamping**. Every caller clamps, and the motion primitives do it
through `scaleToMax()` so that steering is preserved (§7.1).

Three state-management methods with non-obvious contracts:

```cpp
void PID::setTarget(double new_target) { target = new_target; }
```
> Deliberately does **NOT** clear the arrived flag. `moveToPoint()` and `boomerang()` call this
> every tick with a target that follows the robot, and loop on `!targetArrived()` — clearing it
> here would mean those loops never exit.

```cpp
void PID::resetDerivative() { first_time = true; }
```
> Far less load-bearing than it used to be. With the derivative taken on the measurement, a target
> step contributes nothing to it, so the 113 V and 230 V spikes this existed to suppress cannot
> form. Kept because re-seeding is still right after a discontinuity in the **input** — an
> odometry snap, say.

```cpp
void PID::reset() { arrived = false; sum_error = 0; derivative = 0; first_time = true; }
```
> Start over completely. What you want when reusing one PID across several moves.

In practice the motion functions **construct a fresh `PID` per move** rather than resetting one,
which sidesteps the question entirely. The cascade does the same, and gets a second benefit: the
gains are re-read from the globals on every move, so a tuner that writes `cascade_kp` takes effect
on the very next move with no reboot.

### 6.9 Constructor safety

```cpp
PID::PID(double new_kp, double new_ki, double new_kd)
  : target(0), arrived(false), arrive(true),
    small_error_tolerance(1), big_error_tolerance(3),
    small_error_duration(100), big_error_duration(500),
    small_check_time(0), big_check_time(0), first_time(true),
    kp(new_kp), ki(new_ki), kd(new_kd),
    integral_range(0), integral_max(0), settle_rate(0),
    current_error(0), previous_error(0), sum_error(0),
    previous_input(0), error_rate(0), prev_update_msec(0),
    proportional(0), integral(0), derivative(0), output(0) { }
```

> That list used to be shorter, and the members it missed — target, the settle tolerance, output,
> and every working value — were whatever the stack happened to hold. Harmless while every caller
> set every setter, **which is not a property you want a control loop to depend on.**

Note `integral_max` defaults to 0, which now means *no integral*: a controller that has not been
told what its integral may contribute does not get one.

### 6.10 The `setArrive(false)` mode

Heading PIDs inside drives are configured like this:

```cpp
pid_heading.setIntegralMax(0);
pid_heading.setIntegralRange(heading_integral_range_deg);
pid_heading.setSmallBigErrorTolerance(0, 0);
pid_heading.setSmallBigErrorDuration(0, 0);
pid_heading.setSettleRate(0);
pid_heading.setArrive(false);
```

`setArrive(false)` disables both arrival tests entirely. A heading loop that rides inside a
distance move must never declare itself "arrived" — it is a *regulator*, not a *move*, and the
distance loop owns termination.
---

## 7 · Chassis I/O: output shaping, slew, and chaining

**File:** `custom/src/motion/chassis-io.cpp` (218 lines)

The bottom layer of the motion library. Nothing here closes a loop or knows what a movement is.

### 7.1 `scaleToMax` and `scaleToMin` — clamping that preserves steering

The naive way to clamp a tank drive is to clip each side independently. That is wrong, because
**the steering command is the difference between the two sides**, and clipping one side changes
that difference. If the left side wants 14 V and the right wants 10 V, clipping to 12 V gives
(12, 10) — a 4 V steering command has become a 2 V one, and the robot turns half as hard as it
was told to.

Both helpers instead **scale both sides by the same factor**, which preserves the ratio and hence
the difference's proportion:

```cpp
// custom/src/motion/chassis-io.cpp
void scaleToMax(double& left_output, double& right_output, double max_output) {
  if (fabs(left_output) >= fabs(right_output) && left_output > max_output) {
    right_output = right_output / left_output * max_output;
    left_output = max_output;
  } else if (fabs(right_output) > fabs(left_output) && right_output > max_output) {
    left_output = left_output / right_output * max_output;
    right_output = max_output;
  } else if (fabs(left_output) > fabs(right_output) && left_output < -max_output) {
    right_output = right_output / left_output * -max_output;
    left_output = -max_output;
  } else if (fabs(right_output) > fabs(left_output) && right_output < -max_output) {
    left_output = left_output / right_output * -max_output;
    right_output = -max_output;
  }
}
```

Formally, with $L, R$ the requested volts and $M$ the cap, when $|L| \ge |R|$ and $|L| > M$:

$$
L' = M\cdot\operatorname{sgn}(L), \qquad R' = R\cdot\frac{M}{|L|}
$$

so $L'/R' = L/R$ exactly. `scaleToMin` is the mirror image — it *raises* both sides until the
**smaller-magnitude** one reaches `min_output`, again preserving the ratio.

Note the sign structure: the four branches handle (larger side positive / larger side negative)
× (left larger / right larger). The comparison is `>=` in one branch and `>` in another so that
the tie $|L| = |R|$ is handled exactly once.

`min_output = 10` V is used only while **chaining** — it stops the robot stalling between two
linked moves. `max_output` defaults to 12 V (the motor ceiling) and is lowered per-call in autons
where precision matters more than speed: `driveTo(-1, 1500, true, 4)` runs at 4 V.

### 7.2 Slew rate limiting

```cpp
// custom/src/motion/chassis-io.cpp
void applySlew(double& left_output, double& right_output, double max_slew_fwd,
               double max_slew_rev) {
  if (prev_left_output  - left_output  > max_slew_rev) left_output  = prev_left_output  - max_slew_rev;
  if (prev_right_output - right_output > max_slew_rev) right_output = prev_right_output - max_slew_rev;
  if (left_output  - prev_left_output  > max_slew_fwd) left_output  = prev_left_output  + max_slew_fwd;
  if (right_output - prev_right_output > max_slew_fwd) right_output = prev_right_output + max_slew_fwd;
  prev_left_output  = left_output;
  prev_right_output = right_output;
}
```

Each side's command may change by at most `max_slew_fwd` volts *up* or `max_slew_rev` volts
*down* per 10 ms tick. Units are **volts per tick**, not volts per second.

**The globals are the mechanism, not an implementation detail.** `applySlew` reads *and writes*
`prev_left_output` / `prev_right_output`, which persist across motion calls. That persistence is
the entire basis of an `exit = false` hand-off: the next movement picks up from the voltage this
one left behind instead of restarting from zero. Every movement that settles (`exit = true`)
therefore *clears* them:

```cpp
if (exit) {
  prev_left_output = 0;
  prev_right_output = 0;
  stopChassis(vex::hold);
}
```

**Current values disable slew in practice.** All four rates are 24 V/tick, well above the 12 V
motor ceiling, so no clamp can fire:

```cpp
double max_slew_accel_fwd = 24;   double max_slew_decel_fwd = 24;
double max_slew_accel_rev = 24;   double max_slew_decel_rev = 24;
double slew_unlimited     = 24;   // the sentinel meaning "no limit"
```

This is deliberate — `slew_unlimited = 24` is chosen so it is obviously not a real limit — but
it has a consequence noted in the follower: a `follow()` entered right after an `exit = false`
move inherits that move's last voltage, and if anyone *lowers* these the follower's start will lag
its profile.

### 7.3 `resolveSlew` — the chaining logic

```cpp
// custom/src/motion/chassis-io.cpp
void resolveSlew(int dir, bool exit, double& max_slew_fwd, double& max_slew_rev,
                 bool& min_speed) {
  max_slew_fwd = dir > 0 ? max_slew_accel_fwd : max_slew_decel_rev;
  max_slew_rev = dir > 0 ? max_slew_decel_fwd : max_slew_accel_rev;
  min_speed = false;
  if (exit) return;

  if (!dir_change_start && dir_change_end) {
    max_slew_fwd = dir > 0 ? slew_unlimited      : max_slew_decel_rev;
    max_slew_rev = dir > 0 ? max_slew_decel_fwd  : slew_unlimited;
  }
  if (dir_change_start && !dir_change_end) {
    max_slew_fwd = dir > 0 ? max_slew_accel_fwd  : slew_unlimited;
    max_slew_rev = dir > 0 ? slew_unlimited      : max_slew_accel_rev;
    min_speed = true;
  }
  if (!dir_change_start && !dir_change_end) {
    max_slew_fwd = slew_unlimited;
    max_slew_rev = slew_unlimited;
    min_speed = true;
  }
}
```

The first two lines translate "forward/reverse" into "which physical rate is acceleration and
which is deceleration". A **settling** move takes the configured rates and stops there.

A **chained** move (`exit = false`) is handing over to the next movement, so:

- whichever end of the move does **not** involve a direction change gets its slew limit removed —
  there is nothing to be gentle about if the wheels are not reversing there;
- a floor is put under the output (`min_speed`) so the robot does not stall between two linked
  moves.

`dir_change_start` and `dir_change_end` are global expectations, both `true` today:

```cpp
// Set true for accuracy and smoothness, false for speed.
bool dir_change_start = true;
bool dir_change_end = true;
```

With both true, none of the three chaining branches fire, so a chained move keeps the normal slew
rates and `min_speed` stays false. Setting them false is the "go faster, accept less precision"
switch.

This block was previously **copy-pasted verbatim into four functions**, with a fifth partial copy
in `path/ramsete.cpp`. Splitting the motion library by concern made the genuinely shared pieces
visible, and this was one of them.

---

## 8 · `driveTo` — straight-line motion

**File:** `custom/src/motion/drive.cpp` (160 lines)

```cpp
void driveTo(double distance_in, double time_limit_msec, bool exit = true,
             double max_output = 12, double exit_radius = 0);
```

The **only movement in this library that does not steer by odometry**. It measures distance off
the drive encoders and holds heading with the inertial. That makes it the right tool for "go
forward 12 inches from wherever I am" rather than "go to this coordinate" — and it is what the
toggle-mech hits at the top of most autons use, **because it does not care that the pose is wrong
yet**. (Those hits exist to trip the field's toggle mech — they are not a pose or heading fix.)

### 8.1 Structure

Two PIDs run simultaneously:

```cpp
PID pid_distance = PID(distance_kp, distance_ki, distance_kd);      // 1.1, 0.05, 8
PID pid_heading  = PID(heading_correction_kp, heading_correction_ki,
                       heading_correction_kd);                       // 0.6, 0, 4
```

The distance PID's output goes to **both** sides equally; the heading PID's output is **added to
one side and subtracted from the other**:

```cpp
left_output  = pid_distance.update(current_distance) * drive_direction;
right_output = left_output;
correction_output = pid_heading.update(current_angle);
...
left_output  += correction_output;
right_output -= correction_output;
```

$$
\begin{aligned}
V_L &= u_{\text{dist}}\cdot\text{dir} + u_{\text{head}} \\
V_R &= u_{\text{dist}}\cdot\text{dir} - u_{\text{head}}
\end{aligned}
$$

This is the standard linear/differential decomposition: the *sum* controls travel, the
*difference* controls heading, and the two loops are orthogonal.

The distance is made positive at the top and the sign carried in `drive_direction`, so the PID
always closes on a positive target:

```cpp
int drive_direction = distance_in > 0 ? 1 : -1;
distance_in = distance_in * drive_direction;
```

### 8.2 The signed-distance bug, and why it mattered so much

```cpp
double left_travel  = ((getLeftRotationDegree()  - start_left)  / 360.0) * wheel_distance_in;
double right_travel = ((getRightRotationDegree() - start_right) / 360.0) * wheel_distance_in;
current_distance = ((left_travel + right_travel) / 2.0) * drive_direction;
```

The average is **signed per side**, taken *before* any absolute value. The code comment records
what happened when it was not:

> With `fabs()` on each side, a pure rotation reads as forward travel: both wheels turn, and
> taking the magnitude first throws away the cancellation. So a move that has to unwind a heading
> error "completes" its distance by turning on the spot — **8.7 inches of it logged during a 95
> degree turn.**
>
> Worse, an unsigned distance can only ever grow, so once it passes the target the PID reverses
> and driving back makes the error **larger** still. That runs away: **logged travelling 22 inches
> on a `driveTo(-4)`.**

Mathematically: for a pure rotation of $\Delta\theta$,
$\Delta d_L = +\tfrac{W}{2}\Delta\theta$ and $\Delta d_R = -\tfrac{W}{2}\Delta\theta$. The signed
average is exactly zero; the average of magnitudes is $\tfrac{W}{2}|\Delta\theta|$, which for
$\Delta\theta = 95° = 1.658$ rad and $W/2 = 5.625$ in gives **9.3 in** — matching the logged 8.7 in.

### 8.3 The two loop conditions

```cpp
while (((!pid_distance.targetArrived()) && Brain.timer(msec) - start_time <= time_limit_msec && exit)
    || (exit == false && current_distance < distance_in && Brain.timer(msec) - start_time <= time_limit_msec)) {
```

- **Settling (`exit = true`)**: run until the PID declares arrival or the time limit expires.
- **Chained (`exit = false`)**: run until the commanded distance is covered, ignoring the PID's
  opinion entirely. In this branch the distance PID's output is **discarded** and the drive runs
  flat out:

```cpp
if(!exit) {
  left_output  = chain_drive_volts * drive_direction;   // 24 V, above the ceiling
  right_output = chain_drive_volts * drive_direction;
}
```

`chain_drive_volts = 24` is deliberately above the 12 V motor ceiling — `scaleToMax()` brings it
back down to that call's `max_output`. The effect is "full effort, let the next movement do the
settling".

### 8.4 `exit_radius` — early hand-off

```cpp
if (exit_radius > 0 && distance_in - current_distance <= exit_radius) {
  exit_reason = "exit_radius";
  break;
}
```

Stop once there are this many inches of the commanded distance left. Both quantities are positive
here (the sign was factored out), so the remainder is a plain subtraction. **At 0 it degenerates
exactly into the `current_distance < distance_in` test** the chained branch has always used, which
is why one criterion serves both branches.

### 8.5 The tick, in order

1. read encoders → `current_distance` (signed)
2. `exit_radius` check → break
3. `pid_distance.update()` → both sides
4. `pid_heading.update()` → correction
5. `scaleToMin` if chaining
6. override with `chain_drive_volts` if chaining
7. add/subtract the heading correction
8. `scaleToMax(max_output)`
9. `applySlew`
10. `telemetry::motionTick(...)`
11. `driveChassis(L, R)`
12. `stallCheck(L, R)` → break
13. `wait(10 ms)`

Note the ordering of 5–7: `scaleToMin` runs on the *drive* term before the heading correction is
added, so the floor applies to travel, not to the composite.

### 8.6 Exit reasons and the telemetry contract

```cpp
if(!exit_reason) {
  exit_reason = pid_distance.targetArrived() ? "arrived"
              : (!exit && current_distance >= distance_in) ? "distance"
              : "timeout";
}
```

Five reasons can end a `driveTo`: `arrived`, `distance`, `exit_radius`, `stalled`, `timeout`.
Every one is reported to the motion log, which is what makes a bad landing diagnosable after the
fact rather than by re-running it.

`motionBegin` is handed where a *perfect* drive would finish, computed from the current pose and
the heading target, so the log can report the miss the same way it does for point moves:

```cpp
telemetry::motionBegin("driveTo",
                       x_pos + distance_in * drive_direction * sin(degToRad(head_target)),
                       y_pos + distance_in * drive_direction * cos(degToRad(head_target)),
                       head_target, true, drive_direction, max_output, time_limit_msec);
```

> Note this is the **odometry's** view of the same move the encoders are driving — the two
> disagreeing is itself worth seeing, and means the tracking wheels need looking at.

---

## 9 · Turning: `turnToAngle`, `swing`, `turnToPoint`, `correctHeading`

**File:** `custom/src/motion/turn.cpp` (596 lines)

### 9.1 `turnToAngle`

```cpp
void turnToAngle(double turn_angle, double time_limit_msec, bool exit = true, double max_output = 12);
```

One PID, error in degrees, output in volts, applied **antisymmetrically**:

```cpp
output = pid.update(current_heading);
driveChassis(output, -output);
```

The target is normalized against the live inertial reading first, so the robot always takes the
short way round:

```cpp
turn_angle = normalizeTarget(turn_angle);
```

Three loop variants exist, selected by `exit` and the direction of travel:

| Condition | Loop test | Clamp |
| --- | --- | --- |
| `exit == false && correct_angle < turn_angle` | `getInertialHeading() < turn_angle` | `min_output` floor + `±max_output` |
| `exit == false && correct_angle > turn_angle` | `getInertialHeading() > turn_angle` | same, with sides swapped |
| otherwise (settling) | `!pid.targetArrived()` | `±max_output` only |

The chained variants sweep past the target and hand over; the settling variant waits for arrival.

On exit, `correct_angle = turn_angle` — the **commanded** angle, not the measured one. That is
deliberate: the next move steers against the heading this one was *asked* to reach.

### 9.2 `swing` — pivoting about one side

```cpp
void swing(double swing_angle, vex::turnType drive_side, double drive_direction,
           double time_limit_msec, bool exit = true, double max_output = 12);
```

One side drives, the other **holds**. The robot pivots about the held wheel rather than its own
centre, so a swing covers ground as well as heading — which is the point.

The function's central insight is that **two different signs are involved, and conflating them is
what was wrong with it before**:

```cpp
bool drive_left = (drive_side == vex::turnType::left);

// motor_sign -- how many volts a positive PID output means on the driven side.
// The PID is positive when the heading must INCREASE (clockwise). Driving the
// LEFT wheel forward pivots the robot about the right wheel and turns it
// clockwise; driving the RIGHT wheel forward turns it the other way. So this
// depends ONLY on which side is driven.
double motor_sign = drive_left ? 1.0 : -1.0;

// sweep_sign -- which way the heading actually travels, which a CHAINED swing
// needs in order to know when it has gone far enough. Here drive_direction DOES
// matter: driving the left side BACKWARD rotates the robot the opposite way.
double sweep_sign = motor_sign * (drive_direction >= 0 ? 1.0 : -1.0);
```

$$
\text{motor\_sign} = \begin{cases} +1 & \text{left side driven}\\ -1 & \text{right side driven}\end{cases}
\qquad
\text{sweep\_sign} = \text{motor\_sign}\times\operatorname{sgn}(\text{drive\_direction})
$$

`drive_direction` does **not** enter `motor_sign`: if the caller wants to rotate the other way, the
PID error is already negative and the same mapping produces the right volts.

**What this replaced.** The function used to be four chained branches plus a separate settling
loop, and the two disagreed:

- the chained branch for (right, forward) spun the right side with `+output` while the settling
  branch spun it with `-output` for the same case;
- the (left, reverse) chained branch drove the LEFT side exactly as the (left, forward) branch
  did, which cannot be right for the opposite direction.

The clamp was also fixed in the rewrite. It is now symmetric:

```cpp
if (output > max_output) output = max_output;
else if (output < -max_output) output = -max_output;
```

> unlike the old per-branch clamp, which raised a **negative** output up to `+min_output` and in
> doing so made its own `-max_output` arm unreachable.

Termination differs by mode:

```cpp
if (exit) {
  if (pid.targetArrived()) { exit_reason = "arrived"; break; }
} else {
  bool swept = (sweep_sign > 0) ? (current_heading >= swing_angle)
                                : (current_heading <= swing_angle);
  if (swept) { exit_reason = "swept"; break; }
}
```

`swing` uses a wider integral window than `turnToAngle` (`swing_integral_range_deg = 5` vs 3)
because it pivots about one wheel and starts slower.

### 9.3 `turnToPoint`

```cpp
double turn_angle = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
```

with `add = 180` when `direction == -1` (face the point with the *back* of the robot). The target
is **recomputed every tick** as the pose updates:

```cpp
while (!pid.targetArrived() && ...) {
  pid.setTarget(normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add));
  ...
}
```

Because the target moves, the settle durations are doubled (100 ms / 500 ms instead of 50/250) —
a brief agreement is not evidence of convergence.

Note this is the compass bearing: $\operatorname{atan2}(\Delta x, \Delta y)$, arguments swapped
relative to the mathematical convention (§3.1).

`turnToPoint` sets `correct_angle = getInertialHeading()` on exit — the *measured* heading, not a
commanded one, because there was no single commanded angle.

### 9.4 `swingToPoint` — swing until facing a point

```cpp
void swingToPoint(double x, double y, int dir, vex::turnType drive_side,
                  double time_limit_msec, bool exit = true, double max_output = 12);
```

`swing`'s motion with `turnToPoint`'s target: `drive_side` moves, the other side holds, and the
loop ends when the robot faces $(x, y)$ with its front (`dir = 1`) or back (`dir = -1`). There is
no `drive_direction`. The robot takes the short way round, and the driven side spins whichever way
that needs.

**The aim is not the bearing from the robot's centre.** During a swing the centre travels on a
circle of radius $r = \text{distance\_between\_wheels}/2$ around the held wheel, so the centreline
is always $r$ from the pivot. Facing the point means the centreline is *tangent* to that circle
from the point. With $\varphi$ the bearing from the pivot to the point and $D$ its distance:

$$
a = \arcsin\frac{r}{D}, \qquad
\theta = \begin{cases}
\varphi \pm a & \text{front} \\
\varphi + 180^\circ \mp a & \text{back}
\end{cases}
$$

The upper sign is for a held right side (left driven), the lower for a held left side. Inside the
circle ($D \le r$) no heading faces the point, so the ratio clamps at 1.

**The pivot is re-derived from the live pose every tick.** In ideal kinematics it never moves, so
the target stays fixed. On omni wheels the held side slides along its axle. Re-deriving the pivot
keeps the aim on the point anyway, as long as the tracking wheels see the slide. Because the
target is live, it settles on `turnToPoint`'s longer durations (100 ms / 500 ms). It is unwrapped
against the previous tick's target, not re-normalized against the heading. Otherwise a point that
starts nearly 180° away could flip between ±180° on noise and reverse the driven side.

Termination, the clamp and the motor mapping are `swing`'s (§9.2). The integral window is
`swing_integral_range_deg`. On exit `correct_angle` is the last live target: the heading that
faces the point from where the pivot actually ended up.

### 9.5 `correctHeading` — the heading-hold thread

```cpp
void correctHeading() {
  PID pid = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);
  pid.setTarget(correct_angle);
  pid.setIntegralRange(heading_hold_integral_range_deg);
  pid.setSmallBigErrorTolerance(0, 0);
  pid.setSmallBigErrorDuration(0, 0);
  pid.setSettleRate(0);
  pid.setArrive(false);

  while(heading_correction) {
    pid.setTarget(correct_angle);
    if(is_turning == false) {
      output = pid.update(getInertialHeading());
      driveChassis(output, -output);
    }
    wait(motion_tick_msec, msec);
  }
}
```

It self-gates on `is_turning`, so it only ever commands the chassis while **no motion function
owns it** — which means it is live during every `wait()` and every cascade move in a routine,
holding the robot on `correct_angle` instead of letting a knock push it off.

Three lifecycle facts:

- **Started by `runAutonomous()`, not pre-auton.** The robot sits on the field for minutes before
  a match, and a heading hold running through field setup would fight whoever is placing it.
- **`runDriver()` sets `heading_correction = false`**, which ends the thread — the driver steers
  and nothing should fight them.
- **The thread does not come back.** `correctHeading()` returns when the flag goes false, and its
  `static thread` will not respawn. This is noted in `pidtune.cpp`, which also clears the flag and
  restores it on exit knowing the thread stays dead. Harmless for a debug routine that ends the
  autonomous period.

`heading_hold_integral_range_deg = 5` is a **fixed** range now. It used to be
`fabs(correct_angle) / 2.5`, which:

- made the integral window depend on which way the robot happened to be pointing, and
- **evaluated to 0 whenever `correct_angle` was 0** — which in this PID means "never zero the
  accumulator" rather than "no integral".

Harmless only because `heading_correction_ki` is 0; it would have been an unbounded windup the
moment it was not.

### 9.6 The heading graph

Every turning movement draws a live trace on the brain screen — a green baseline at the target and
a red line following the heading:

```cpp
double graphBegin(double target_angle) {
  double scale = graph_span_px / fabs(target_angle);      // 230 px / |target|
  Brain.Screen.clearScreen(black);
  Brain.Screen.setPenColor(green);
  Brain.Screen.drawLine(0, fabs(target_angle) * scale, 600, fabs(target_angle) * scale);
  Brain.Screen.setPenColor(red);
  return scale;
}

void graphTick(int index, double prev_heading, double current_heading, double scale) {
  if (index % graph_draw_stride != 0) return;             // 1 in 3
  Brain.Screen.drawLine(index * 3, fabs(prev_heading) * scale,
                        (index + 1) * 3, fabs(current_heading * scale));
}
```

The throttle exists because the per-iteration screen write is the **largest single source of
loop-period jitter** in a turn. With the PID now normalizing its interval (§6.2) this is
belt-and-braces rather than necessary, but it is kept.

---

## 10 · `curveCircle` — constant-radius arcs

**File:** `custom/src/motion/curve.cpp` (214 lines). See also `docs/curve-circle.md`.

```cpp
void curveCircle(double result_angle_deg, double center_radius, int dir,
                 double time_limit_msec, bool exit = true, double max_output = 12);
```

The robot traces a circle whose centre sits `center_radius` inches off to one side. **Both sides
run the whole way at a fixed ratio** — the inner wheel travels the shorter arc — with the inertial
correcting heading against where along the arc the robot ought to be pointing by now.

### 10.1 When to use it

| Tool | Use when |
| --- | --- |
| `turnToAngle` then `driveTo` | You want a crisp heading before committing. Costs the settle time between. |
| `swing` | Pivoting about one stationary side. The radius is fixed at half the track width. |
| **`curveCircle`** | **The *shape of the path* is what matters** and the endpoint follows from it. |
| `boomerang` | **The *endpoint* is what matters** — arrive at this coordinate on this heading. |

The short version: `curveCircle` arrives at a **heading**, wherever the geometry puts the robot;
`boomerang` arrives at a **point**. If you find yourself computing what radius lands you on a
coordinate, you wanted `boomerang`.

### 10.2 The two signs

This is the part that catches people. There are two signs and they are **not** the same sign.

**`center_radius` is signed by which SIDE the circle's centre is on**, not by which way the robot
turns:

- $+$ — centre is off the robot's **right**
- $-$ — centre is off the robot's **left**

**`dir` is which way the robot drives around that circle** — $+1$ forward, $-1$ backing around the
*same* circle.

Their product is which way the heading runs:

```cpp
int turn_sign = (center_radius > 0 ? 1 : -1) * dir;
```

$$
\text{turn\_sign} = \operatorname{sgn}(R)\cdot\operatorname{sgn}(\text{dir})
$$

So **a robot reversing around a centre on its right turns left.**

### 10.3 The sweep, and the no-op guard

```cpp
double start_angle = correct_angle;
double sweep = result_angle_deg - start_angle;

if (fabs(sweep) < curve_min_sweep_deg) {     // 0.5 deg
  if (exit) { prev_left_output = 0; prev_right_output = 0; stopChassis(vex::hold); }
  correct_angle = result_angle_deg;
  is_turning = false;
  return;
}

if (fabs(sweep) <= 360.0) {
  sweep = fmod(sweep, 360.0);
  if (sweep * turn_sign <= 0) sweep += 360.0 * turn_sign;
}
```

Three things are happening:

1. **The no-op check must come BEFORE the unwrap.** Otherwise the unwrap reads a zero delta as
   "sweep round to here the long way" and drives a **complete lap**.
2. It also keeps `out_arc` away from zero, which would divide into the heading feedforward and
   hand the drive **NaN volts**.
3. The unwrap forces the sweep into the commanded rotation direction. `normalizeTarget()` is
   deliberately **not** used — it clamps to ±180 and would make every arc past a half circle
   unreachable. A delta already over 360 is left alone: that is a caller explicitly asking for a
   multi-turn arc.

### 10.4 Wheel radii and the fixed ratio

```cpp
double out_radius = fabs(center_radius) + distance_between_wheels / 2;
double in_radius  = fabs(center_radius) - distance_between_wheels / 2;
double ratio = in_radius / out_radius;                       // in (-1, 1]
double out_arc = out_radius * fabs(sweep) * M_PI / 180.0;
bool left_is_outer = center_radius > 0;
```

$$
R_{\text{out}} = |R| + \frac{W}{2}, \qquad
R_{\text{in}} = |R| - \frac{W}{2}, \qquad
\text{ratio} = \frac{R_{\text{in}}}{R_{\text{out}}}, \qquad
s_{\text{out}} = R_{\text{out}}\,|\Delta\theta|
$$

Because both wheels sweep the same angle about the same centre in the same time, their speeds are
in the ratio of their radii — hence a *fixed* ratio for the whole move.

**`in_radius` is deliberately SIGNED.** Taking `fabs()` here — as this function used to — is wrong
inside half a track width:

$$
|R| < \frac{W}{2} = 5.625\ \text{in} \implies R_{\text{in}} < 0 \implies \text{ratio} < 0
$$

which correctly makes the inner wheel **counter-rotate** to hold the circle. With `fabs()` a
positive ratio drives both sides the same way and the robot leaves the arc. At $R = 0$ this
degenerates into a point turn (ratio $= -1$).

Working from the two **radii** rather than the two **arc lengths** also keeps the ratio defined at
any sweep, including zero.

### 10.5 The control loop

The arc **length** is what the distance PID closes on, measured off the **outer** wheel; the
heading is a correction laid on top, exactly as in `driveTo`.

```cpp
double outer_now = left_is_outer ? getLeftRotationDegree()  - start_left
                                 : getRightRotationDegree() - start_right;
outer_travel = (outer_now / 360.0) * wheel_distance_in * dir;   // SIGNED, flipped by dir

if (exit ? pid_arc.targetArrived() : outer_travel >= out_arc) { ... break; }

double frac = fmin(fmax(outer_travel / out_arc, 0.0), 1.0);
head_target = start_angle + frac * sweep;
pid_turn.setTarget(normalizeTarget(head_target));

double outer_output = pid_arc.update(outer_travel) * dir;
double inner_output = outer_output * ratio;
left_output  = left_is_outer ? outer_output : inner_output;
right_output = left_is_outer ? inner_output : outer_output;

correction_output = pid_turn.update(getInertialHeading());
```

**The heading feedforward** is the key idea:

$$
f = \operatorname{clamp}\!\left(\frac{s_{\text{travelled}}}{s_{\text{out}}},\,0,\,1\right),
\qquad
\theta_{\text{target}} = \theta_0 + f\,\Delta\theta
$$

The robot is told *where along the arc it should be pointing by now*, based on how far the outer
wheel has actually gone. The clamp is not cosmetic: a wheel that runs past the target would
otherwise drag the heading target past the end of the arc with it.

**One loop for all four cases.** The only things that ever differed between (left/right outer) ×
(forward/reverse) were which encoder reads the outer wheel and which test ends the movement, and
both are now *values* (`left_is_outer`, `dir`) rather than branches — exactly as `swing()` was
rewritten.

`scaleToMin` is gated on `ratio > 0`:

```cpp
if(min_speed && ratio > 0) scaleToMin(left_output, right_output, min_output);
```

> Only meaningful while both sides pull the same way: inside half a track width the inner side is
> counter-rotating, and `scaleToMin()` scaling one side off the other's sign would flip the outer
> wheel round.

### 10.6 Where a perfect arc would finish

For the motion log, the endpoint is computed analytically:

```cpp
double center_x = x_pos + center_radius * cos(degToRad(start_angle));
double center_y = y_pos - center_radius * sin(degToRad(start_angle));
double sweep_rad = degToRad(sweep);
double end_x = center_x + (x_pos - center_x) * cos(sweep_rad) + (y_pos - center_y) * sin(sweep_rad);
double end_y = center_y - (x_pos - center_x) * sin(sweep_rad) + (y_pos - center_y) * cos(sweep_rad);
```

**The centre** is the robot's position displaced along its **right-hand normal** by $R$. From
§3.1 that normal is $(\cos h, -\sin h)$, giving

$$
\mathbf{c} = \bigl(x + R\cos h,\ \ y - R\sin h\bigr)
$$

— and because $R$ is signed by which side the centre is on, this is correct for both signs
without a branch.

**The endpoint** is the start point rotated about $\mathbf{c}$ by the sweep. In the compass frame
increasing heading is *clockwise*, and a clockwise rotation by $\phi$ is

$$
\begin{bmatrix} x' \\ y' \end{bmatrix}
=
\begin{bmatrix} \cos\phi & \sin\phi \\ -\sin\phi & \cos\phi \end{bmatrix}
\begin{bmatrix} x - c_x \\ y - c_y \end{bmatrix}
+
\begin{bmatrix} c_x \\ c_y \end{bmatrix}
$$

which is exactly the code.

### 10.7 Tolerances

`curveCircle` has **no gains of its own**. It runs `distance_kp/ki/kd` against arc length and
`heading_correction_kp/ki/kd` against the arc heading. Only its arrival tolerances are separate,
and they are looser and **absolute** rather than derived from a scale factor:

```cpp
double curve_tolerance_in     = 0.5;
double curve_big_tolerance_in = 1.5;
```

> Looser than a straight drive's — an arc that is half an inch long on its arc length is in the
> right place.

On exit, `correct_angle = start_angle + sweep` — the commanded end heading, **unnormalized**, as
`turnToAngle` leaves it. `normalizeTarget()` rewraps it against the inertial on next use.
---

## 11 · `moveToPoint` and `boomerang` — odometry-driven moves

**File:** `custom/src/motion/point.cpp` (400 lines)

These are the two movements that go to a **coordinate** rather than a distance. Both steer off
`x_pos`/`y_pos`, so both are only as good as odometry is. **If a point move lands somewhere odd,
check the pose before the gains.**

| | `moveToPoint` | `boomerang` |
| --- | --- | --- |
| Arrives at | a point, on whatever heading it takes | a point **and** a commanded heading |
| Aims at | the target itself | a *carrot* that slides onto the target |
| Path | roughly straight | curved, approaching along the final heading |

### 11.1 The distance PID inversion — a subtle, expensive bug

Both moves configure the distance PID like this:

```cpp
pid_distance.setTarget(0);
...
left_output = pid_distance.update(-dist_to_target) * cos(...) * dir;
```

The target is a **fixed zero** and the remaining distance is fed in as the **measurement**
(negated, so the error keeps its old sign):

$$
e = \text{target} - u = 0 - (-d) = d
$$

The error is numerically identical to the obvious arrangement (distance in the target, literal 0
as the input), so **why the inversion?**

> It used to run the other way round … which produced the same error but left the D term **dead**,
> because `pid.cpp` differentiates the MEASUREMENT and the measurement never changed.
> `distance_kd = 8` was contributing exactly nothing.

This is the direct cause of a separate tuning constant existing:

```cpp
// custom/src/config/tuning.cpp
double point_distance_kd = 2;
```

> The split exists because those two point moves ran for a long time with **NO derivative at
> all** … `driveTo` and `curveCircle` pass a real measurement and always had a working D, which is
> what `distance_kd = 8` was tuned against — so dropping it to damp the point moves would have
> detuned the two functions that were already right.
>
> Start low and walk it up: this is the first time these moves have had any derivative, and 8 into
> a loop that has never seen one is a lunge in the other direction.

So: `driveTo` and `curveCircle` use `distance_kd = 8`; `moveToPoint` and `boomerang` use
`point_distance_kd = 2`. Same $k_p$ and $k_i$.

For `boomerang` there is a second reason the inversion is right: **the carrot moves every tick**,
and derivative-on-measurement means those target steps never reach the D term at all.

### 11.2 The cosine projection

```cpp
// moveToPoint
left_output = pid_distance.update(-dist_to_target)
            * cos(degToRad(atan2(x - x_pos, y - y_pos) * 180 / M_PI + add - current_angle))
            * dir;

// boomerang
left_output = pid_distance.update(-carrot_dist * dir)
            * cos(degToRad(carrot_bearing + add - current_angle));
```

The drive command is the distance PID's output **projected onto the robot's current heading**:

$$
u_{\text{drive}} = u_{\text{PID}}\cdot\cos\!\bigl(\beta - h\bigr)
$$

where $\beta$ is the bearing to the target (or carrot), plus 180° when reversing, and $h$ is the
live heading. The behaviour that falls out:

| Bearing error | $\cos$ | Effect |
| --- | ---: | --- |
| 0° — pointing at the target | 1 | full drive |
| 60° | 0.5 | half drive; the heading loop does the rest |
| 90° — target abeam | 0 | **no drive at all** — turn first |
| 180° — target behind | −1 | drive backwards toward it |

`add = dir > 0 ? 0 : 180` makes a reverse move measure its bearing from the robot's *back*, so all
the geometry above holds unchanged.

**This projection is why `stall_min_volts` is 1.5 and not 2.0.** The tuning file records the gap
the higher value left:

> a boomerang finishing beside its carrot projects most of its drive command away through the
> `cos()` term and ends up asking for **~1.7 V at 1.9 inches of error** — too weak to look like a
> stall, too far out to satisfy the arrival tolerance. It sat there for 600 ms waiting for the
> time limit.

### 11.3 The crossing-plane test

```cpp
perpendicular_line = ((y_pos - y) * -cos(degToRad(normalizeTarget(current_angle + add)))
                   <= (x_pos - x) *  sin(degToRad(normalizeTarget(current_angle + add)))
                    + move_exit_tolerance_in);

if(perpendicular_line && !prev_perpendicular_line && dist_to_target < move_cross_check_radius_in) {
  exit_reason = "crossed_line";
  break;
}
prev_perpendicular_line = perpendicular_line;
```

Rearranged, with $\psi$ the direction of travel and $\mathbf{r} = (\text{robot} - \text{target})$:

$$
-\Delta y\cos\psi \le \Delta x \sin\psi + \tau
\iff
-\bigl(\Delta x \sin\psi + \Delta y \cos\psi\bigr) \le \tau
\iff
\mathbf{r}\cdot(\sin\psi,\cos\psi) \ge -\tau
$$

i.e. **"the robot has passed the plane through the target perpendicular to the direction of
travel"**. $(\sin\psi, \cos\psi)$ is the compass forward unit vector (§3.1).

Because the test is written as $\ge -\tau$, a **positive** `move_exit_tolerance_in` shifts the
plane toward the robot and exits **early** by that many inches. It is 0 by default: "keep at 0
unless you deliberately want to stop short."

**Two guards on this test, both from logged failures:**

1. **It only fires on a fresh transition** (`perpendicular_line && !prev_perpendicular_line`), so
   coming into range already past the plane cannot fire it spuriously.
2. **It is only trusted inside `*_cross_check_radius_in` (10 in).** Far out, the robot's distance
   to that plane is a fraction of an inch of odometry noise, and one wobble across reads as an
   arrival. This is especially acute when the approach runs nearly parallel to the plane — exactly
   what happens when a boomerang has to loop around onto its final heading. **Logged firing 13.65
   inches out and 119 degrees off heading.**

The transition is still *tracked* every tick; only the `break` is gated.

`boomerang` uses the commanded final angle `a + add` for $\psi$ rather than the live heading,
"so it triggers on reverse moves too — on those the robot approaches the plane from the other
side."

### 11.4 `boomerang` — the carrot

```cpp
hypotenuse = hypot(x_pos - x, y_pos - y);                     // distance to the TARGET
carrot_x = x - hypotenuse * sin(degToRad(a + add)) * dlead;
carrot_y = y - hypotenuse * cos(degToRad(a + add)) * dlead;
double carrot_dist    = hypot(carrot_x - x_pos, carrot_y - y_pos);
double carrot_bearing = radToDeg(atan2(carrot_x - x_pos, carrot_y - y_pos));
```

$$
\mathbf{c} = \mathbf{p}_{\text{target}} - d_{\text{lead}}\cdot d \cdot (\sin(a+\text{add}),\ \cos(a+\text{add}))
$$

The carrot sits **behind** the target, along the commanded approach direction, at a distance
proportional to how far the robot still has to go.

`dlead` is a **dimensionless fraction**, not a distance:

> How far to lead the target, as a FRACTION of the distance still to go — the carrot sits
> `hypotenuse*dlead` behind the target, so it is dimensionless, not inches. Higher is curvier;
> don't set above 0.6.

Typical values in the autons are 0.4, with 0.15 used once for a gentler approach.

**The self-terminating property:** as $d \to 0$, the lead distance $d_{\text{lead}}\cdot d \to 0$,
so $\mathbf{c} \to \mathbf{p}_{\text{target}}$. The robot chases a point that converges onto the
target *along the final heading*, which is what produces the characteristic hooked approach.

### 11.5 `boomerang`'s heading blend — replacing three phases with one function

This is the most consequential piece of logic in the file.

```cpp
double blended_head = normalizeTarget(carrot_bearing + add);
double blend = 1.0 - hypotenuse / boom_blend_start_in;     // 12.0 in
if(blend < 0) { blend = 0; }
if(blend > 1) { blend = 1; }
blend *= blend;
if(blend > 0) {
  double head_delta = normalizeTarget(a) - blended_head;
  while(head_delta > 180)  { head_delta -= 360; }
  while(head_delta < -180) { head_delta += 360; }
  blended_head += blend * head_delta;
}
head_target = blended_head;
pid_heading.setTarget(head_target);
```

$$
w(d) = \operatorname{clamp}\!\left(1 - \frac{d}{d_{\text{blend}}},\,0,\,1\right)^{\!2},
\qquad
\theta_{\text{target}} = \beta_{\text{carrot}} + w\cdot\operatorname{wrap}_{180}\!\bigl(a - \beta_{\text{carrot}}\bigr)
$$

- $w = 0$ at and beyond $d_{\text{blend}} = 12$ in — pure carrot chasing.
- $w = 1$ at the target — pure final heading.
- **Squared**, so the robot commits to the carrot for most of the approach and the handover
  happens over the last few inches. At $d = 6$ in (half way), $w = 0.25$, not 0.5.

**What it replaced, and why that mattered.** There were three discrete heading sources with
hysteresis between them: carrot bearing, then target bearing inside 8 in, then the raw final angle
inside 6 in. Two separate failures:

1. **The discontinuity.** Each switch was a target step. Logged at **113 V of correction on one
   flip and 230 V on another.** (Derivative-on-measurement, §6.4, independently removes this class
   of failure.)
2. **The worse one — what the last source *did*.** Pinning the heading target to a constant $a$
   *throws away the boomerang*. Residual heading error stops being turned into path curvature and
   gets handed to a stationary heading loop instead, so the robot arrives at the point facing the
   wrong way and then rotates on the spot to fix it. And because the $\cos$ factor (§11.2)
   collapses toward zero as that rotation proceeds, **the linear term vanishes while the
   correction does not**, and the drive ends up commanding $+\max/-\max$ against itself until the
   time limit.

The blend has no such phase, and it is **continuous by construction**: the carrot sits
$d\cdot d_{\text{lead}}$ behind the target along $a+\text{add}$, so as the robot closes, the
carrot bearing $+\text{add}$ *approaches $a$ on its own*. The blend therefore does less work the
better the curve was tracked.

Sizing guidance: raise `boom_blend_start_in` for a longer, gentler turn-in; lower it to hold the
carrot line further in. Below about 6 the handover gets abrupt enough to show up as a flick of
correction at the end.

### 11.6 The slip-speed cap and `getRadius`

```cpp
slip_speed = sqrt(chase_power * getRadius(x_pos, y_pos, carrot_x, carrot_y, current_angle) * 9.8);
if(left_output >  slip_speed) left_output =  slip_speed;
else if(left_output < -slip_speed) left_output = -slip_speed;
```

`getRadius` returns the radius of the circle **through the robot, tangent to its heading, passing
through the carrot** — the pure-pursuit radius:

```cpp
// src/utils.cpp
double getRadius(double x, double y, double x1, double y1, double angle) {
  double delta_x = x1 - x;
  double delta_y = y1 - y;
  double heading_rad = degToRad(angle);
  double cross_track = delta_x * cos(heading_rad) - delta_y * sin(heading_rad);
  if(fabs(cross_track) < 1e-6) return 999;
  double radius = fabs((delta_x * delta_x + delta_y * delta_y) / (2 * cross_track));
  return radius > 999 ? 999 : radius;
}
```

**Derivation.** Work in the robot's body frame: robot at the origin, heading along body $+y$. A
circle tangent to the heading at the origin has its centre on the body $x$-axis at $(\rho, 0)$, so
its equation is

$$
(x - \rho)^2 + y^2 = \rho^2 \quad\Longleftrightarrow\quad x^2 + y^2 = 2\rho x
$$

For the carrot at body coordinates $(x_b, y_b)$ with chord length $L = \sqrt{x_b^2 + y_b^2}$:

$$
\boxed{\ \rho = \frac{L^2}{2 x_b}\ }
$$

and $x_b$ — the **signed cross-track offset** — is the projection of the carrot displacement onto
the robot's right-hand normal $(\cos h, -\sin h)$:

$$
x_b = \Delta x\cos h - \Delta y\sin h
$$

which is exactly `cross_track`. The function returns a **magnitude**: the caller clamps
$|{\text{output}}|$ symmetrically and has no use for the turn direction. `999` stands in for
"straight enough" and is also the ceiling, so the cap cannot come back as an infinity.

**The bug this replaced.** The old form divided by `2 * delta_y * sin(90 - angle)`, i.e.
$2\,\Delta y\cos h$ — the cross-track term **with the $-\Delta x\sin h$ half missing**. Two ways
that bit:

1. **Carrot dead ahead** ($\Delta x = 0$, $h = 0$): the true radius is infinite and nothing should
   be clamped, but that form returned $\Delta y^2/(2\Delta y) = d/2$, so the cap came out at
   $\sqrt{2 \cdot (d/2) \cdot 9.8} = \sqrt{9.8\,d}$ — **3.1 V at one inch**, throttling the drive
   exactly when it was closest and going straight.
2. In the quadrants where the denominator went negative, the caller's `sqrt()` produced **NaN**,
   every comparison against it was false, and **the clamp silently did nothing** — which is why
   the behaviour changed with the quadrant of the final angle.

**On the formula itself.** $\sqrt{k\,\rho\,g}$ is the shape of the physical relation between
cornering radius, lateral acceleration, and speed — $v_{\max} = \sqrt{a_{\text{lat}}\rho}$ — but
the result here is compared against a *voltage*, and `9.8` is metric gravity used with inches. It
is a **tuned heuristic with a physically motivated shape**, not a calibrated speed limit.
`chase_power = 2` is described as "controls slipping during boomerang movements. Decrease if
boomerang drifts and is inconsistent; increase for more speed through the curve."

Where it actually bites, at `chase_power = 2`:

| Radius $\rho$ | Cap $\sqrt{2\rho\cdot 9.8}$ | Effect |
| ---: | ---: | --- |
| 999 (straight) | 140 V | never clamps |
| 20 in | 19.8 V | never clamps |
| 10 in | 14.0 V | never clamps |
| 5 in | 9.9 V | bites below 12 V |
| 2 in | 6.3 V | strong clamp |
| 1 in | 4.4 V | very strong clamp |

So it is inactive on gentle curves and only engages on genuinely tight ones — which is the
intended behaviour.

The clean, dimensionally honest version of this idea is in the trajectory generator, which uses
the real lateral-acceleration limit $v \le \sqrt{a_{\text{lat}}/|\kappa|}$ (§15.5).

### 11.7 Speed ramp and overturn

```cpp
double effective_max = max_output;
if(slow_dist > 0 && hypotenuse < slow_dist) {
  effective_max = slow_output + (max_output - slow_output) * (hypotenuse / slow_dist);
}
```

$$
V_{\max}(d) = V_{\text{slow}} + (V_{\max} - V_{\text{slow}})\cdot\frac{d}{d_{\text{slow}}}
\qquad\text{for } d < d_{\text{slow}}
$$

A linear ramp of the voltage **cap** from `max_output` at `slow_dist` down to `slow_output` at the
target. Defaults are `slow_dist = 0` (disabled) and `slow_output = 4`.

```cpp
overturn_value = fabs(left_output) + fabs(correction_output) - effective_max;
if(overturn_value > 0 && overturn) {
  if(left_output > 0) left_output -= overturn_value;
  else                left_output += overturn_value;
}
```

When the drive term plus the heading correction would exceed the cap, `overturn` **reduces the
drive term** so the correction survives intact. It gives the *turn* priority over the *drive* —
which is the right trade when the robot is badly off-line, since driving hard in the wrong
direction is worse than not driving.

Both moves take `overturn` as a parameter, defaulting to `false`.

### 11.8 Termination and the `correct_angle` guard

`boomerang` can end five ways, and only some of them count as having got there:

```cpp
if(exit_radius > 0 && hypotenuse <= exit_radius) {
  exit_reason = "exit_radius";
  // Deliberately NOT reached_target.
  break;
}
...
if(perpendicular_line && !prev_perpendicular_line && hypotenuse < boom_cross_check_radius_in) {
  exit_reason = "crossed_line";  reached_target = true;  break;
}
...
if(exit && hypotenuse < boom_arrive_radius_in) {         // 1.5 in
  exit_reason = "arrive_radius";  reached_target = true;  break;
}
...
if(!exit_reason) {
  reached_target = pid_distance.targetArrived();
  exit_reason = reached_target ? "arrived" : "timeout";
}
```

and then, critically:

```cpp
correct_angle = reached_target ? a : getInertialHeading();
```

> Only claim the commanded heading if the move actually got there. A move that stalled or ran out
> of clock can be a long way off `a`, and leaving `correct_angle` at a heading the robot is 110
> degrees away from hands the next `driveTo` a **spin** instead of a drive — which is how a single
> failed boomerang takes the rest of the routine with it.

The same defensive rule appears in `path::follow()`:

```cpp
correct_angle = completed ? mathToCompass(tr.s[tr.n-1].theta) : getInertialHeading();
```

**`boom_arrive_radius_in` history.** It was 1 inch while the check was gated behind the old
final-heading phase — a radius the robot could not reach once that phase had it rotating on the
spot, so the move ran to its time limit instead. The check is ungated now, and the blend means the
robot arrives already pointing the right way, so a looser 1.5 in no longer costs heading.

### 11.9 Two distinct early exits — don't confuse them

| Parameter | Shape | Fires when |
| --- | --- | --- |
| `exit_radius` (argument) | a **plain radius** around the target | robot within that distance, **from any direction**, in **every** heading phase |
| `move_exit_tolerance_in` / `boom_exit_tolerance_in` | shifts the **perpendicular plane** | an along-track offset that can only fire once the robot has driven far enough forward |
| `boom_arrive_radius_in` | radius, `exit = true` only | boomerang's settling tolerance |

### 11.10 Other refinements in these functions

**One `hypot` per tick.** The loop used to take five; the pose does not change inside an
iteration, so they were all the same number.

**Heading correction stays on all the way in.**

> Switching it off near the target would leave the last stretch steered open-loop, and whatever
> heading error the robot carried into it becomes lateral error at the point.

**The heading target latches inside `move_close_radius_in` (8 in)** for `moveToPoint`:

```cpp
if(dist_to_target > move_close_radius_in) {
  head_target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
  pid_heading.setTarget(head_target);
}
```

Inside that radius the bearing to the target swings wildly, and is meaningless once the robot is
sitting on the point, so the target stops following it and holds the last good bearing.

---

## 12 · The stall watchdog

**File:** `custom/src/motion/stall.cpp` (72 lines)

Every motion primitive arms it with `stallReset()` and calls `stallCheck()` once per tick with the
volts it just commanded.

```cpp
bool stallCheck(double left_v, double right_v) {
  if (stall_timeout_msec <= 0) return false;
  double now = Brain.timer(msec);
  double dt = now - stall_prev_t;
  if (dt < stall_window_msec) return false;              // 50 ms window

  double h = getInertialHeading();
  double vel   = hypot(x_pos - stall_prev_x, y_pos - stall_prev_y) / (dt / 1000.0);
  double omega = fabs(h - stall_prev_h) / (dt / 1000.0);
  stall_prev_x = x_pos;  stall_prev_y = y_pos;  stall_prev_h = h;  stall_prev_t = now;

  bool asking = fabs(left_v) > stall_min_volts || fabs(right_v) > stall_min_volts;
  if (asking && vel < stall_min_vel_in_s && omega < stall_min_omega_deg_s) {
    if (stall_still_since < 0) stall_still_since = now;
    return now - stall_still_since >= stall_timeout_msec;
  }
  stall_still_since = -1;
  return false;
}
```

The condition is:

$$
\text{stalled} \iff
\Bigl(\max(|V_L|,|V_R|) > 1.5\ \text{V}\Bigr)
\wedge \Bigl(v < 1.0\ \text{in/s}\Bigr)
\wedge \Bigl(|\omega| < 8\ \text{°/s}\Bigr)
$$

held continuously for `stall_timeout_msec = 350` ms.

**It watches the POSE, not motor current.** The reasoning:

> from the motors' side a robot pinned against a field wall, a robot whose target is inside that
> wall, and a robot wedged on a goal all look the same — and all three want the same answer, which
> is to give up and hand over to the next movement.

**Rotation counts as moving.** A point move that starts badly out of line spends its first stretch
turning on the spot with almost no linear velocity, and *that is the algorithm working, not a
stall*.

**It measures over a 50 ms window, not a single tick**, because over one tick the pose barely
changes even at speed and encoder quantisation is most of it.

**Sizing notes:**

- `stall_timeout_msec = 350`. Below ~250 the normal hesitation as a heavy robot changes direction
  starts to look like a stall.
- `stall_min_volts = 1.5` rather than 2.0 — see §11.2 for the boomerang case that motivated it.
  "Do not push this much lower; a genuine slow creep to the last half inch lives just underneath
  it."
- This is **not an accuracy setting, it is a time-budget one**: a robot told to drive to a
  coordinate inside a wall will otherwise sit there commanding volts until its time limit expires,
  spending seconds of auton going nowhere.

**The follower gates it on reference speed:**

```cpp
// custom/src/path/ramsete.cpp
if (fabs(ref.v) > follow_stall_min_ref_v && stallCheck(left_output, right_output)) { ... }
```

because "a corner the profile deliberately slowed to 5 in/s looks exactly like a stall to a
watchdog that only knows the robot is barely moving while volts are being commanded."

---

## 13 · Wall resets — snapping the pose off a field wall

**Files:** `custom/src/motion/wall-reset.cpp` (295 lines),
`custom/src/motion/field-model.cpp` (87 lines)

Four public entry points — `resetPositionFront/Back/Left/Right()` — all thin wrappers over one
function, each looking its sensor up in the shared table of §14.4:

```cpp
static bool resetWith(int which) {
  motion::WallSensorConfig c = motion::wallSensorConfig(which);
  return resetPositionWithSensor(*c.dev, c.off_x, c.off_y, c.angle_offset_deg, field_half_size);
}
bool resetPositionFront() { return resetWith(motion::WS_FRONT); }
bool resetPositionBack()  { return resetWith(motion::WS_BACK);  }
bool resetPositionLeft()  { return resetWith(motion::WS_LEFT);  }
bool resetPositionRight() { return resetWith(motion::WS_RIGHT); }
```

**Each corrects ONE axis — X or Y, never both, and never the heading.** That is not a limitation
of the implementation, it is the information content of the measurement: one range to one flat
wall constrains the robot's distance from that wall and nothing else, and says nothing at all
about heading.

Each returns `true` **only if the pose was actually corrected**, so a routine that depends on the
snap can check rather than assume.

> **This section describes the whole story for a match auton.** A routine can additionally enable
> the particle filter of §14 (none does at the moment), which reuses this file's sensor table, ray-cast and cone model but
> fuses all four sensors continuously and corrects both axes. The two coexist; §14.1 is the
> comparison and §14.13 explains why they do not fight.

### 13.1 The three ideas that make an angled reset work

**The robot does not have to be square to the wall.** Three things make that possible, and all
three matter:

1. **WHICH WALL — by ray-cast, not by quadrant.** The beam is ray-cast from the sensor's estimated
   field position, and the wall it actually *reaches* is the wall used. Bucketing the heading into
   90° quadrants — the obvious version — picks the wall the sensor points *toward*, which near a
   corner is not the wall the beam *hits*. The ray-cast also knows *where along* the wall the beam
   lands, which is what makes the corner check possible.
2. **CONE, NOT RAY.** A ToF sensor does not measure along its axis — it lights a cone and reports
   the nearest strong return inside it.
3. **KNOWING WHEN TO REFUSE.** Angle costs signal and multiplies error, and a distance sensor
   cannot tell a wall from a robot parked against one.

### 13.2 The cone model, derived

Let $p$ be the true perpendicular distance from the sensor to the wall, $i$ the incidence angle
between the beam axis and the wall normal, and $\gamma$ the cone half-angle
(`wall_reset_cone_half_angle_deg = 12.5°`).

A ray leaving the sensor at angle $\phi$ from the wall normal strikes the wall at range
$p/\cos\phi$. The cone spans $\phi \in [i - \gamma,\ i + \gamma]$. The sensor reports the
**nearest** return in the cone, which is the ray closest to the normal:

$$
\phi^\star = \max(0,\ i - \gamma)
\qquad\Longrightarrow\qquad
\text{reading} = \frac{p}{\cos\phi^\star}
\qquad\Longrightarrow\qquad
\boxed{\ p = \text{reading}\cdot\cos\bigl(\max(0,\ i - \gamma)\bigr)\ }
$$

```cpp
double effective_deg = hit_incidence_deg - wall_reset_cone_half_angle_deg;
if (effective_deg < 0) effective_deg = 0;
double perpendicular = reading * cos(degToRad(effective_deg));
```

So **while the incidence is inside the cone half-angle, the reading already IS the perpendicular
distance** — no correction at all. Only past that does it stretch, as $1/\cos(i-\gamma)$.

Setting `wall_reset_cone_half_angle_deg = 0` reverts to the naive
$p = \text{reading}\cdot\cos(i)$ model, **which over-corrects at small angles and under-corrects
at large ones**.

*To measure yours:* park square to a wall at a known distance, log the reading, then rotate in
place in 5° steps. The angle at which the reading first starts climbing is your half-angle.

### 13.3 Gate 1 — hold still (with a wait, not a refusal)

```cpp
double settle_start = Brain.timer(msec);
while (Brain.timer(msec) - settle_start < wall_reset_settle_msec) {     // 150 ms
  bool fast     = wall_reset_max_speed_in_s   > 0 && fabs(robot_vel_in_s)     > wall_reset_max_speed_in_s;
  bool spinning = wall_reset_max_omega_deg_s  > 0 && fabs(robot_omega_deg_s)  > wall_reset_max_omega_deg_s;
  if (!fast && !spinning) break;
  wait(motion_tick_msec, msec);
}
if (... still fast ...)     return rejectReset("moving, %.1f in/s");
if (... still spinning ...) return rejectReset("turning, %.0f deg/s");
```

Why a gate at all: "The range, the heading and the pose are read over a few milliseconds. While
the robot moves they describe three different instants and the reset quietly absorbs the
difference."

Why it **waits** rather than refusing outright: resets are almost always called the instant a move
ends, and the velocity estimate is filtered with a ~28 ms time constant (§5.3), so it **trails the
robot's real stop by a few ticks**. Without the wait a perfectly good reset gets thrown out for
motion that already finished. It costs nothing when the robot is already still.

Thresholds: 3.0 in/s and 20 °/s. Either can be set to 0 to disable that gate.

### 13.4 Gate 2 — a reading worth standing behind

```cpp
int n_want = clamp(wall_reset_samples, 1, WALL_RESET_MAX_SAMPLES);   // 5, capped at 21
double samples[WALL_RESET_MAX_SAMPLES];
int n_got = 0;
for (int i = 0; i < n_want; i++) {
  if (i) wait(motion_tick_msec, msec);
  if (!sensor.isObjectDetected()) continue;
  double r = sensor.objectDistance(inches);
  if (r <= 0 || r > wall_reset_max_range_in) continue;                 // 100 in
  if (wall_reset_min_signal > 0 && sensor.objectRawSize() < wall_reset_min_signal) continue;
  samples[n_got++] = r;
}
if (n_got < (n_want + 1) / 2) return rejectReset("only %d/%d readings usable");
// spread check
if (wall_reset_max_spread_in > 0 && spread > wall_reset_max_spread_in) return rejectReset(...);  // 1.0 in
double reading = medianOf(samples, n_got);
```

- The **median** survives a single dropout.
- The **spread** catches the robot still rocking on its wheels, or a beam grazing an edge and
  flicking between a near object and the wall behind it.
- At least **half** the requested samples must be usable.

`WALL_RESET_MAX_SAMPLES` is a `#define` rather than an `extern` because it sizes a stack array;
`wall_reset_samples` is the tunable and is clamped to it. `medianOf` uses an insertion sort — "n
is small and bounded, so the insertion sort is the cheap answer."

### 13.5 Where the sensor is, and where it is looking

```cpp
double theta_rad = degToRad(getInertialHeading());
double off_x = ( s_x * cos(theta_rad)) + (s_y * sin(theta_rad));
double off_y = (-s_x * sin(theta_rad)) + (s_y * cos(theta_rad));
double sensor_x = x_pos + off_x;
double sensor_y = y_pos + off_y;

double beam_rad = degToRad(getInertialHeading() + sensor_angle_offset);
double dir_x = sin(beam_rad), dir_y = cos(beam_rad);
```

The mounting offset $(s_x, s_y)$ is in body coordinates — $s_x$ positive to the **right**, $s_y$
positive toward the **front** — and is rotated into the field frame by exactly the transform
derived in §5.1:

$$
\begin{bmatrix}\text{off}_x\\ \text{off}_y\end{bmatrix}
=
\begin{bmatrix}\cos\theta & \sin\theta\\ -\sin\theta & \cos\theta\end{bmatrix}
\begin{bmatrix}s_x\\ s_y\end{bmatrix}
$$

`sensor_angle_offset` is which way the sensor points relative to the robot's front: 0 = front,
90 = right, 180 = back, 270 = left.

Current mounting offsets:

| Sensor | $s_x$ (in) | $s_y$ (in) | Points |
| --- | ---: | ---: | --- |
| front | +6.5 | +3.60 | 0° |
| back | +5.25 | −4.75 | 180° |
| left | −6.5 | −3.75 | 270° |
| right | +6.5 | −3.75 | 90° |

### 13.6 Gate 3 — the ray-cast

This lives in `field-model.cpp` as `motion::castRayToWall()`, shared verbatim with MCL (§14.4):

```cpp
// custom/src/motion/field-model.cpp
static const double wall_nx[4] = {0, 1, 0, -1};   // N(+Y), E(+X), S(-Y), W(-X)
static const double wall_ny[4] = {1, 0, -1, 0};   // each by its OUTWARD normal

for (int w = 0; w < 4; w++) {
  double approach = dir_x * wall_nx[w] + dir_y * wall_ny[w];    // = cos(incidence)
  if (approach <= 1e-6) continue;                               // pointing away
  double gap = half_field_in - (sensor_x * wall_nx[w] + sensor_y * wall_ny[w]);
  if (gap <= 0) continue;                                       // already past it
  double t = gap / approach;
  if (hit.wall >= 0 && t >= hit.t) continue;                    // a nearer wall wins
  hit.wall = w;  hit.t = t;  hit.approach = approach;
}
```

```cpp
// custom/src/motion/wall-reset.cpp
motion::WallHit hit = motion::castRayToWall(sensor_x, sensor_y, dir_x, dir_y, half_field_in);
if (hit.wall < 0) return rejectReset("beam finds no wall");
```

Standard ray–plane intersection. For a wall with outward unit normal $\mathbf{n}$ at signed
distance $H$ from the origin, and a ray $\mathbf{s} + t\,\mathbf{d}$:

$$
(\mathbf{s} + t\mathbf{d})\cdot\mathbf{n} = H
\quad\Longrightarrow\quad
t = \frac{H - \mathbf{s}\cdot\mathbf{n}}{\mathbf{d}\cdot\mathbf{n}}
$$

and since both $\mathbf{d}$ and $\mathbf{n}$ are unit vectors,
$\mathbf{d}\cdot\mathbf{n} = \cos i$ **directly** — the incidence angle comes free from the same
dot product used for the intersection.

**The nearest wall the beam is pointed at is the answer or there is no answer.** A wall that fails
the corner check must not hand the reset off to the wall behind it — the beam never gets that far.

### 13.7 The corner check

```cpp
// field-model.cpp computes `along`; wall-reset.cpp applies the margin
hit.along = (wall_nx[hit.wall] != 0) ? (sensor_y + hit.t * dir_y)
                                     : (sensor_x + hit.t * dir_x);
...
if (fabs(hit.along) > half_field_in - wall_reset_corner_margin_in) {     // 4.0 in
  return rejectReset("beam lands %.1f in along the %s wall, too near a corner");
}
```

The impact point is $\mathbf{s} + t\mathbf{d}$; the coordinate *along* the wall is whichever of
its components is not pinned by the wall itself. At an angle the beam walks a long way sideways,
and **near the end of a wall it slips into the corner and ranges on the adjoining one instead —
plausible-looking and completely wrong.**

Note the self-reference this creates, acknowledged in the header:

> The ray-cast and the corner check read the current pose estimate — the same estimate being
> corrected. That is fine for choosing a wall (an error big enough to change the answer is an
> error big enough to fail `wall_reset_max_correction_in`) but it is why the corner margin wants
> to be comfortably larger than the pose error you actually expect.

This circularity is the structural limit a particle filter removes: MCL ray-casts from **each
particle** rather than from the estimate under correction, so nothing about the answer is assumed
before the sensors vote (§14.1). Its *gates* still read the pose, for the same reason and with the
same justification as here — see §14.7.

### 13.8 Gate 4 — incidence

```cpp
double hit_incidence_deg = radToDeg(acos(hit_approach > 1.0 ? 1.0 : hit_approach));
if (hit_incidence_deg > wall_reset_max_incidence_deg) {     // 40 deg
  return rejectReset("incidence %.0f deg > %.0f");
}
```

Two independent reasons for the 40° limit:

1. **Specular reflection.** Past roughly 40° a ToF return off a smooth field wall goes specular —
   most of the light bounces away instead of back — and what comes back is whatever the cone
   clipped, not the wall.
2. **Error amplification.** The $1/\cos$ stretch is steep enough by then that **a 2° inertial
   error is worth an inch of pose**.

The `> 1.0` guard before `acos` handles floating-point overshoot of the unit interval, which would
otherwise return NaN.

### 13.9 The correction

```cpp
bool resetting_x = (hit.nx != 0);
double wall_sign = resetting_x ? hit.nx : hit.ny;
double new_pos = wall_sign * (half_field_in - perpendicular) - (resetting_x ? off_x : off_y);
```

(`WallHit` carries the hit wall's outward normal so the caller does not re-derive it from a table
it no longer owns.)

The sensor's coordinate along the wall's outward normal is $H - p$, signed by which wall:

$$
c_{\text{sensor}} = \operatorname{sgn}_{\text{wall}}\cdot(H - p)
\qquad\Longrightarrow\qquad
c_{\text{robot}} = c_{\text{sensor}} - \text{off}
$$

For the **N** wall ($\mathbf{n} = (0,1)$, sign $+1$): $y_{\text{sensor}} = H - p$, so
$y_{\text{robot}} = H - p - \text{off}_y$. For the **S** wall (sign $-1$):
$y_{\text{sensor}} = -(H - p)$. One expression covers all four.

Which axis is corrected is determined by **which wall the beam hit**, not by which sensor was
used — a front sensor on a robot facing the E wall corrects **X**.

### 13.10 Gate 5 — does the answer make sense?

```cpp
double correction = new_pos - (resetting_x ? x_pos : y_pos);
if (fabs(new_pos) > half_field_in) return rejectReset("%c=%.1f is off the field");
if (wall_reset_max_correction_in > 0 && fabs(correction) > wall_reset_max_correction_in) {  // 8 in
  return rejectReset("%c off by %.1f in, expected %.1f in of wall, read %.1f");
}
```

> Most likely the beam found a robot, a goal or a stack rather than the wall. Trusting it would be
> worse than keeping the odometry.

Raise `wall_reset_max_correction_in` for a *seeding* reset at the start of a routine where the
pose really can be that wrong; 0 disables it.

### 13.11 Applying it, and why every rejection is loud

```cpp
motion::pose_fix_dx = resetting_x ? correction : 0;
motion::pose_fix_dy = resetting_x ? 0 : correction;
motion::pose_fix_pending = true;
double start = Brain.timer(msec);
while (motion::pose_fix_pending && Brain.timer(msec) - start < odom_request_timeout_msec) {
  wait(5, msec);
}
if (motion::pose_fix_pending) { /* direct write fallback, mirroring setPos() */ }
```

Applied as a **delta through the odom loop** (§5.5), with a direct-write fallback if no tracker is
running.

Every gate leaves through one function:

```cpp
static bool rejectReset(const char* why) {
  char buf[160];
  snprintf(buf, sizeof(buf), "POSE RESET REJECTED (%s)", why);
  telemetry::motionMark(buf);
  return false;
}
```

> a rejected reset is never silent: returning quietly leaves the pose at whatever `setPos()`
> guessed and nothing in the log distinguishes that from a reset that ran and agreed — **which is
> how a start position ends up inches out with every move after it inheriting the error.**

A successful reset is equally loud:

```
pose reset applied (Y +1.24 in, S wall, 7 deg, read 12.50)
```

### 13.12 Complete gate summary

| # | Gate | Constant | Value | Rejects |
| --- | --- | --- | ---: | --- |
| 1a | translating | `wall_reset_max_speed_in_s` | 3.0 in/s | pose/range/heading sampled at different instants |
| 1b | rotating | `wall_reset_max_omega_deg_s` | 20 °/s | same |
| 1c | settle wait | `wall_reset_settle_msec` | 150 ms | *(not a rejection — waits for 1a/1b)* |
| 2a | enough samples | `wall_reset_samples` | 5 (≥3 usable) | dropouts |
| 2b | spread | `wall_reset_max_spread_in` | 1.0 in | rocking, grazing an edge |
| 2c | range | `wall_reset_max_range_in` | 100 in | lost target (~9999 mm) |
| 2d | signal | `wall_reset_min_signal` | 0 (disabled) | weak return |
| 3 | beam finds a wall | — | — | pointing away / already past |
| 4 | corner margin | `wall_reset_corner_margin_in` | 4.0 in | ranging on the adjoining wall |
| 5 | incidence | `wall_reset_max_incidence_deg` | 40° | specular return, error amplification |
| 6a | on the field | `field_half_size` | 70.25 in | absurd answer |
| 6b | correction size | `wall_reset_max_correction_in` | 8.0 in | beam found a robot/goal/stack |
---

## 14 · Monte Carlo Localization — continuous pose correction from four walls

**Files:** `custom/include/motion/mcl.h` (55 lines), `custom/src/motion/mcl.cpp` (424 lines),
`custom/src/motion/field-model.cpp` (87 lines)

A particle filter over $(x, y)$ that fuses all four wall distance sensors into the odometry pose
**continuously**, instead of once per explicit call. **No routine enables it at the moment** — the
old `skills1()` was the only one that did, and it has been deleted. Turning it on is two lines at the
top of a routine (the snippet below); everything else keeps using the wall resets alone.

### 14.1 Why the wall resets were not enough

§13 is a good measurement pipeline attached to a deliberately narrow estimator. Its limits are
structural, not tuning:

| Wall reset | MCL |
| --- | --- |
| Corrects **one axis** — the information in one range to one flat wall | Fuses up to **four** ranges simultaneously; two non-parallel walls constrain both axes |
| Runs **only when called**, at a point the routine author chose | Runs **every 40 ms**, so drift is corrected as it accumulates rather than after it has cost a move |
| Requires the robot to be **stopped** (gates 1a/1b) | Runs while driving; no motion gate at all |
| **Discards** a reading that fails any gate — one bad beam, no correction | A rejected beam removes one term from the likelihood; the other three still carry |
| Ray-casts from **the pose it is correcting** (Appendix C.1) | Ray-casts from **each particle**, which is what removes the circularity |

That last row is the conceptual heart of it. A wall reset asks *"given where I think I am, what
should this sensor read, and how far off is it?"* — and the answer is only as good as the guess it
started from. A particle filter inverts the question: it asks *"which of these 200 candidate
positions would have produced the reading I actually got?"* Nothing is assumed about the answer
before the sensors vote.

### 14.2 The Bayes filter, and what a particle *is*

MCL is the sampled form of the recursive Bayesian estimator. Writing $\mathbf{x}_t$ for the pose,
$\mathbf{u}_t$ for the odometry increment and $\mathbf{z}_t$ for the sensor readings, the exact
recursion is

$$
\underbrace{p(\mathbf{x}_t \mid \mathbf{z}_{1:t})}_{\text{posterior}}
\;\propto\;
\underbrace{p(\mathbf{z}_t \mid \mathbf{x}_t)}_{\text{measurement}}
\int
\underbrace{p(\mathbf{x}_t \mid \mathbf{x}_{t-1}, \mathbf{u}_t)}_{\text{motion}}\,
p(\mathbf{x}_{t-1} \mid \mathbf{z}_{1:t-1})\;\mathrm{d}\mathbf{x}_{t-1}
$$

That integral has no closed form here — the measurement model contains a ray-cast against four
walls, which is piecewise and non-differentiable at every corner and at every wall changeover. A
Kalman filter would have to linearize it and would be wrong exactly where it matters.

The particle filter sidesteps it by representing the whole distribution as a **weighted sample
set**:

$$
p(\mathbf{x}_t \mid \mathbf{z}_{1:t}) \;\approx\; \sum_{i=1}^{N} w_t^{[i]}\,\delta\!\left(\mathbf{x}_t - \mathbf{x}_t^{[i]}\right),
\qquad \sum_i w_t^{[i]} = 1
$$

A **particle** is therefore nothing more exotic than one guess at where the robot is, carrying a
number saying how plausible that guess currently looks. 200 of them approximate the posterior; the
integral above becomes "move every particle", and the multiplication by the measurement likelihood
becomes "reweight every particle".

```cpp
// custom/src/motion/mcl.cpp -- fixed static storage, no heap anywhere
static double px[MCL_MAX_PARTICLES], py[MCL_MAX_PARTICLES];   // the guesses
static double pw[MCL_MAX_PARTICLES];                          // their weights
static double px2[MCL_MAX_PARTICLES], py2[MCL_MAX_PARTICLES]; // resample scratch
```

`MCL_MAX_PARTICLES` (300) is a `#define` for the same reason `WALL_RESET_MAX_SAMPLES` is — it
sizes arrays — and `mcl_particles` (200) is the tunable, clamped to it by `particleCount()`.
Five arrays × 300 doubles = **12 KB of `.bss`**, which sits alongside the trajectory buffer's 16 KB
in the budget of §2.4. Nothing is allocated at run time.

### 14.3 What is estimated, and what is not

**Particles carry $x$ and $y$ only. Heading is the IMU's, and MCL never touches it.** Every
particle shares one heading, read once per update from `getInertialHeading()`.

This is a deliberate scope cut with three payoffs:

1. **Dimensionality.** Particle count for a given resolution grows roughly exponentially in state
   dimension. A 2-D filter that is well-populated at 200 particles would want something in the
   high hundreds to low thousands at 3-D — on a core already running eleven 10 ms loops (§4.3).
2. **No write-back path is needed.** There is no heading variable to correct: `getInertialHeading()`
   returns `inertial_sensor.rotation()` live (§3.6), so estimating heading would mean either calling
   `setRotation()` from a background thread — fighting whatever move is steering at the time — or
   introducing a heading-offset global that all ~25 readers must respect.
3. **The IMU is good enough over a skills run.** Heading drift is what MCL cannot fix and does not
   pretend to; §14.13 quantifies what it costs.

The cost is real and worth stating plainly: **a heading error feeds straight into every beam
projection.** At 40 in of range, 1° of IMU error moves the predicted wall distance by
$40\sin(1°) \approx 0.7$ in, which the filter has no way to attribute to heading rather than
position. The incidence gate and the range-scaled $\sigma$ absorb small drift; a genuinely drifted
IMU produces a confidently wrong estimate. Heading particles are the natural v2 and are explicitly
out of scope.

### 14.4 The shared field model

The ray-cast that was inlined in `wall-reset.cpp` is now `motion::castRayToWall()` in
`field-model.cpp`, used unchanged by both systems — a fix to the geometry is now a fix to both.

```cpp
// custom/include/motion/internal.h
struct WallHit {
  int wall;         // 0=N(+Y) 1=E(+X) 2=S(-Y) 3=W(-X); -1 = beam finds no wall
  double t;         // along-beam distance to that wall, inches
  double approach;  // beam dir dot wall outward normal = cos(incidence)
  double along;     // coordinate along the wall where the beam lands
  double nx, ny;    // the hit wall's outward normal (0 if no hit)
};

WallHit castRayToWall(double sensor_x, double sensor_y, double dir_x,
                      double dir_y, double half_field_in);
```

The body is the loop derived in §13.6, verbatim, plus the `along` computation from §13.7 and the
normal — `wall-reset.cpp` used to read `wall_nx[hit_wall]` directly to decide which axis it was
correcting, so the struct carries the normal rather than making the caller re-derive it.

The four sensors' hardcoded wrapper arguments became a table:

```cpp
// custom/include/motion/internal.h
struct WallSensorConfig {
  vex::distance* dev;
  double off_x, off_y;      // mounting offset from robot centre, inches
  double angle_offset_deg;  // 0 front, 90 right, 180 back, 270 left
};
enum { WS_FRONT = 0, WS_RIGHT = 1, WS_BACK = 2, WS_LEFT = 3, WS_COUNT = 4 };
WallSensorConfig wallSensorConfig(int which);
```

It is built from the live tuning globals on every call rather than being a `static const`, so
editing a mounting offset in `tuning.cpp` still takes effect without a special case. The wall-reset
wrappers collapsed to one line each:

```cpp
// custom/src/motion/wall-reset.cpp
static bool resetWith(int which) {
  motion::WallSensorConfig c = motion::wallSensorConfig(which);
  return resetPositionWithSensor(*c.dev, c.off_x, c.off_y, c.angle_offset_deg, field_half_size);
}
bool resetPositionFront() { return resetWith(motion::WS_FRONT); }
bool resetPositionBack()  { return resetWith(motion::WS_BACK);  }
bool resetPositionLeft()  { return resetWith(motion::WS_LEFT);  }
bool resetPositionRight() { return resetWith(motion::WS_RIGHT); }
```

`resetPositionWithSensor()`'s signature is unchanged, so `include/motor-control.h` and every call
site in `autons.cpp` are untouched. **The refactor is behaviour-preserving**: same gates, same
order, same telemetry strings — which is what makes it verifiable by running an existing auton and
diffing the log (§14.13, step 1).

### 14.5 One update, in order

```
updateOnce(dt):
  1. motion update      particles += odometry delta (less our own corrections) + noise
  2. shared precompute  one heading -> 4 sensor offsets, 4 beam directions
  3. per-sensor gates   read, validate, cone-correct, obstruction-gate   -> n_valid beams
  4. weighting          per particle x per valid beam: ray-cast, score, multiply
  5. lost-cloud check   is every particle at the outlier floor?
  6. normalise, estimate, effective sample size
  7. resample if degenerate, then inject a few scattered particles
  8. correction         post a capped fraction of (estimate - pose) to the odom loop
```

Steps 2 and 3 happen **once per update**, not once per particle. That is the single most important
performance property of the design and it follows directly from §14.3: since every particle shares
the IMU heading, every beam direction and every sensor mounting rotation is identical across the
cloud.

```cpp
// custom/src/motion/mcl.cpp -- computed ONCE, then reused by all 200 particles
double h = getInertialHeading();
double th = degToRad(h);
double cos_th = cos(th), sin_th = sin(th);
...
double off_x = c.off_x * cos_th + c.off_y * sin_th;      // the §13.5 rotation
double off_y = -c.off_x * sin_th + c.off_y * cos_th;
double beam = degToRad(h + c.angle_offset_deg);
double dir_x = sin(beam), dir_y = cos(beam);
```

Done per particle instead, this would be $200 \times 4 \times (2\sin + 2\cos + \arccos) = 4000$
transcendental calls per update; done per tick it is **20**. What remains inside the particle loop
is one `castRayToWall` (four dot products and a divide) and one `exp` per beam.

### 14.6 The motion model, and the correction ledger

The prediction step moves every particle by the odometry increment and spreads the cloud to
represent the fact that the increment is not exactly right.

The subtlety is extracting that increment. `x_pos` moves for **three** different reasons, and MCL
must treat them differently:

| Source of a change in `x_pos` | Should the cloud follow it? |
| --- | --- |
| Real robot motion integrated by the tracker | **Yes** — that is the motion model's input |
| A wall reset's `pose_fix_*` delta (§5.5) | **Yes** — it is independent evidence; the cloud should move with it and then argue if it disagrees |
| MCL's own `mcl_fix_*` correction | **No** — absorbing it would apply the correction twice |

If the third case were mishandled the filter would chase itself: it posts a correction, sees the
pose move, interprets that as the robot having driven, moves the whole cloud by the same amount,
and finds the same disagreement again next tick. The estimate would slide indefinitely.

The fix is a **ledger**, and the `mcl_fix_pending` flag doubles as its receipt:

```cpp
// custom/src/motion/mcl.cpp
bool ledger_clear = !motion::mcl_fix_pending;
double consumed_dx = 0, consumed_dy = 0;
if (ledger_clear) {                 // the odom loop has applied it: it is now inside x_pos
  consumed_dx = posted_dx;
  consumed_dy = posted_dy;
  posted_dx = 0;                    // ...and it is subtracted exactly once
  posted_dy = 0;
}
double cur_x = x_pos, cur_y = y_pos;
double motion_dx = cur_x - last_x - consumed_dx;
double motion_dy = cur_y - last_y - consumed_dy;
last_x = cur_x;  last_y = cur_y;
```

While the flag is still set the correction has *not* reached `x_pos` yet, so nothing is subtracted
and nothing is forgotten — the ledger simply waits. MCL also refuses to post a new correction while
one is outstanding, which keeps `posted_*` a scalar rather than a queue.

A delta too large to be real motion is a `setPos()`:

```cpp
double dist = sqrt(motion_dx*motion_dx + motion_dy*motion_dy);
if (dist > mcl_reseed_jump_in) {                    // 8 in in 40 ms = 200 in/s
  initialize(cur_x, cur_y, mcl_seed_spread_in);     // re-seed, do not chase
  return;
}
```

This is why **no hook into `setPos()` was needed** and `odometry.cpp`'s override protocol (§5.4) is
untouched: a pose override is simply detected by its own impossibility.

The cloud then spreads by a noise term proportional to how far it moved and how hard it turned:

$$
\sigma_{\text{motion}} = \underbrace{\texttt{mcl\_noise\_floor\_in}}_{0.02}
+ \underbrace{\texttt{mcl\_noise\_per\_in}}_{0.05}\cdot d
+ \underbrace{\texttt{mcl\_noise\_per\_deg}}_{0.02}\cdot |\omega|\,\Delta t
$$

```cpp
double rot = fabs(robot_omega_deg_s) * dt_s;
double noise = mcl_noise_floor_in + mcl_noise_per_in * dist + mcl_noise_per_deg * rot;
for (int i = 0; i < n; i++) {
  px[i] += motion_dx + noise * grand();
  py[i] += motion_dy + noise * grand();
}
```

The floor term matters more than it looks: without it a stationary robot's cloud would stop
spreading entirely, and repeated measurement updates would collapse it to a point that the filter
could then never leave. The three terms encode "odometry drifts with distance, drifts worse through
turns, and is never perfectly trusted."

### 14.7 The measurement model

For each of the four sensors, in one pass before the particle loop:

```cpp
if (!c.dev->isObjectDetected()) continue;
double r = c.dev->objectDistance(vex::inches);       // inches, matching wall-reset.cpp
if (r <= 0 || r > mcl_max_range_in) continue;        // 40 in
```

The reading is taken in **inches**, deliberately the same call the wall resets use — the ~9999 mm
"lost target" value (§1.4) is ~394 in and fails the range gate regardless.

The gating ray-cast is then taken **from the fused pose**, because its job is to answer questions
about the beam that do not depend on which particle is right — which wall is roughly in front of
it, at roughly what angle, landing roughly where:

```cpp
motion::WallHit ref = motion::castRayToWall(cur_x + off_x, cur_y + off_y, dir_x, dir_y, field_half_size);
if (ref.wall < 0) continue;
double incidence_deg = radToDeg(acos(min(ref.approach, 1.0)));
if (incidence_deg > mcl_max_incidence_deg) continue;                       // 40 deg, as §13.8
if (fabs(ref.along) > field_half_size - mcl_corner_margin_in) continue;    // 4 in, as §13.7
```

**This retains the circularity of Appendix C.1 — for the gates only.** The distinction is worth
being precise about: the gates decide *whether to use a beam at all*, where a pose error large
enough to change the answer is already pathological; the **likelihood**, which is what actually
moves the estimate, is evaluated per particle in §14.8 and has no such dependence.

The cone model of §13.2 then converts the reading to a perpendicular distance, unchanged and
sharing the wall resets' constant:

$$
z \;=\; r\cos\bigl(\max(0,\ i - \gamma)\bigr), \qquad \gamma = \texttt{wall\_reset\_cone\_half\_angle\_deg} = 12.5°
$$

and the per-beam noise scale is set from the measurement, growing with range:

$$
\sigma \;=\; \underbrace{\texttt{mcl\_sigma\_in}}_{1.0\ \text{in}} + \underbrace{\texttt{mcl\_sigma\_slope}}_{0.02}\cdot z
$$

`inv_2sig2` $= 1/(2\sigma^2)$ is precomputed here rather than in the particle loop. Note that
$\sigma$ depends on the **measurement**, not on the particle — which is what makes the omitted
Gaussian normalising constant $1/\sqrt{2\pi}\sigma$ harmless: it is one common factor per beam per
tick, and step 6 divides it out.

### 14.8 The obstruction gate — stacks below sensor height

**The wall sensors sit below the height of a stack of blocks.** A beam can therefore range on a
stack, a goal, or another robot instead of the wall, and the four-plane field model has no
representation for any of them.

Every defence rests on one asymmetry:

> **An obstruction can only ever make a reading SHORTER than the wall behind it. Nothing can make
> it longer.**

That turns an unmodelled-obstacle problem into a one-sided test. Two constants implement it:

```cpp
double expected_perp = ref.t * ref.approach;    // what the pose says the wall is
double d = meas_perp - expected_perp;
if (d < -mcl_gate_short_in || d > mcl_gate_long_in) continue;   // -8 in, +15 in
```

- **Short side, tight (8 in).** A beam reading much shorter than the pose predicts found something.
  This is the obstruction signature and it is rejected hard.
- **Long side, loose (15 in).** Nothing physical *adds* range, so a long reading is noise, a grazed
  edge, or a wall the geometry did not expect — worth rejecting, but not evidence of anything, so
  the threshold is not doing careful work.

The asymmetry is the entire point: a symmetric gate wide enough to admit honest corrections would
also admit half the stack readings, and one tight enough to exclude stacks would exclude honest
corrections.

The **third** defence is `mcl_max_range_in = 40`, deliberately far below both the sensor's ~78 in
specification and `wall_reset_max_range_in = 100`. A long beam crosses a lot of field, and a lot of
field is stacks; a short beam has very little room for anything to get into. The practical effect
is that MCL is strong exactly where it is most useful — near walls, matchloading, after a
toggle-mech hit — and quietly abstains mid-field, where odometry has not yet had time to drift.

Abstention is a first-class outcome, not a failure:

```cpp
if (n_valid == 0) {     // surrounded by stacks, or mid-field: coast on odometry
  est_x = cur_x;
  est_y = cur_y;
  return;
}
```

### 14.9 Weighting

For each particle, for each surviving beam: ray-cast from **that particle's** sensor position, and
score the disagreement.

```cpp
for (int i = 0; i < n; i++) {
  double w = 1.0;
  for (int k = 0; k < n_valid; k++) {
    motion::WallHit hit = motion::castRayToWall(px[i] + s_off_x[k], py[i] + s_off_y[k],
                                                s_dir_x[k], s_dir_y[k], field_half_size);
    if (hit.wall < 0) { w *= mcl_outlier_floor; continue; }
    double e = s_meas_perp[k] - hit.t * hit.approach;
    w *= (1.0 - mcl_outlier_floor) * exp(-e * e * s_inv_2sig2[k]) + mcl_outlier_floor;
  }
  pw[i] *= w;
}
```

The per-beam likelihood is a **two-component mixture** — a Gaussian on the residual plus a flat
floor:

$$
p(z \mid \mathbf{x}^{[i]}) \;=\; (1 - w_{\text{rand}})\,
\exp\!\left(-\frac{\bigl(z - \hat z(\mathbf{x}^{[i]})\bigr)^2}{2\sigma^2}\right)
\;+\; w_{\text{rand}},
\qquad w_{\text{rand}} = \texttt{mcl\_outlier\_floor} = 0.08
$$

The floor is what keeps the filter robust to a beam that slipped through the gate. With a pure
Gaussian, a reading 20 in off would score $e^{-200}$ for the *correct* particle as readily as for
a wrong one — the likelihood underflows to zero and the beam annihilates the entire cloud,
destroying information the other three beams were carrying. With the floor, a hopeless beam costs
every particle the same $\approx w_{\text{rand}}$ factor, which normalisation removes: the beam
becomes *uninformative* rather than *destructive*. The Gaussian only decides anything while some
particle is within a few $\sigma$ of explaining the reading.

Normalisation, the weighted mean, and the standard degeneracy measure:

$$
\bar{\mathbf{x}} = \sum_i w^{[i]}\mathbf{x}^{[i]},
\qquad
N_{\text{eff}} = \frac{1}{\sum_i \bigl(w^{[i]}\bigr)^2}
$$

$N_{\text{eff}}$ ranges from 1 (one particle holds all the weight — the cloud has collapsed) to
$N$ (all weights equal). It is on the DEBUG tab as the `n` of `n/b` because it is the single most
diagnostic number the filter produces.

### 14.10 Resampling, and the lost-cloud detector

Resampling replaces the weighted set with an unweighted one drawn from it, so that particles
concentrate where the posterior has mass. It runs only when the cloud has actually degenerated —
resampling a healthy cloud every tick throws away diversity for nothing:

```cpp
if (n_eff < mcl_resample_neff_frac * n) {      // 0.5 * 200 = 100
  double step = 1.0 / n;
  double u = frand() * step;
  double c = pw[0];
  int j = 0;
  for (int i = 0; i < n; i++) {
    while (u > c && j < n - 1) c += pw[++j];
    px2[i] = px[j];  py2[i] = py[j];
    u += step;
  }
  ...
}
```

This is **low-variance (systematic) resampling**: one uniform draw, then $N$ equally spaced
pointers into the cumulative weight distribution. It is $O(N)$ rather than the $O(N\log N)$ of $N$
independent binary searches, and — more importantly — it has strictly lower variance than
independent sampling. A particle with weight $w^{[i]} \ge 1/N$ is guaranteed to survive, where
independent draws could delete it by chance.

Then a small fraction is scattered wide as a standing escape hatch:

```cpp
int inject = (int)(mcl_inject_frac * n + 0.5);    // 2% = 4 particles
for (int i = 0; i < inject; i++) {
  px[i] = est_x + mcl_inject_spread_in * grand();
  py[i] = est_y + mcl_inject_spread_in * grand();
}
```

#### The lost-cloud detector — found in simulation, not on the field

The off-robot simulation (§14.13) exposed a failure the design as planned did not survive: **a 6 in
displacement was never recovered.**

The mechanism is specific and is worth understanding, because it is the classic particle-filter
failure and nothing above prevents it. If the truth lies outside the cloud entirely — the robot was
shoved, or lifted and set down — then *every* particle is far from explaining every beam, so every
particle bottoms out at the mixture floor. The weights are then all **equal and all terrible**:

- the weighted mean is the centre of the cloud, which is wrong;
- $N_{\text{eff}} \approx N$, because equal weights are maximally healthy-looking, so **the
  resampler never fires**;
- injection is around the estimate, which is also wrong.

The filter is perfectly stable, perfectly confident, and perfectly incorrect. There is no gradient
pointing home because the likelihood is flat once everything is at the floor.

The fix is the standard augmented-MCL move — detect the condition and re-seed — triggered on the
mean unnormalised weight rather than on $N_{\text{eff}}$, which is blind to it:

```cpp
double floor_all = 1.0;
for (int k = 0; k < n_valid; k++) floor_all *= mcl_outlier_floor;
if (mean_w < 2.0 * floor_all) {          // nobody explains anything
  bad_updates++;
  if (bad_updates >= mcl_bad_updates_reseed) {          // 8 updates = 320 ms
    telemetry::motionMark("MCL lost the cloud, re-seeding wide");
    initialize(cur_x, cur_y, mcl_inject_spread_in);     // 8 in stddev, wide enough to cover truth
    return;
  }
} else {
  bad_updates = 0;
}
```

The threshold is "twice what every particle would score if every beam were at the floor" — i.e.
*nobody is doing meaningfully better than hopeless*. Requiring it to persist for 8 consecutive
updates means a single strange tick cannot trigger a re-seed. After re-seeding at 8 in of spread
the cloud covers the truth again and the next few updates collapse onto it; simulation recovers a
6 in kidnap to under 0.7 in.

A separate, cruder guard catches total numerical collapse (`sum < 1e-300`) and re-seeds the same
way.

### 14.11 The correction into the live pose

```cpp
double err_x = est_x - cur_x, err_y = est_y - cur_y;
if (ledger_clear && !motion::mcl_fix_pending && mcl_gain > 0) {
  double cx = clamp(mcl_gain * err_x, -mcl_max_step_in, mcl_max_step_in);   // 0.2, ±0.5 in
  double cy = clamp(mcl_gain * err_y, -mcl_max_step_in, mcl_max_step_in);
  if (fabs(cx) > 0.01 || fabs(cy) > 0.01) {
    motion::mcl_fix_dx = cx;  motion::mcl_fix_dy = cy;
    motion::mcl_fix_pending = true;
    posted_dx = cx;  posted_dy = cy;        // the ledger, §14.6
  }
}
```

The pose is **never snapped to the estimate.** A jump in `x_pos` propagates directly into whatever
is steering — `path::follow()` reads the pose every 10 ms and feeds it to the LTV feedback term
(§16.4) — so the same reasoning that made a wall reset a smoothed delta applies with more force to
something that fires 25 times a second.

Two limits shape the response, and they dominate in different regimes. The cap binds while
$|e| > c_{\max}/\gamma = 0.5/0.2 = 2.5$ in, giving a constant closing rate:

$$
\text{max drag} = \frac{c_{\max}}{\Delta t} = \frac{0.5\ \text{in}}{0.04\ \text{s}} = 12.5\ \text{in/s}
$$

Below 2.5 in the gain takes over and the error decays geometrically, $e_k = (1-\gamma)^k e_0$:

$$
k_{95\%} = \frac{\ln 0.05}{\ln 0.8} \approx 13.4\ \text{updates} \approx 0.54\ \text{s}
$$

So a 6 in error closes in roughly $7$ capped updates (280 ms) plus half a second of exponential —
fast enough to matter inside a move, slow enough that **one bad update moves the robot half an
inch** and the next one can undo it.

`mcl_gain = 0` disables the correction entirely while leaving the filter and its telemetry running.
That is **shadow mode**, and it is the primary validation tool (§14.13).

Divergence is reported but not specially handled:

```cpp
if (err > 12.0) { /* motionMark, at most once per second */ }
```

There is deliberately no cutoff. A 12 in disagreement means either the filter or odometry is badly
wrong, and there is no way to tell which from inside; the capped step is already a conservative
response to both cases, and a hard cutoff would preferentially disable the filter exactly when a
kidnap has made it the only thing that knows the truth.

### 14.12 The RNG

This is the project's first source of randomness. Two properties were wanted: cheap, and
**reproducible**.

```cpp
static uint32_t rng_state = 0x4610C0DE;                 // FIXED seed, deliberately

static uint32_t xorshift32() {
  uint32_t x = rng_state;
  x ^= x << 13;  x ^= x >> 17;  x ^= x << 5;
  return rng_state = x;
}
static double frand() { return xorshift32() * (1.0 / 4294967296.0); }
```

The seed is fixed and must stay fixed: two identical runs then localize identically, which is the
only way a filter this stochastic can be debugged against a log. Seeding from the clock would make
every run unreproducible for no benefit — there is no adversary and no need for independence
between runs.

Gaussian samples come from the **Irwin–Hall** construction rather than Box–Muller:

```cpp
static double grand() {
  double s = 0;
  for (int i = 0; i < 12; i++) s += frand();
  return s - 6.0;
}
```

Twelve uniforms have mean 6 and variance $12 \times \frac{1}{12} = 1$, so the shifted sum is
mean 0, variance 1 exactly — and 12 is chosen precisely because it makes the variance come out at
1 with no scaling. It costs 12 multiply-adds against Box–Muller's `log`, `sqrt` and `cos`, and its
support is bounded at $\pm 6\sigma$. **That truncation is a feature here**: an unbounded tail
occasionally throws a particle across the field, where it contributes nothing but a wasted
ray-cast.

### 14.13 Threading, CPU, and the second pose-fix channel

The filter runs in one background thread, spawned with the `static thread` idiom of §4.2:

```cpp
void start() { static thread t = thread(mclTask); (void)t; }
```

```cpp
static void mclTask() {
  while (true) {
    if (!enabled) { wait(mcl_update_msec, msec); ... continue; }   // idle, cheap
    double t0 = Brain.timer(msec);
    updateOnce(dt_s);
    double spent = Brain.timer(msec) - t0;
    ...
    double remain = mcl_update_msec - spent;
    wait(remain > 5 ? remain : 5, msec);
  }
}
```

**The period is 40 ms, deliberately not 10.** Two independent reasons: the V5 distance sensor
refreshes at roughly 20–30 Hz, so a faster loop would re-weight the same stale reading and
artificially sharpen the cloud; and 40 ms keeps MCL off the 10 ms tick grid everything else in
§4.3 shares. The loop subtracts its own compute time from the wait, so the period is the period
rather than period-plus-work.

Per-update cost at 200 particles and 4 valid beams: 800 `castRayToWall` calls (four dot products
and a divide each) and 800 `exp` calls, plus the $O(N)$ resample. Measured through the `update_ms`
column of the log this is expected under ~1.5 ms — **under 4% of one core** at a 40 ms cadence. If
it ever creeps past ~5 ms, `mcl_particles` is the first thing to cut; nothing else in the filter is
close.

#### Why MCL does not share `pose_fix_*`

MCL posts through its **own** channel, added alongside the wall resets':

```cpp
// custom/src/motion/odometry.cpp
static void applyPendingPoseFix() {
  if (motion::pose_fix_pending) { x_pos += motion::pose_fix_dx; ... }
  if (motion::mcl_fix_pending)  { x_pos += motion::mcl_fix_dx;  ... }
}
```

Sharing one flag would be a real bug, not a hypothetical one. A wall reset **blocks** on
`pose_fix_pending` until the tracker consumes it (§13.11), and the old `skills1()` called
`resetPositionRight()` and `resetPositionFront()` mid-run — with MCL enabled and writing every
40 ms, MCL would routinely overwrite a reset's `dx`/`dy` inside the window before the odom loop
picked it up. A second channel also gives MCL its consumption receipt (§14.6), which the shared
flag could not provide because the wall reset clears it too.

Both systems stay enabled in skills and **reinforce** each other: a wall reset's delta arrives
through the other channel, MCL counts it as motion, and the whole cloud shifts with it.

### 14.14 Enabling it

```cpp
// the pattern the old skills1() used -- put it at the top of a routine to enable MCL
setPos(60, 4, 90);
resetPositionFront();
correct_angle = 90;

mcl::initialize(x_pos, y_pos, mcl_seed_spread_in);   // seed AFTER the wall snap
mcl::setEnabled(true);
   ... the routine, wall resets and all, unchanged ...
mcl::setEnabled(false);
```

The order matters: seeding happens after `setPos` **and** after the opening `resetPositionFront()`,
so the cloud starts around the best pose available rather than around the routine's guess.

`runDriver()` also calls `mcl::setEnabled(false)` near the top. Field control can cut an autonomous
period off before its own disable line runs, and the filter would otherwise keep correcting the
pose through driver control.

Match autons never call `setEnabled(true)`, so they are unaffected by construction — there is no
flag to forget.

### 14.15 Validation

Because the estimator is stochastic and the failure modes are subtle, it was validated in two
places before the robot.

**Off-robot simulation.** The algorithm was ported to Python with the constants copied verbatim
from `tuning.cpp` — the same approach `docs/ltv-reference.py` takes for the LTV solver (§18.10).
The simulated robot drives near walls with 2% odometry scale error, realistic sensor noise, and
persistent per-sensor blockage episodes at fixed stack distances. This is what found the
lost-cloud bug of §14.10. Results after the fix, across several RNG seeds:

| Scenario | Final pose error |
| --- | --- |
| Drifting odometry (2% + noise; ~3 in unaided) | 0.1 – 0.4 in |
| Kidnapped 6 in mid-run | recovers to < 0.7 in |
| 30% of beams randomly blocked | 0.1 – 0.4 in |
| Persistent stacks, ~60% beam coverage | 0.1 – 1.0 in, transients self-recovering |
| Kidnap **and** persistent stacks | **not recovered** — see below |

That last row is an honest limit, and it follows from §14.8: the 8 in short-gate rejects blocked
beams, but it also rejects *honest* beams once the pose is more than 8 in wrong. Recovery from a
large error therefore needs at least one unobstructed sensor. The wall resets, which any routine
running MCL should keep, are the backstop for exactly that case.

**On-robot, in shadow mode.** With `mcl_gain = 0` the filter runs and reports without touching the
pose. The DEBUG tab (§22, §23.1) carries the readout in the same card as the odometry it should be
compared against: the odom `X`/`Y`, the MCL estimate right below, and `n/b` under those.

`M` is the estimate, `n` is $N_{\text{eff}}$, `b` is how many of the four beams survived the gates.
The prescribed sequence:

1. **Refactor check.** Run an existing auton with wall resets and confirm the telemetry lines are
   identical — this is what proves §14.4 changed no behaviour.
2. **Static truth.** Park at three or four tape-measured spots, square and ~30° rotated. `M` should
   land within ~1 in and `n` should stay high. `b` immediately shows a sensor being wrongly gated.
3. **Stack test.** With a good estimate near a wall, put a stack between one sensor and the wall.
   `b` should drop by one and `M` should **not** move.
4. **Kidnap test.** Lift the robot and set it down 6 in away, which odometry cannot see. `M` should
   diverge from `X`/`Y` by ~6 in within a second or two. Then set `mcl_gain = 0.2` and repeat: the
   pose should converge back.
5. **Shadow skills run** with `mcl_log = true`, then a live run at `mcl_gain = 0.2`.

The log line is a CSV of `t, x_pos, y_pos, est_x, est_y, n_eff, beams, update_ms` — the last column
being the live CPU budget check of §14.13.

> **If shadow mode shows a constant offset along one axis, re-measure the sensor mounting offsets
> before touching any sigma.** MCL is far more sensitive to them than the wall resets are: a reset
> fires a handful of times a run, while MCL applies a mounting error 25 times a second, and it
> converges the pose onto that error. Note that `front_sensor_offsetX = 6.5` and
> `back_sensor_offsetX = 5.25` place both sensors well to the *right* of centre, which is worth
> confirming against the actual robot.

### 14.16 Complete gate and constant summary

| Stage | Constant | Value | Purpose |
| --- | --- | --- | ---: |
| detection | — | — | `isObjectDetected()` false → skip |
| range | `mcl_max_range_in` | 40 in | long beams are stack bait; also kills the ~9999 mm lost-target value |
| beam finds a wall | — | — | pointing away / already past |
| incidence | `mcl_max_incidence_deg` | 40° | specular return, error amplification (as §13.8) |
| corner margin | `mcl_corner_margin_in` | 4 in | ranging on the adjoining wall (as §13.7) |
| obstruction, short | `mcl_gate_short_in` | 8 in | **a stack, goal or robot in the beam** |
| obstruction, long | `mcl_gate_long_in` | 15 in | physically implausible; noise or a missed wall |
| all four rejected | — | — | **legal** — coast on odometry this update |

| Behaviour | Constant | Value |
| --- | --- | ---: |
| particle count / ceiling | `mcl_particles` / `MCL_MAX_PARTICLES` | 200 / 300 |
| update period | `mcl_update_msec` | 40 ms |
| motion noise | `mcl_noise_floor_in` / `_per_in` / `_per_deg` | 0.02 in / 0.05 / 0.02 |
| measurement noise | `mcl_sigma_in` + `mcl_sigma_slope`·z | 1.0 in + 0.02·z |
| outlier mixture floor | `mcl_outlier_floor` | 0.08 |
| resample trigger | `mcl_resample_neff_frac` | 0.5 |
| injection | `mcl_inject_frac` / `mcl_inject_spread_in` | 2% / 8 in |
| lost-cloud re-seed | `mcl_bad_updates_reseed` | 8 updates (320 ms) |
| correction | `mcl_gain` / `mcl_max_step_in` | 0.2 / 0.5 in (**0 = shadow mode**) |
| seeding / jump detection | `mcl_seed_spread_in` / `mcl_reseed_jump_in` | 2 in / 8 in |
| console trace | `mcl_log` | `false` |

---

## 15 · Trajectory generation

**Files:** `custom/include/path/trajectory.h` (166 lines), `custom/src/path/trajectory.cpp` (435 lines)

The pipeline, end to end:

```
waypoints  →  cubic Hermite spline  →  even arc-length resampling
           →  curvature speed cap  →  forward accel pass  →  backward decel pass
           →  time integration  →  angular rate + direction
```

Everything below the waypoint conversion runs in the **math frame** (§3.2).

### 15.1 Data types

```cpp
struct Waypoint {
  double x, y;          // in, field coordinates -- same frame as x_pos / y_pos
  double heading_deg;   // PROJECT compass convention
  double tangent_len;   // in; how hard the spline is pulled along heading_deg. 0 = automatic
};

struct Sample {
  float x, y;    // in
  float theta;   // rad, MATH frame. On a reverse trajectory this is the direction the robot FACES
  float k;       // 1/in, math-frame curvature, CCW positive
  float v;       // in/s, SIGNED along the robot's forward axis -- matches robot_vel_in_s
  float w;       // rad/s, math frame
  float a;       // in/s^2, signed, the rate of change of v
  float t;       // s since the start of the trajectory
};

struct Limits {
  double max_vel, max_accel, max_decel, max_lat_accel;   // in/s, in/s^2
  double resolution;      // in, arc-length spacing between samples
  double v_start, v_end;  // in/s
};

struct Trajectory {
  static const int CAP = 512;
  Sample s[CAP];
  int n;  float total_t;  float total_s;  int dir;
  bool ok;  const char* err;
};
```

Waypoint headings are in the **project compass convention** deliberately, so a waypoint list reads
like every `setPos()` and `turnToAngle()` call in `autons.cpp`. They are converted on the way in.

`v_start` is seeded from the robot's actual measured speed:

```cpp
lim.v_start = fabs(robot_vel_in_s);
```

> so a path entered straight out of an `exit = false` move does not profile itself from a
> standstill it is not at and immediately ask for a deceleration. `fabs()` because the profile
> works in unsigned speed; `dir` carries the sign.

### 15.2 The cubic Hermite spline

For each segment between waypoints $i$ and $i+1$, with $u \in [0,1]$:

$$
\mathbf{p}(u) = h_{00}(u)\,\mathbf{p}_i + h_{10}(u)\,\mathbf{m}_i + h_{01}(u)\,\mathbf{p}_{i+1} + h_{11}(u)\,\mathbf{m}_{i+1}
$$

with the standard Hermite basis:

$$
\begin{aligned}
h_{00} &= 2u^3 - 3u^2 + 1 & h_{10} &= u^3 - 2u^2 + u\\
h_{01} &= -2u^3 + 3u^2    & h_{11} &= u^3 - u^2
\end{aligned}
$$

```cpp
static Vec2 hermitePos(const Vec2& p0, const Vec2& m0, const Vec2& p1, const Vec2& m1, double u) {
  double u2 = u * u, u3 = u2 * u;
  double h00 =  2*u3 - 3*u2 + 1;
  double h10 =      u3 - 2*u2 + u;
  double h01 = -2*u3 + 3*u2;
  double h11 =      u3 -   u2;
  Vec2 r;
  r.x = h00*p0.x + h10*m0.x + h01*p1.x + h11*m1.x;
  r.y = h00*p0.y + h10*m0.y + h01*p1.y + h11*m1.y;
  return r;
}
```

The first and second derivatives are the analytic derivatives of the same basis:

$$
\begin{aligned}
h_{00}' &= 6u^2 - 6u & h_{10}' &= 3u^2 - 4u + 1 & h_{01}' &= -6u^2 + 6u & h_{11}' &= 3u^2 - 2u\\
h_{00}'' &= 12u - 6  & h_{10}'' &= 6u - 4       & h_{01}'' &= -12u + 6  & h_{11}'' &= 6u - 2
\end{aligned}
$$

```cpp
static Vec2 hermiteD2(const Vec2& p0, const Vec2& m0, const Vec2& p1, const Vec2& m1, double u) {
  Vec2 r;
  r.x = (12*u - 6)*p0.x + (6*u - 4)*m0.x + (-12*u + 6)*p1.x + (6*u - 2)*m1.x;
  r.y = (12*u - 6)*p0.y + (6*u - 4)*m0.y + (-12*u + 6)*p1.y + (6*u - 2)*m1.y;
  return r;
}
```

**Hermite is the right family here** because the interpolation condition includes the *tangent
direction* at each waypoint, which is exactly what "arrive at this point on this heading" means.
The tangent vectors are the waypoint heading scaled by a length:

```cpp
double th0 = compassToMath(wp[seg].heading_deg);
Vec2 m0 = { L0 * cos(th0), L0 * sin(th0) };
```

**Choosing the tangent length:**

```cpp
static double chooseTangentLength(const Waypoint* wp, int count, int i) {
  double best = 1e9;
  if (i > 0)         best = fmin(best, hypot(wp[i].x - wp[i-1].x, wp[i].y - wp[i-1].y));
  if (i < count - 1) best = fmin(best, hypot(wp[i+1].x - wp[i].x, wp[i+1].y - wp[i].y));
  if (best > 1e8) best = 24;                 // single-segment degenerate case
  double L = 1.2 * best;
  if (L < 6)  L = 6;
  if (L > 60) L = 60;
  return L;
}
```

$$
L_i = \operatorname{clamp}\bigl(1.2\cdot\min(d_{i-1,i},\ d_{i,i+1}),\ 6,\ 60\bigr)\ \text{in}
$$

> 1.2× the distance to the **nearer** neighbour, clamped: too short and the curve overshoots to
> the outside of the corner swinging round to meet the specified heading, too long and it bulges
> past the waypoint entirely.

The user can override per waypoint with a non-zero `tangent_len`.

### 15.3 The cusp check

```cpp
for (int i = 0; i + 1 < count; i++) {
  double d = fabs(radToDeg(wrapPi(compassToMath(wp[i+1].heading_deg) -
                                  compassToMath(wp[i].heading_deg))));
  if (d > 150.0) { tr.err = "cusp -- split into two trajectories"; return tr; }
}
```

> A cusp — the robot arriving at a waypoint and leaving it facing more or less backwards — cannot
> be represented by one trajectory: $v$ would have to pass through zero and change sign, and the
> whole profile below assumes a single signed direction. Author two trajectories and chain them
> with `exit = false`; that is exactly what `dir_change_start` / `dir_change_end` are for.

Note the check is on **consecutive waypoint headings**, not on the spline, and the 150° threshold
leaves headroom below a true 180° reversal.

### 15.4 Streaming arc-length resampling

The spline is naturally parameterized by $u$, which is **not** proportional to arc length — a
segment can cover twice the distance in the second half of $u$ as in the first. Every downstream
step (the acceleration passes especially) assumes uniform spacing, so the curve is resampled.

The implementation is deliberately **streaming**:

> Walk $u$ finely across every segment accumulating chord length, and emit a sample each time the
> accumulator crosses the next multiple of resolution, interpolating between the two bracketing
> fine points. This deliberately does **NOT** build an array of fine samples first: that second
> buffer would be several times the size of the trajectory itself. **Peak extra RAM here is about
> a hundred bytes.**

```cpp
double chord = hypot(p1.x - p0.x, p1.y - p0.y);
int sub = (chord > 36.0) ? 64 : 32;              // denser sub-sampling on long chords

for (int j = 0; j <= sub; j++) {
  double u = (double)j / (double)sub;
  Vec2 p  = hermitePos(p0, m0, p1, m1, u);
  Vec2 d1 = hermiteD1(p0, m0, p1, m1, u);
  Vec2 d2 = hermiteD2(p0, m0, p1, m1, u);
  ...
  double step = hypot(p.x - prev_p.x, p.y - prev_p.y);
  if (step > 1e-9) {
    // One fine step can span several resolution boundaries on a long chord,
    // hence the while rather than an if.
    while (s_accum + step >= s_next) {
      double frac = (s_next - s_accum) / step;
      Sample& sm = tr.s[tr.n++];
      sm.x = (float)(prev_p.x + frac * (p.x - prev_p.x));
      sm.y = (float)(prev_p.y + frac * (p.y - prev_p.y));
      sm.theta = (float)(prev_phi + frac * wrapPi(phi - prev_phi));
      sm.k = (float)(prev_k + frac * (k - prev_k));
      s_next += lim.resolution;
    }
    s_accum += step;
    prev_p = p; prev_phi = phi; prev_k = k;
  }
}
```

**Heading interpolation goes through `wrapPi`**, not the raw difference:

$$
\theta_{\text{interp}} = \theta_{\text{prev}} + f\cdot\operatorname{wrap}_\pi(\theta - \theta_{\text{prev}})
$$

> two headings straddling $\pm\pi$ average to the direction exactly **opposite** the right one
> otherwise.

**Tangent and curvature at each fine point:**

```cpp
double sp2 = d1.x*d1.x + d1.y*d1.y;
if (sp2 < 1e-9) {
  phi = have_prev ? prev_phi : 0.0;
  k = 0.0;
  tr.err = "coincident waypoints";
} else {
  phi = atan2(d1.y, d1.x);                          // tangent, math frame
  k = (d1.x*d2.y - d1.y*d2.x) / (sp2 * sqrt(sp2));  // CCW+, needs no conversion
}
```

$$
\theta = \operatorname{atan2}(y', x'), \qquad
\kappa = \frac{x'y'' - y'x''}{\left(x'^2 + y'^2\right)^{3/2}}
$$

Note `sp2 * sqrt(sp2)` computes $(x'^2+y'^2)^{3/2}$ with one square root rather than a `pow`.
"Coincident waypoints" is recorded but is a **warning, not a failure** — the geometry is still
followable, one sample just carried no curvature.

**A sample is always landed exactly on the final waypoint:**

```cpp
double tail = hypot(prev_p.x - tr.s[tr.n-1].x, prev_p.y - tr.s[tr.n-1].y);
if (tail > 0.25 * lim.resolution) { /* emit it */ }
```

> Without this the path ends up to one resolution short of where it was asked to go, and the
> follower's `exit_radius` is then measured from the wrong point.

The `0.25 * resolution` guard prevents a sliver of a segment giving the profile a near-zero $ds$
to divide by. The profile below then works in **uniform** `resolution` steps and accepts that the
final sample's own $dt$ is biased by a couple of milliseconds — cheaper than carrying a per-sample
$ds$.

### 15.5 The curvature speed cap — two independent limits

```cpp
double W = distance_between_wheels;
for (int i = 0; i < tr.n; i++) {
  double k = fabs(tr.s[i].k);
  double v = lim.max_vel / (1.0 + k * W * 0.5);
  if (k > 1e-6) {
    double v_slip = sqrt(lim.max_lat_accel / k);
    if (v_slip < v) v = v_slip;
  }
  tr.s[i].v = (float)v;
}
```

**(a) Wheel feasibility — exact for a tank drive.** On a curve of curvature $\kappa$, the chassis
centre travels at $v$ while the outside wheel travels at

$$
v_{\text{out}} = v\left(1 + \frac{|\kappa| W}{2}\right)
$$

(the outer wheel is on a radius $1/|\kappa| + W/2$, so its speed exceeds the centre's in that
ratio). Holding $v_{\text{out}} \le v_{\max}$ gives

$$
\boxed{\ v \le \frac{v_{\max}}{1 + |\kappa| W/2}\ }
$$

**No separate tuning needed — it falls out of `max_vel` and the track width.**

**(b) Lateral slip.** Holding a radius $1/|\kappa|$ at speed $v$ requires a centripetal
acceleration $a = v^2|\kappa|$, so

$$
\boxed{\ v \le \sqrt{\frac{a_{\text{lat,max}}}{|\kappa|}}\ }
$$

This is the dimensionally honest analogue of `boomerang`'s `chase_power` heuristic (§11.6).
`path_max_lat_accel = 90` in/s². "Lower it if paths drift wide on the tight corners."

### 15.6 The forward and backward acceleration passes

Both passes apply the same kinematic relation. For constant acceleration $a$ over a distance
$\Delta s$:

$$
v_f^2 = v_i^2 + 2a\,\Delta s
\quad\Longrightarrow\quad
v_f = \sqrt{v_i^2 + 2a\,\Delta s}
$$

**Forward pass — cannot accelerate faster than `max_accel`:**

```cpp
if (lim.v_start < tr.s[0].v) tr.s[0].v = (float)lim.v_start;
for (int i = 1; i < tr.n; i++) {
  double reach = sqrt(tr.s[i-1].v * tr.s[i-1].v + 2.0 * lim.max_accel * ds);
  if (reach < tr.s[i].v) tr.s[i].v = (float)reach;
}
```

**Backward pass — must be able to brake to whatever comes next:**

```cpp
if (lim.v_end < tr.s[tr.n-1].v) tr.s[tr.n-1].v = (float)lim.v_end;
for (int i = tr.n - 2; i >= 0; i--) {
  double reach = sqrt(tr.s[i+1].v * tr.s[i+1].v + 2.0 * lim.max_decel * ds);
  if (reach < tr.s[i].v) tr.s[i].v = (float)reach;
}
```

Together these produce the classic trapezoidal/S-shaped profile clipped under the curvature
ceiling. Each pass only ever *lowers* a speed, so the result is the pointwise minimum of the three
constraints and is feasible everywhere.

`path_max_decel = 65` in/s² exceeds `path_max_accel = 55` in/s² — **brakes beat accelerates**.

### 15.7 `path_v_end` must not be zero — and this is a control-theory fact

```cpp
double path_v_end = 4.0;
```

> **NOT ZERO, and this is not a preference:** Ramsete's gain is $k = 2\zeta\sqrt{\omega^2 + b v^2}$,
> so at a dead stop the gain is **zero** and the controller has no authority at all — it stops
> commanding anything and the robot parks wherever it happens to be.

LTV has the same degeneracy for a different reason (§18.8): at $v = 0$ lateral error is formally
**uncontrollable**, because a differential drive cannot drive sideways.

The prescribed pattern is therefore:

> Finish paths with a little speed left and hand the last inch to a settling `moveToPoint()` /
> `boomerang()`, which are already good at it.

Which is exactly what `pathTest()` does:

```cpp
path::follow(tr, 6000, false, 12, 3);   // exit_radius = 3 in
moveToPoint(0, 12, 1, 1200);            // the settle
```

### 15.8 Time, acceleration, and angular rate

```cpp
double t = 0;
for (int i = 0; i < tr.n; i++) {
  tr.s[i].t = (float)t;
  if (i + 1 < tr.n) {
    double vsum = tr.s[i].v + tr.s[i+1].v;
    if (vsum < 1e-3) vsum = 1e-3;
    t += 2.0 * ds / vsum;
    tr.s[i].a = (float)((tr.s[i+1].v * tr.s[i+1].v - tr.s[i].v * tr.s[i].v) / (2.0 * ds));
  } else {
    tr.s[i].a = tr.s[i-1].a;
  }
}
```

**Time** uses the trapezoidal rule — the average speed over the interval is $(v_i + v_{i+1})/2$:

$$
\Delta t = \frac{\Delta s}{\bar v} = \frac{2\,\Delta s}{v_i + v_{i+1}}
$$

The `vsum < 1e-3` guard handles the degenerate case where the profile stalled at zero on both ends
of an interval; "without it $dt$ is infinite and the whole tail of the trajectory becomes
unreachable in time."

**Acceleration is computed analytically from the profile**, by rearranging the same kinematic
relation:

$$
a_i = \frac{v_{i+1}^2 - v_i^2}{2\,\Delta s}
$$

> Analytic from the profile rather than a difference of the `v` column: a differentiated speed is
> noise, and this is **exact** for the constant acceleration each interval was built with.

**Angular rate** — and this is the one that bites people:

```cpp
for (int i = 0; i < tr.n; i++) {
  tr.s[i].w = (float)(tr.s[i].k * tr.s[i].v);   // s_dot -- v is still UNSIGNED here
  if (tr.dir < 0) {
    tr.s[i].theta = (float)wrapPi(tr.s[i].theta + M_PI);  // the robot faces backwards
    tr.s[i].v = -tr.s[i].v;
    tr.s[i].a = -tr.s[i].a;
  }
}
```

$$
\omega = \kappa\,\dot s \quad\text{ALWAYS, with the \textbf{unsigned} path speed}
$$

> The tangent to the path rotates the same way regardless of which end of the robot is leading;
> writing $\omega = \kappa v$ with the **signed** $v$ inverts the steering feedforward on every
> reverse path. **That is the classic reverse-path bug and it presents as the robot steering
> confidently the wrong way off the field.**

The ordering in the loop is load-bearing: $\omega$ is computed **before** $v$ is negated.

For a reverse trajectory, `theta` becomes the direction the robot **faces** (tangent $+\pi$), while
$\kappa$, $\omega$ and the geometry stay in terms of the path itself.

### 15.9 Lookup and cross-track scoring

```cpp
Sample at(const Trajectory& tr, double t, int& cursor) {
  if (t <= 0) { cursor = 0; return tr.s[0]; }
  if (t >= tr.total_t) { cursor = tr.n - 1; return tr.s[tr.n - 1]; }
  if (cursor < 0 || cursor >= tr.n - 1) cursor = 0;
  while (cursor > 0 && tr.s[cursor].t > t) cursor--;
  while (cursor + 1 < tr.n - 1 && tr.s[cursor + 1].t <= t) cursor++;
  ...linear interpolation of every field, theta through wrapPi...
}
```

The `cursor` is an **in/out hint carried across ticks**, so the follower's per-tick lookup is
$O(1)$ amortized rather than $O(\log n)$ or $O(n)$. It is clamped into range first in case a caller
seeds a stale cursor.

```cpp
double crossTrack(const Trajectory& tr, double px, double py, int cursor, int window) {
  int lo = max(cursor - window, 0), hi = min(cursor + window, tr.n - 1);
  double best = 1e18;
  for (int i = lo; i < hi; i++) {
    double ax = tr.s[i].x, ay = tr.s[i].y, bx = tr.s[i+1].x, by = tr.s[i+1].y;
    double dx = bx - ax, dy = by - ay;
    double len2 = dx*dx + dy*dy;
    double f = 0;
    if (len2 > 1e-9) f = clamp(((px - ax)*dx + (py - ay)*dy) / len2, 0.0, 1.0);
    double d = hypot(px - (ax + f*dx), py - (ay + f*dy));
    if (d < best) best = d;
  }
  ...
}
```

Point-to-**segment** distance, via the standard projection

$$
f = \operatorname{clamp}\!\left(\frac{(\mathbf{p}-\mathbf{a})\cdot(\mathbf{b}-\mathbf{a})}{\lVert\mathbf{b}-\mathbf{a}\rVert^2},\ 0,\ 1\right),
\qquad
d = \lVert \mathbf{p} - (\mathbf{a} + f(\mathbf{b}-\mathbf{a}))\rVert
$$

> Distance to each **SEGMENT**, not each sample: at 1 inch spacing, nearest-sample distance alone
> would floor the reported error at up to half an inch on a robot that is perfectly on the line.

This is the **geometric** path error, and the distinction from reference error is central to how
the followers are scored — see §16.5.

### 15.10 Diagnostics

```cpp
void print(const Trajectory& tr) {
  printf("i,t,x,y,theta_math,theta_compass,k,v,w,a\n");
  for (int i = 0; i < tr.n; i++) {
    ...
    if ((i & 15) == 15) wait(20, msec);   // the console cannot swallow 512 lines back to back
  }
}
```

`theta` is printed in **both frames**: math for checking this file's arithmetic, compass for
checking it against a heading you can read off the brain. The 20 ms breather every 16 lines exists
because without it the tail of a long path is dropped.

The build itself is timed and warns if it is slow:

```cpp
if (build_ms > 20) printf("# WARNING: path build took %.1f ms -- resolution too fine?\n", build_ms);
```

> Cheap enough (well under 1 ms for a normal path) to call live at the point of use — there is no
> reason to precompute.

---

## 16 · The feedforward model and the follower loop

**File:** `custom/src/path/ramsete.cpp` (367 lines) — hosts `follow()` for **both** controllers.

### 16.1 Three stacked layers

| Layer | What it does | Tuned by |
| --- | --- | --- |
| **1. Feedforward** | `kS/kV/kA` predicts the volts the planned motion needs | `tuner::characterize()` |
| **2. Per-side velocity feedback** | absorbs battery sag and whatever the straight-line model misses | `drive_kP_vel` |
| **3. Pose feedback** | pulls the robot back onto the path | LTV or Ramsete |

> On a well-characterized drivetrain **layer 1 is most of the command**, and everything else is a
> correction. **If the robot does not follow a straight-line trajectory correctly with only layer 1
> active, no amount of tuning at layer 3 will fix it — in either controller. Tune in that order.**

### 16.2 The voltage model

$$
V = k_S\operatorname{sgn}(v) + k_V v + k_A a
$$

| Term | Physical meaning | Units (linear) | Units (angular) |
| --- | --- | --- | --- |
| $k_S$ | the voltage that goes nowhere — static friction and motor stiction | V | V |
| $k_V$ | the voltage that buys speed — back-EMF | V/(in/s) | V/(rad/s) |
| $k_A$ | the extra voltage that buys acceleration — inertia | V/(in/s²) | V/(rad/s²) |

**Linear and angular are characterized separately, not derived from each other:**

> A tank drive **SCRUBS** its wheels when it turns, and that costs voltage the linear terms do not
> predict — which is why the turning feedforward is measured separately rather than derived from
> the linear one and the track width.

Current values (**placeholders**, computed from gearing rather than measured — `tuner::characterize()`
should be run and its output pasted over them):

```cpp
double drive_kS = 1.0,     drive_kV = 0.220,  drive_kA = 0.0045;
double drive_kS_ang = 1.5, drive_kV_ang = 1.35, drive_kA_ang = 0.070;
double drive_kP_vel = 0.15;
```

The derivation of the placeholders, from the tuning file — note that it describes the **previous**
six-motor drive; the rebuilt four-blue-motor drive free-runs at the full
$600/60 \times 6.4795 = 64.8$ in/s, so its real $k_V$ is likely lower and its $k_A$ higher:

> the geared-up green middle motors capped it nearer 48 in/s, so
> $k_V \approx (12 - k_S)/48 \approx 0.23$. For $k_A$, roughly 15 lb accelerating at 60 in/s²
> needs about 0.26 V across the drive, so $0.26/60 \approx 0.004$.

### 16.3 `softSgn` — why a bare sign function is wrong

```cpp
static double softSgn(double x, double band) {
  if (x >  band) return  1.0;
  if (x < -band) return -1.0;
  return x / band;
}
```

$$
\operatorname{softsgn}(x; \beta) =
\begin{cases}
+1 & x > \beta\\
x/\beta & |x| \le \beta\\
-1 & x < -\beta
\end{cases}
$$

> A bare `sgn()` chatters whenever the commanded rate hovers around zero, and **on a straight path
> `cmd.w` does exactly that** — so an undeadbanded $k_{S,\text{ang}}$ term would slam
> $\pm k_{S,\text{ang}}$ volts of differential between the two sides every tick, which the robot
> feels as a shimmy and the log shows as a square wave. Below the band the term fades out
> linearly, which is also **the honest model: stiction cannot be "overcome" in a direction the
> robot is not moving.**

The bands are the **same thresholds `tuner::characterize()` uses** to decide a sample's sign is
meaningful — below them it did not measure $k_S$, so below them there is no $k_S$ to apply:

```cpp
double ff_kS_band_in_s  = 1.0;    // in/s,  linear
double ff_kS_band_rad_s = 0.15;   // rad/s, angular
```

### 16.4 The follower loop, tick by tick

```cpp
while (Brain.timer(msec) - start_time <= time_limit_msec) {
  double t = (Brain.timer(msec) - start_time) / 1000.0;
  if (t > tr.total_t) { exit_reason = "path_end"; completed = true; break; }

  Sample ref = at(tr, t, cursor);

  if (exit_radius > 0 &&
      hypot(tr.s[tr.n-1].x - x_pos, tr.s[tr.n-1].y - y_pos) <= exit_radius) {
    exit_reason = "exit_radius"; completed = true; break;
  }

  wheelVelUpdate();
  double ptheta = compassToMath(getInertialHeading());

  // ---- THE ONE LINE THAT DIFFERS BETWEEN THE TWO FOLLOWERS ----
  Command cmd = use_ltv
      ? ltv    (x_pos, y_pos, ptheta, ref.x, ref.y, ref.theta, ref.v, ref.w)
      : ramsete(x_pos, y_pos, ptheta, ref.x, ref.y, ref.theta, ref.v, ref.w,
                ramsete_b, ramsete_zeta);

  // ---- Feedforward ----
  double alpha_ref = 0;
  if (cursor + 1 < tr.n) {
    double dt_ref = tr.s[cursor+1].t - tr.s[cursor].t;
    if (dt_ref > 1e-4) alpha_ref = (tr.s[cursor+1].w - tr.s[cursor].w) / dt_ref;
  }
  double V_lin = drive_kS     * softSgn(cmd.v, ff_kS_band_in_s)  + drive_kV     * cmd.v + drive_kA     * ref.a;
  double V_ang = drive_kS_ang * softSgn(cmd.w, ff_kS_band_rad_s) + drive_kV_ang * cmd.w + drive_kA_ang * alpha_ref;

  double left_output  = V_lin - V_ang;
  double right_output = V_lin + V_ang;

  // ---- Per-side velocity feedback ----
  double W = distance_between_wheels;
  double v_l_target = cmd.v - cmd.w * W * 0.5;
  double v_r_target = cmd.v + cmd.w * W * 0.5;
  left_output  += drive_kP_vel * (v_l_target - vl_meas);
  right_output += drive_kP_vel * (v_r_target - vr_meas);

  // ---- Battery compensation ----
  double comp = 12.0 / Brain.Battery.voltage(volt);
  if (comp < batt_comp_min) comp = batt_comp_min;    // 1.00 -- never scales DOWN
  if (comp > batt_comp_max) comp = batt_comp_max;    // 1.25
  left_output *= comp;  right_output *= comp;

  if (min_speed) scaleToMin(left_output, right_output, min_output);
  scaleToMax(left_output, right_output, max_output);
  // ...four slew clamps against the GLOBAL prev_*_output, byte-identical to moveToPoint's...

  double cross = crossTrack(tr, x_pos, y_pos, cursor, 20);
  ...
  driveChassis(left_output, right_output);
  if (fabs(ref.v) > follow_stall_min_ref_v && stallCheck(left_output, right_output)) {
    exit_reason = "stalled"; break;
  }
  wait(motion_tick_msec, msec);
}
```

**Points worth pulling out:**

**Sign of `V_ang`.** In the **math frame** positive $\omega$ is counter-clockwise, which for a
robot means the *left* side slows and the *right* speeds up — hence `left = V_lin - V_ang`,
`right = V_lin + V_ang`.

**Differential kinematics.** The per-side targets are the standard tank-drive inverse kinematics:

$$
v_L = v - \frac{\omega W}{2}, \qquad v_R = v + \frac{\omega W}{2}
$$

**Angular acceleration comes from the profile, not from differentiating the command:**

> rather than from differentiating the commanded `w`, which would be feeding back the controller's
> own noise multiplied by $k_{A,\text{ang}}$.

**Battery compensation never scales DOWN:**

> Applied **BEFORE** the clamp, so the scaling happens in the same units the clamp is expressed in.
> Never scales down: on a fresh battery reading over 12 V the motors are still commanded in volts,
> and derating them would make a freshly charged robot **slower** than a half-flat one.

**There is deliberately NO heading-correction PID here:**

> The pose controller above **IS** the heading controller; the project's heading PID stacked on
> top would be two controllers fighting over one axis. `V_ang` goes into the log's `hout` column
> instead, which preserves that column's meaning — still "the part of the command that differs
> between the two sides".

**Per-side wheel velocity reads each drive group's encoder average**, which on the all-blue drive
is on a true inches scale (§1.2; the previous mixed drive had to read the blue motors by name):

```cpp
static void wheelVelUpdate() {
  double now = Brain.timer(msec);
  double dt = (now - prev_wheel_t) / 1000.0;
  if (dt <= 0.002) return;                          // same jitter guard as odometry
  double l = getLeftRotationDegree();
  double r = getRightRotationDegree();
  double raw_l = ((l - prev_l_deg) / 360.0) * wheel_distance_in / dt;
  double raw_r = ((r - prev_r_deg) / 360.0) * wheel_distance_in / dt;
  vl_meas += vel_filter_alpha * (raw_l - vl_meas);
  vr_meas += vel_filter_alpha * (raw_r - vr_meas);
  ...
}
```

**The A/B fairness property.** Everything except one line is shared between the two controllers,
"which is exactly what makes an A/B between them a fair comparison."

### 16.5 `FollowStats` — geometric error, not reference error

```cpp
struct FollowStats {
  double rms_cross;      // in
  double max_cross;      // in
  double final_pos_err;  // in, from the last sample of the trajectory
  double elapsed_s;
  int ticks;
  const char* reason;
};
```

> The cross-track figures are **GEOMETRIC** distance from the path, **not** error against the
> time-indexed reference: a robot exactly on the line but a third of a second behind schedule has
> huge reference error and zero path error, **and the fix for being late is kV/kA, not b/zeta.**

$$
\text{rms\_cross} = \sqrt{\frac{1}{N}\sum_{k=1}^{N} d_k^2}
$$

`final_pos_err` is recorded **after** `motionEnd`, which waits 150 ms for the robot to stop
rolling when `exit` is true — so it is the settled miss, not the miss at the instant the loop
broke.

### 16.6 Fallback behaviour

```cpp
bool use_ltv = (path_follower == Follower::LTV);
if (use_ltv && !ltvBuildTable()) {
  printf("# follow(): LTV table unavailable (%s) -- falling back to Ramsete\n", ltvError());
  use_ltv = false;
}
```

> Normally this is a no-op — `runPreAutonomous()` built it at power-on — but a `PathTest` run
> straight off a fresh download would otherwise reach the first tick with no gains. If it cannot
> be built, say so and fall back to Ramsete **rather than driving a trajectory with no pose
> feedback at all.**

And a layer deeper, if the table failed to build, `ltv()` itself returns the **pure feedforward**
rather than zero:

> Zero would stop the robot dead mid-path; the feedforward at least completes the motion open-loop,
> and `follow()` has already printed the failure loudly.

---

## 17 · Ramsete

**Files:** `custom/include/path/ramsete.h`, control law in `custom/src/path/ramsete.cpp`

### 17.1 The error state

All three controllers in this project (Ramsete, LTV, and conceptually the point moves) work with
the **reference pose expressed in the robot's frame**:

$$
\begin{aligned}
e_x &= \phantom{-}\cos\theta_p\,\Delta x + \sin\theta_p\,\Delta y &&\text{forward error, in}\\
e_y &= -\sin\theta_p\,\Delta x + \cos\theta_p\,\Delta y &&\text{left error, in}\\
e_\theta &= \operatorname{wrap}_\pi(\theta_r - \theta_p) &&\text{heading error, rad}
\end{aligned}
$$

with $\Delta x = x_r - x_p$, $\Delta y = y_r - y_p$. This is a plain rotation of the position error
into the body frame — in the **math** frame, where $\theta$ is CCW from $+X$, the body axes are
$(\cos\theta, \sin\theta)$ forward and $(-\sin\theta, \cos\theta)$ left.

```cpp
double dx = rx - px, dy = ry - py;
double c = cos(ptheta), s = sin(ptheta);
double e_x  =  c * dx + s * dy;
double e_y  = -s * dx + c * dy;
double e_th = wrapPi(rtheta - ptheta);
```

**This block is byte-identical in `ramsete()` and `ltv()`.** The controllers differ only in what
they do with it.

### 17.2 The control law

```cpp
double k = 2.0 * zeta * sqrt(rw * rw + b * rv * rv);
double sinc = (fabs(e_th) < 1e-6) ? 1.0 : sin(e_th) / e_th;

cmd.v = rv * cos(e_th) + k * e_x;
cmd.w = rw + k * e_th + b * rv * sinc * e_y;
```

$$
\begin{aligned}
k &= 2\zeta\sqrt{\omega_r^2 + b\,v_r^2} \qquad [\text{s}^{-1}]\\[4pt]
v &= v_r\cos e_\theta + k\,e_x\\[2pt]
\omega &= \omega_r + k\,e_\theta + b\,v_r\operatorname{sinc}(e_\theta)\,e_y
\end{aligned}
$$

Ramsete is a **nonlinear tracking controller**, derived by choosing a Lyapunov candidate on the
error state and then choosing $(v, \omega)$ so that $\dot V \le 0$ along the closed-loop
trajectories. The derivation is standard in the mobile-robotics literature; what matters for
reading this code is the role and behaviour of each term.

**Term by term:**

| Term | Role |
| --- | --- |
| $v_r\cos e_\theta$ | feedforward speed, **projected onto the robot's actual heading** — the same idea as the $\cos$ factor in `moveToPoint` (§11.2) |
| $k\,e_x$ | proportional correction on along-track error: behind schedule → speed up |
| $\omega_r$ | feedforward turn rate, from $\kappa\dot s$ |
| $k\,e_\theta$ | proportional correction on heading error |
| $b\,v_r\operatorname{sinc}(e_\theta)\,e_y$ | **the interesting one**: turn to correct *lateral* error, scaled by how fast you are going |

That last term is the heart of it. A differential drive cannot correct lateral error directly — it
has to *steer* into it, and it can only steer effectively while moving. The $v_r$ factor encodes
exactly that.

### 17.3 The two numerical guards

**`sinc` has a removable singularity that must be handled:**

```cpp
double sinc = (fabs(e_th) < 1e-6) ? 1.0 : sin(e_th) / e_th;
```

$$
\lim_{x\to0}\frac{\sin x}{x} = 1
$$

> The singularity at $e_\theta = 0$ is removable, but the naive $\sin(e)/e$ returns **NaN** there —
> **and $e_\theta = 0$ is where a robot following its path well spends essentially all of its
> time**, so the unguarded form fails in the good case.

**Reverse needs no special-casing:**

> $k$ is **even** in $v_r$ (it appears squared), and the $b\,v_r\operatorname{sinc}\,e_y$ term
> **flips sign** with $v_r$ — which is right: a reversing robot steers the opposite way to correct
> the same lateral error.

### 17.4 The units trap on `b`

This is the single largest trap in the file, and it is called out in three places.

In the control law $b$ multiplies $v^2$ to produce something with the units of $\omega^2$:

$$
[b] = \frac{[\omega^2]}{[v^2]} = \frac{\text{s}^{-2}}{\text{in}^2\text{s}^{-2}} = \text{in}^{-2}
$$

so **$b$ is a reciprocal LENGTH SQUARED** — and this project is in **inches** while every published
value is metric:

$$
b = 2.0\ \text{m}^{-2} = \frac{2.0}{39.3701^2} = 0.00129\ \text{in}^{-2}
$$

> **Pasting 2.0 straight in from a WPILib example makes the gain 1550 times too large.**

```cpp
double ramsete_b = 0.0013;
double ramsete_zeta = 0.70;
```

$\zeta$ is dimensionless damping, $0 < \zeta < 1$, canonical 0.7. Bigger $b$ converges onto the
path harder (and rings if pushed).

> Both are **far less important than the feedforward** above — if paths are tracking badly, look at
> kV/kA first.

### 17.5 Why LTV replaced it as the default

The rollback switch is one line:

```cpp
Follower path_follower = Follower::LTV;   // or Follower::Ramsete
```

> **That line is also the rollback.** If LTV ever misbehaves at a competition, set it to
> `Follower::Ramsete`, rebuild, and the old `b`/`zeta` gains are live again exactly as they were.

The argument for the switch, from `docs/ltv-tuning.md`:

> Ramsete's two knobs are `b` and `zeta`. `zeta` is damping, and `b`… is a reciprocal length
> squared. **Nobody can look at `b = 0.0013` and say whether it is sensible**, which is exactly how
> the "paste 2.0 from a WPILib example and it is 1550× too big" trap exists.
>
> LTV replaces them with **tolerances in units you can measure with a tape**:
> *"Five inches off the path is about as much as I will accept, and I am willing to spend two
> radians per second of turning to fix it."* You state that; the controller solves for the gains
> that make it true.
>
> It is also what makes the auto-tuner possible — **a machine can search tolerances meaningfully
> in a way it cannot search `b`.**

---

## 18 · LTV — the LQR-based follower

**Files:** `custom/include/path/ltv.h` (84 lines), `custom/src/path/ltv.cpp` (405 lines)

> No Eigen, no heap, no matrix bigger than 2×2 — the whole thing is a few hundred microseconds of
> arithmetic, solved once at startup.

### 18.1 The linearized error dynamics

Take the same error state $\mathbf{e} = [e_x\ e_y\ e_\theta]^\top$ that Ramsete uses. Linearizing
the unicycle error dynamics about a reference travelling at speed $v$ with zero turn rate, and
taking the **corrections** $(\delta v, \delta\omega)$ as the inputs:

$$
A = \begin{bmatrix} 0 & 0 & 0\\ 0 & 0 & v\\ 0 & 0 & 0 \end{bmatrix},
\qquad
B = \begin{bmatrix} 1 & 0\\ 0 & 0\\ 0 & 1 \end{bmatrix}
$$

Reading $A$ physically: **the only coupling in the whole system is that heading error turns into
lateral error at a rate proportional to speed** ($\dot e_y = v\,e_\theta$). That is the entire
content of "a differential drive steers into lateral error."

### 18.2 $A$ is nilpotent, so the discretization is exact

$$
A^2 = 0
$$

(the only non-zero entry of $A$ is $A_{12}$, and $A^2_{1j} = A_{12}A_{2j} = 0$ since row 2 of $A$
is zero.)

Therefore the matrix exponential **terminates after two terms**, and the zero-order-hold
discretization needs no series truncation — the two-term expansion **is** the exact answer:

$$
A_d = e^{A\,dt} = I + A\,dt =
\begin{bmatrix} 1 & 0 & 0\\ 0 & 1 & v\,dt\\ 0 & 0 & 1\end{bmatrix}
$$

$$
B_d = \left(\int_0^{dt} e^{A\tau}\,\mathrm{d}\tau\right) B = \left(I\,dt + \tfrac{A\,dt^2}{2}\right)B =
\begin{bmatrix} dt & 0\\ 0 & v\,dt^2/2\\ 0 & dt\end{bmatrix}
$$

### 18.3 The problem splits into two independent LQRs

Look at the sparsity of $B_d$: **$e_x$ is driven only by the first input and touches nothing else,
while $e_y$ and $e_\theta$ are driven only by the second.** With a diagonal $Q$ and $R$ the problem
separates, and the gain matrix comes out **block diagonal**:

$$
K = \begin{bmatrix} k_1 & 0 & 0\\ 0 & k_2 & k_3 \end{bmatrix}
$$

> because along-track error is only correctable with linear velocity and lateral/heading error is
> only correctable with angular velocity. There are no cross terms to store. **That split is why
> there is no 3×3 anything in this file.**

```cpp
struct LtvGains {
  double k1;  // (in/s) per in of along-track error
  double k2;  // (rad/s) per in of cross-track error -- SIGNED with travel
  double k3;  // (rad/s) per rad of heading error
};
```

### 18.4 The cost — Bryson's rule

$$
Q = \operatorname{diag}\!\left(\frac{1}{q_x^2},\ \frac{1}{q_y^2},\ \frac{1}{q_\theta^2}\right),
\qquad
R = \operatorname{diag}\!\left(\frac{1}{r_v^2},\ \frac{1}{r_\omega^2}\right)
$$

Every knob is a **tolerance in its own unit**:

- each $q$ is *"an error this big is just barely acceptable"*;
- each $r$ is *"a correction this big is just barely acceptable to spend"*.

**The ratio is what sets the gain**, so halving a $q$ and halving the matching $r$ leaves the robot
driving exactly the same. **SMALLER $q$** = tighter tracking, hotter gain, more ringing.
**SMALLER $r$** = stingier corrections, softer gain.

```cpp
double ltv_q_x = 2.5;       // in     -- along-track error tolerance
double ltv_q_y = 5.0;       // in     -- cross-track error tolerance
double ltv_q_theta = 2.0;   // rad    -- heading error tolerance
double ltv_r_v = 40.0;      // in/s   -- linear correction effort
double ltv_r_w = 2.0;       // rad/s  -- angular correction effort
double ltv_dt = 0.01;       // s      -- discretization step
```

**The same units trap as `ramsete_b`, one layer up.** These are WPILib's defaults *converted*:
0.0625 m → 2.46 in, 0.125 m → 4.92 in, 1 m/s → 39.4 in/s.

> Pasting 0.0625 in here asks for a **sixteenth of an inch** of along-track accuracy and produces
> a gain about **forty times too hot.**

The symptom table from `tuning.cpp`:

| Symptom | Fix |
| --- | --- |
| cuts corners / drifts wide on curves | lower `ltv_q_y` |
| oscillates side to side on a straight | raise `ltv_q_y`, or raise `ltv_r_w` |
| ends the path pointing off-heading | lower `ltv_q_theta` |
| snakes / over-rotates | raise `ltv_q_theta` or `ltv_r_w` |
| runs behind schedule the whole path | **fix kV/kA FIRST**, then lower `ltv_q_x` |
| surges and lurches along the path | raise `ltv_q_x` |

`ltv_dt` is insensitive: "over 0.008 to 0.012 the gains move about 1.5%, which is far below what
the tolerances are known to within, so there is no reason to chase the real loop jitter with it."

### 18.5 Block 1 — along-track, scalar, closed form

With $a = 1$ and $b = dt$, the scalar discrete algebraic Riccati equation (DARE) is

$$
p = p - \frac{p^2 b^2}{r + p b^2} + q
$$

Multiplying through by $(r + pb^2)$ and cancelling:

$$
b^2 p^2 - q b^2 p - q r = 0
$$

whose positive root is

$$
\boxed{\ p = \frac{q}{2} + \sqrt{\frac{q^2}{4} + \frac{q r}{b^2}}\ }
\qquad\text{and}\qquad
k_1 = \frac{b\,p}{r + p b^2}
$$

```cpp
static double solveBlock1(double q, double r, double dt) {
  double p = q * 0.5 + sqrt(q * q * 0.25 + q * r / (dt * dt));
  return dt * p / (r + p * dt * dt);
}
```

> **No iteration, and no way for it to fail to converge — which is worth having on the axis that
> sets driving speed.**

Critically, **$v$ does not appear in block 1 at all**. That is why `k1` is a single number rather
than a table column, and why *"the 'time varying' in the controller's name is entirely about $k_2$
and $k_3$."*

### 18.6 Block 2 — lateral + heading, 2×2 with one input

$$
A = \begin{bmatrix} 1 & v\,dt\\ 0 & 1\end{bmatrix},\quad
B = \begin{bmatrix} v\,dt^2/2\\ dt\end{bmatrix},\quad
Q = \operatorname{diag}\!\left(\tfrac{1}{q_y^2},\ \tfrac{1}{q_\theta^2}\right),\quad
R = \tfrac{1}{r_\omega^2}
$$

Because there is **one input**, $R + B^\top P B$ is a **scalar**, so even this block needs no
matrix inverse. It is solved by **Riccati value iteration**:

$$
P \leftarrow Q + A^\top P A - \frac{(B^\top P A)^\top (B^\top P A)}{R + B^\top P B}
$$

```cpp
static bool solveBlock2(double v, double qy, double qth, double rw, double dt,
                        double p_io[3], double* k2, double* k3) {
  double a12 = v * dt;
  double b0 = v * dt * dt * 0.5;
  double b1 = dt;
  double q0 = 1.0 / (qy * qy), q1 = 1.0 / (qth * qth), r = 1.0 / (rw * rw);

  double p0 = p_io[0], p1 = p_io[1], p2 = p_io[2];   // P is symmetric: [p0 p1; p1 p2]

  bool converged = false;
  for (int i = 0; i < ltv_solve_max_iter && !converged; i++) {
    double pb0 = p0 * b0 + p1 * b1;                  // (P B)
    double pb1 = p1 * b0 + p2 * b1;
    double s = r + b0 * pb0 + b1 * pb1;              // R + B'PB, a SCALAR
    if (!(s > 0)) { table_err = "block 2: R + B'PB went non-positive"; return false; }

    double g0 = pb0;                                 // B'PA = [pb0, pb0*a12 + pb1]
    double g1 = pb0 * a12 + pb1;

    double apa0 = p0;                                // A'PA for A = [1 a12; 0 1]
    double apa1 = p0 * a12 + p1;
    double apa2 = a12 * (p0 * a12 + p1) + (p1 * a12 + p2);

    double n0 = q0 + apa0 - g0 * g0 / s;
    double n1 =      apa1 - g0 * g1 / s;
    double n2 = q1 + apa2 - g1 * g1 / s;

    double d = max(|n0-p0|, |n1-p1|, |n2-p2|);
    double scale = 1.0 + fabs(p0) + fabs(p1) + fabs(p2);
    p0 = n0; p1 = n1; p2 = n2;
    if (!(p0 == p0) || !(p1 == p1) || !(p2 == p2)) {
      table_err = "block 2: P went non-finite"; return false;
    }
    if (d <= 1e-13 * scale) converged = true;
  }
  if (!converged) { table_err = "block 2: Riccati iteration hit ltv_solve_max_iter"; return false; }

  double pb0 = p0 * b0 + p1 * b1, pb1 = p1 * b0 + p2 * b1;
  double s = r + b0 * pb0 + b1 * pb1;
  *k2 = pb0 / s;
  *k3 = (pb0 * a12 + pb1) / s;
  p_io[0] = p0; p_io[1] = p1; p_io[2] = p2;
  return true;
}
```

Implementation details that matter:

- **$P$ is stored as three numbers** ($p_0, p_1, p_2$) because it is symmetric. This also means
  rounding cannot walk $P$ away from the symmetric solution it is supposed to converge to.
- **The convergence test is relative**, `d <= 1e-13 * scale` where `scale = 1 + |p0|+|p1|+|p2|`,
  so it means the same thing whatever the magnitudes.
- **The NaN check is `!(x == x)`**, the standard IEEE idiom.
- **`p_io` is in/out — warm-starting.** Each table row starts from the previous row's $P$, which
  *"drops a cold ~1700 iterations to a few hundred."*
- **Failure must be honoured by the caller**, "because the alternative is steering on a NaN."
- The final gain extraction is $K = (R + B^\top P B)^{-1}B^\top P A$, i.e.
  $k_2 = g_0/s$ and $k_3 = g_1/s$.

### 18.7 Building the table

```cpp
static const int ROWS = 41;     // NOT in tuning.cpp -- it dimensions a static array

static double tableVMax() {
  double top = path_max_vel * 1.15;
  if (top < ltv_table_v_min + 10.0) top = ltv_table_v_min + 10.0;
  return top;
}

bool ltvBuildTable() {
  double vmax = tableVMax();
  if (table_ok && built_qx == ltv_q_x && built_qy == ltv_q_y && built_qth == ltv_q_theta &&
      built_rv == ltv_r_v && built_rw == ltv_r_w && built_dt == ltv_dt && built_vmax == vmax) {
    return true;                                    // cache hit
  }
  ...
  if (!(ltv_q_x > 0) || !(ltv_q_y > 0) || !(ltv_q_theta > 0) ||
      !(ltv_r_v > 0) || !(ltv_r_w > 0) || !(ltv_dt > 0)) {
    table_err = "a tolerance in config/tuning.cpp is zero, negative or NaN";
    return false;
  }
  table_k1 = solveBlock1(1.0/(ltv_q_x*ltv_q_x), 1.0/(ltv_r_v*ltv_r_v), ltv_dt);
  ...
  double p[3] = { 1.0/(ltv_q_y*ltv_q_y), 0.0, 1.0/(ltv_q_theta*ltv_q_theta) };
  for (int i = 0; i < ROWS; i++) {
    double v = ltv_table_v_min + (vmax - ltv_table_v_min) * ((double)i / (double)(ROWS - 1));
    if (!solveBlock2(v, ltv_q_y, ltv_q_theta, ltv_r_w, ltv_dt, p, &k2, &k3)) { ... return false; }
    table_rows[i] = { v, k2, k3 };
  }
  ...
}
```

- **41 rows** from `ltv_table_v_min = 2.0` in/s to $1.15\times$`path_max_vel` — about **1 in/s
  apart** at the current 40 in/s. $k_2$ and $k_3$ are smooth and nearly flat in $v$ over that
  spacing, so linear interpolation between rows is well below anything the robot can feel.
- **The table extends 15% above `path_max_vel`** because `v_start` can carry a chained path in
  faster than its own profile ever plans for, and clamping to the last row is a worse answer than
  having a row there.
- **The cache checks every field.** The auto-tuner changes exactly one of them per trial, and a
  stale table would score the wrong gains. This is what makes `ltvBuildTable()` safe to call in an
  inner loop.
- **It fails closed on a nonsensical cost.** Bryson's rule divides by each tolerance, so a zero is
  an *infinite gain* and a negative one is an LQR problem with no solution at all.

### 18.8 Gain scheduling — reverse and the near-zero degeneracy

```cpp
LtvGains ltvGainsAt(double v) {
  double av = fabs(v);
  double sign = (v < 0) ? -1.0 : 1.0;

  if (av <= ltv_table_v_min) {                       // 2.0 in/s
    g.k1 = table_k1;
    g.k2 = table_rows[0].k2 * (av / ltv_table_v_min) * sign;   // FADE OUT
    g.k3 = table_rows[0].k3;
    return g;
  }
  if (av >= vmax) { /* clamp to the last row */ }

  double step = (vmax - ltv_table_v_min) / (ROWS - 1);
  int i = clamp((int)((av - ltv_table_v_min) / step), 0, ROWS - 2);
  double f = (av - table_rows[i].v) / step;
  g.k1 = table_k1;
  g.k2 = (table_rows[i].k2 + f * (table_rows[i+1].k2 - table_rows[i].k2)) * sign;
  g.k3 =  table_rows[i].k3 + f * (table_rows[i+1].k3 - table_rows[i].k3);
  return g;
}
```

**Reverse is a sign flip on $k_2$ and nothing else.** Only $|v|$ is tabulated because

$$
K(-v) = [\,k_1,\ -k_2,\ k_3\,]
$$

> a robot backing up has to steer the **OPPOSITE** way to correct the same lateral error. Ramsete
> gets this for free from the sign of $r_v$ inside its $b\,r_v\operatorname{sinc}\,e_y$ term; here
> it is explicit.

**Near zero speed the controller degrades, and it has to.** Look at $A$ with $v = 0$:

$$
A\big|_{v=0} = \begin{bmatrix} 0&0&0\\ 0&0&0\\ 0&0&0\end{bmatrix}
$$

The $e_y$ row is entirely zero and **no input reaches it**. Lateral error is **uncontrollable at a
standstill** — *"which is a fact about differential drives and not a shortcoming of the solver."*
Formally the DARE stops having a stabilizing solution there, and value iteration diverges rather
than returning something wrong, which is why the table starts at `ltv_table_v_min`.

Below that floor, $k_1$ and $k_3$ hold the first row's values and **$k_2$ fades out linearly with
$|v|$**:

> The fade is the honest extrapolation — the true $k_2$ does go to zero with $v$ — and it also
> stops a stale lateral gain from sitting there commanding a turn while the robot is stopped.

The practical consequence is the one `path_v_end` already exists for (§15.7).

### 18.9 The control law

```cpp
Command ltv(double px, double py, double ptheta,
            double rx, double ry, double rtheta, double rv, double rw) {
  Command cmd;
  cmd.v = rv;  cmd.w = rw;
  if (!table_ok) return cmd;                     // pure feedforward, not zero

  // ... e_x, e_y, e_th exactly as in ramsete() ...
  LtvGains g = ltvGainsAt(rv);
  cmd.v = rv + g.k1 * e_x;
  cmd.w = rw + g.k2 * e_y + g.k3 * e_th;
  return cmd;
}
```

$$
\begin{aligned}
v &= v_r + k_1 e_x\\
\omega &= \omega_r + k_2 e_y + k_3 e_\theta
\end{aligned}
$$

**Feedforward plus a linear correction, and that is the whole thing.**

> There is no $\cos(e_\theta)$ factor as in Ramsete, because the linearization already accounts for
> the heading error being small. It stops being true at very large heading error, where LTV pushes
> harder than Ramsete would; **a follower that far off its path has already lost, and the stall
> watchdog in `follow()` is the backstop.**

### 18.10 Verification

The solver is **verified off-robot**, and re-verifiable in one command:

```sh
python docs/ltv-reference.py
```

> That script solves the same problem in honest matrix form, diffs it against the hand-expanded
> arithmetic, and checks the Riccati residual (~1e-11) and the closed-loop eigenvalues (all inside
> the unit circle, interpolated points included). **RUN IT AFTER CHANGING ANYTHING HERE — a wrong
> gain is invisible on the field until it is expensive.**

There is also an on-robot dump:

```cpp
void ltvPrintTable();     // CSV: v, k2, k3, plus k1 and the tolerances in the header
```

> Paste it into a spreadsheet next to the reference solver's output to check the solve, exactly as
> `path::print()` exists to check trajectory generation. **k2 and k3 should rise smoothly with
> speed and nothing should be negative.**

This "verify the layer below before blaming the layer above" pattern recurs throughout the
project: `path::print()` for the trajectory, `ltvPrintTable()` for the gains, `Regression::selfTest()`
for the characterization solver, and `printPosController()` for the two encoder scales.
---

## 19 · The cascade lift

**Files:** `custom/include/subsystems/cascade.h` (205 lines), `custom/src/subsystems/cascade.cpp`
(596 lines)

It owns `left_cascade`, `mid_cascade` and `right_cascade` (the 5.5 W `half_cascade` came off on 2026-12-03) and nothing else — the intake used to be part of it,
mechanically ratcheted to the lift, and that ratchet is gone.

It used to be the most complex subsystem on the robot: two sensors fused into one height, a scale
constant, a trust band, four gates deciding whether a reading was of the lift at all, and a limit
switch with the debounce, latch, settle window and re-seat creep that landing on one at speed
requires. **All of that is gone**, and §19.7 is the record of what went and why.

What is left is smaller than it looks. **The lidar can only see the lift for the first ~3 in of
travel**, so it is a *bottom detector*, not a height signal — and above that the lift is driven
**open loop, on a duration**:

```cpp
cascade::moveFor(2500);    // up 2.5 s
cascade::moveFor(-1200);   // down 1.2 s, or until it lands
```

`moveTo()` still exists for the bottom few inches and for routines that have not been converted,
but above the band it can only ever end on its own timeout — a timed move with the units hidden.
`skills` is converted; the others are not (§19.6).

### 19.1 Conventions

- **Height 0 is the lift resting on the floor**, growing as the lift rises.
- Heights are in **LIDAR INCHES** — the sensor's own reading, which is the scale every auton height
  was written against.

> **What the sensor actually measures.** The lift is **telescopic**: a stationary section and three
> moving stages, and the beam is aimed at the **second moving stage**. A reading is that stage's
> travel, *not* the claw's height — proportional to it, since each stage of a continuously-rigged
> cascade moves a fixed multiple of the one below, but not equal to it. **Nothing in the code
> converts between the two**, and nothing should start to: every target, every constant and every
> auton number is already in the sensor's units, and a second scale is a second thing to get wrong.
> This is also why "lidar inches" do not match a tape held against the claw.

**The conversion, for reading numbers off the robot:**

$$\text{claw height} \;\approx\; 1.5 \times \text{lidar} + 1.3
\qquad\Longleftrightarrow\qquad
\text{lidar} \;\approx\; \frac{\text{claw height} - 1.3}{1.5}$$

| lidar | 2 | 4 | 6 | 12 | 15 | 24.5 | 25 |
|---|---|---|---|---|---|---|---|
| claw, in | 4.3 | 7.3 | 10.3 | 19.3 | 23.8 | **38.0** | 38.8 |

> **Measured:** the claw at 38 in reads **24.5** on the sensor. The 1.5 is the stage ratio — the
> third stage moves three units for every two of the second — and the 1.3 is the sensor offset below.
> One measurement, but it lands exactly on what the geometry predicts ($1.5 \times 24.5 + 1.3 =
> 38.05$), which is what makes one enough. **It is for humans, not for the code**: use it to turn a
> taped height into a target, and do not add a converter.

- The sensor also reads ~1.3 in low (it shows 0 with the lift about 1.3 in up, and saturates at
  0.04 for the first ~0.7 in of travel). That offset is part of the scale, not something corrected
  out.
- **Raising the lift is `spin(reverse, ...)` on all three motors.** `driveLift()` hides that: positive
  volts raise, negative lower, and nothing outside it touches the motors.

### 19.2 One sensor, and what it can see

```cpp
static double readLidar() {                        // -1 = not a reading of the lift
  if (!cascade_height_sensor.isObjectDetected()) return -1;
  if (cascade_height_sensor.objectDistance(mm) >= cascade_lidar_invalid_mm) return -1;   // 9000

  double raw = cascade_height_sensor.objectDistance(distanceUnits::in);
  if (raw >= cascade_lidar_max_in) { lidar_rejects++; return -1; }                       // 60

  double size = cascade_height_sensor.objectRawSize();
  if (cascade_lidar_min_size > 0 && size >= 0 && size < cascade_lidar_min_size) {        // 35
    lidar_rejects++; return -1;
  }
  return raw;
}
```

Three ways a sample comes back `-1`, and **none of them is an error**:

| gate | value | what it means |
|---|---|---|
| `isObjectDetected` / `cascade_lidar_invalid_mm` | 9000 mm | the V5 distance sensor reports ~9999 mm when it sees nothing. **Above the band this is what it says on every cycle** |
| `cascade_lidar_max_in` | **3.0 in** | the edge of the range the beam can still see the lift over. Past it, it is looking at whatever is behind the lift |
| `cascade_lidar_min_size` | 35 | a return too weak to be the lift. The lift returns 47–62; false targets returned 3–23, with nothing in between |

> **`cascade_lidar_max_in` is a statement about the hardware, not a gate protecting a signal.** Where
> the sensor ended up mounted, the beam loses the lift after about three inches of travel. Set it a
> little *below* where the reading actually stops being trustworthy, so a marginal reading at the
> limit of the beam's reach is never mistaken for the floor. **Raise it if the mount improves** and
> more of the travel comes back under measurement — nothing else has to change.

### 19.3 `sampleHeight()`

```cpp
static void sampleHeight() {
  double raw = readLidar();
  if (raw >= 0) { height_in = raw; sensor_ok = true; }
  else          { sensor_ok = false; }   // out of the band: height_in holds, nobody may use it
}

double height()      { return height_in; }
bool   sensorValid() { return sensor_ok; }
```

Called every tick from **two** places: `driveLift()`, so the reading a move acts on was taken on the
tick it acts, and the worker's idle branch, so the screen stays live with the lift parked and
nothing commanding the motors. Both write the same freshly-read value, so racing on it is harmless.

`height_in` holding its last in-band value once the lift leaves is deliberate and harmless —
`sensor_ok` is false there, and every reader that could act on the number checks it first. **Nothing
counts how often the lift leaves the band**, because that happens on every cycle; a counter of it
would only be a count of how many times the lift went up. (The old `sensorLost()` timer and the
dropout/reject counters are gone for the same reason: they measured a failure that is now the
normal state.)

### 19.4 `atBottom()` — the one thing the sensor is for

```cpp
bool atBottom() { return sensor_ok && height_in <= cascade_bottom_stop_in; }   // 0.75 in
```

No latch, no debounce, no backstop, nothing to reset. It is a live reading, so driving up clears it
by itself, and near the floor is exactly where the lidar is at its best — 0.04 in with the lift on
the ground, tracking smoothly up from there.

**Out of range is not the bottom.** The lift is out of range for most of its travel, and answering
"yes" there would refuse every down command above a few inches. Saying "no" there is what makes the
whole arrangement work: down commands are free everywhere except the floor.

> This is what lets **every timed descent be over-long instead of exact** (§19.6). `moveFor(-1000)`
> means "down, and I don't care exactly how far" — the floor ends it. If a landing ever fails to
> set `BOTTOM`, that descent runs its full duration with the lift already down, which is the one
> failure worth watching for on the debug screen.

### 19.5 `driveLift()` — the sole path to the motors

```cpp
static void driveLift(double volts) {
  sampleHeight();                                  // this tick's reading, for everything below

  if (volts < 0 && atBottom()) {
    liftStop(hold);                                // all three motors
    return;
  }
  liftSpin(volts);                                 // positive = up = reverse, all three
}
```

`liftSpin()` and `liftStop()` are the only two functions that name a cascade motor; since the
rebuild there are three (`left_cascade`, `mid_cascade`, `right_cascade`) and every
spin and stop in the subsystem reaches all of them through those two.

**One refusal, and only on the way down.** Nothing refuses an up command at any height, because
nothing up there knows anything.

It is not the catastrophe it used to guard. The string on the winch could once pay out its slack at
the floor and re-wrap the other way around the spool, hauling the lift back up and taking the height
reference with it — **the anti-backdrive string prevents that now**. What the refusal buys is a lift
that stops when it lands instead of grinding into the floor for the rest of a timed move: with every
descent now a duration rather than a target, that is the difference between a descent that is
*deliberately over-long* and one that stalls.

If the sensor dies outright, `atBottom()` simply never fires and a descent runs its full duration —
the lift ends up pressed into the floor rather than resting on it. Unpleasant, not destructive.

`stop(hold)` every tick is idempotent, so a driver leaning on L1 at the floor does not strobe the
motors. `driveLiftRaw()` is the same function with the refusal removed, used only while
`cascade_raw_mode` is set (§19.8).

### 19.6 The move worker

Three kinds of move, picked per command and latched for its duration:

| | picked when | what it does | ends on |
|---|---|---|---|
| **timed** | `moveFor()` | `±move_volts`, one direction | **the clock**, or `atBottom()` on the way down |
| **bang-bang** | `moveTo()`, the default | `±move_volts` at the target | arrival band, sign flip, `atBottom()`, timeout |
| **PID** | `moveTo()` with `cascade_pid_moves` | `cascade_kp/ki/kd` + `cascade_kf` | `pid.targetArrived()`, plus the above |

> **Timed is the one autons should use.** The sensor sees the bottom ~3 in, so above that a height
> move can only ever end on its timeout — which is a timed move with the units hidden. `moveFor()`
> says it out loud, so the number written in the auton is the number that decides what happens.

```cpp
bool use_pid = cascade_pid_moves;                  // all three latched: cannot change mid-move
bool timed   = timed_move;
double dir   = drive_dir;                          // +1 up, -1 down

double start_err = timed ? 0 : target_in - height();

while (Brain.timer(msec) - start_time <= timeout_ms && cmd_gen == my_gen && !cancelled) {
  double h = height();
  double out;

  if (timed) {
    out = dir * move_volts;                        // the loop's own time limit IS the move

  } else if (use_pid) {
    if (pid.targetArrived()) break;
    out = pid.update(h);
    if (!atBottom()) out += cascade_kf;            // gravity feedforward
    out = clamp(out, -move_volts, move_volts);

  } else {
    double err = target_in - h;
    if (fabs(err) <= cascade_move_tolerance_in) break;   // there
    if (err * start_err < 0) break;                      // stepped past it
    out = (err > 0) ? move_volts : -move_volts;
  }
  last_output = out;
  driveLift(out);

  if (timed) {
    if (dir < 0 && atBottom()) break;                    // landed
  } else if (atBottom() && target_in <= h + cascade_bottom_arrive_in) {
    break;                                               // on the floor, nowhere lower
  }
  wait(motion_tick_msec, msec);
}
```

**For a timed move, running out of time is the ending, not a failure.** The elapsed-time test at the
top of the loop *is* the move. The only thing that can end one early is landing — which is what lets
every descent be given a generous duration instead of an exact one.

**A bang-bang move ends two ways, and needs both.** Landing inside `cascade_move_tolerance_in`
(0.5 in) is the normal one. The sign check is the backstop: at 12 V the lift covers roughly 0.16 in
per 10 ms tick, so a band tight enough to be worth having can be **stepped straight over between two
samples**.

**Speed is the other knob**, in **volts** (0–12, default full), on every kind of move:
`moveFor(ms, volts)` and `moveTo(h, ms, volts)`. Worth turning down for a gentle set-down, or for a
deliberate stall into the hard stop where 12 V only heats the motors. A call that names no speed gets
`cascade_move_volts` (12 V).

**Fresh PID per move**, so the gains are re-read from the globals every time — a tuner writing
`cascade_kp` takes effect on the very next move. Only with `cascade_pid_moves` set; `TuneCascade`
refuses to run without it.

The thread is still called `pidTask` because the ownership protocol around it is: `isPidActive()` /
`cancelMove()` / `pid_active` mean the same thing whichever loop is running, and every caller and
screen already speaks it.

| knob | default | what it is |
|---|---|---|
| `cascade_move_volts` | 12 V | default speed; the last argument (volts) overrides per call |
| `cascade_bottom_stop_in` | 0.75 in | the floor: down refused, and where a timed descent ends |
| `cascade_lidar_max_in` | 3.0 in | how far up the beam can still see the lift |
| `cascade_pid_moves` | `false` | `moveTo` runs bang-bang, or the height PID |
| `cascade_move_tolerance_in` | 0.5 in | `moveTo` arrival band — crossed, not settled into |
| `cascade_bottom_arrive_in` | 0.5 in | slack when a `moveTo` ends on the bottom |

**Which routines are converted:** `skills` only. Everything else still calls `moveTo` with a
height and a 1000 ms limit, which above the band means "full volts for 1000 ms" — the same motion,
written misleadingly. Converting them is mechanical (the timeout *was* the real limit), but the
raises want re-timing rather than copying, since every one of them was capped at the same 1000 ms
regardless of the height it asked for.

### 19.7 What was removed, and why

Three mechanisms for answering *"where is the lift"* and *"is it on the floor"*, all deleted, all
for the same reason: **the hardware they were compensating for was fixed.** They are worth knowing
about because they explain the shape of what is left.

**The encoders.** The height came from the motor encoders, scaled by `cascade_in_per_rev` into lidar
inches, with `syncFromLidar()` dragging their offset toward the sensor wherever the sensor could be
trusted. Around that sat a trust band, a jump gate, a re-sync timer, a stability window, a live
in/rev estimator, and `cascade_encoder_only` for running with the lidar off the robot.

> All of it existed because the beam had **no one stage it could hold onto**: past ~13 in a
> *different* stage of the telescoping cascade crossed it and got ranged instead — reported as a
> perfectly valid reading, at a plausible height, moving at half the right speed. Logged: the lidar
> moved 4.97 in while the lift moved 8.6 in, a ratio of 0.58.

The mount was rebuilt to track the second moving stage through the whole travel, and the entire
apparatus went with the problem.

**The limit switch.** `cascade_bottom` on 3-wire port E: a physical contact the lift landed on at
full speed, plus the debounce, landing latch, settle window and re-seat creep that a landing at
speed needs (the switch trips, the lift carries past it, the switch *re-opens*, and the down command
is no longer refused — so the overshoot feeds itself).

> It existed because the string could pay out its slack at the floor and re-wrap the other way around
> the spool, hauling the lift back up — not a failure worth trusting a reading to catch. **The
> anti-backdrive string prevents the re-spooling**, so the bottom is a height again, and the lidar
> reads that height well.

**Slack detection.** Watch the motor current while descending and call it slack when the load
collapses. The idea was sound and the signal was not: measured on a real descent the lift drew
~0.45 A lowering *against* gravity and ~0.68 A holding station — **less** current carrying the load
than not. No threshold separates those, so it never ran.

**What it costs.** Nothing dead-reckons any more, so a dropout is no height at all (§19.3). And if
the beam ever picks up a different stage again, the height comes back **wrong rather than stale** —
a wrong slope, tracking at a fraction of the right speed, which no validity check catches — with
nothing in software watching for it. That is a mounting problem, and it is the price of this being
simple.

### 19.8 `dropToPin` and `manualControl`

`dropToPin()` is an ordinary height move to `cascade_pin_height_in` (3.0), made blocking by polling
`pid_active` and `cmd_gen`:

```cpp
while (pid_active && cmd_gen == my_gen &&
       Brain.timer(msec) - start_time <= timeLimitMsec + cascade_drop_grace_msec) {
  wait(motion_tick_msec, msec);
}
```

> It used to drive down at a fixed voltage and watch for the height to stop changing — the right
> idea for a sensor that measures the **lift**, because when the claw lands the lift stops but the
> motors keep turning, paying string off the spool. A measured height makes the detection
> unnecessary rather than impossible.

`manualControl()` is the driver's thread: **L2 up at 12 V, L1 down at 12 V**, both open loop,
neither a controller. Up the motors fight gravity the whole way; down there is nothing to close a
loop around when the intent is simply "all the way". `driveLift()` cuts the down command at the
bottom, which is the same thing an auton `moveTo(0)` does.

```cpp
static const double MANUAL_VOLTS = 12;             // not a tunable, on purpose
```

> `cascade_manual_volts` used to be a knob. It was removed rather than left at 12: there is nothing
> to ramp toward in either direction and nothing a smaller number buys, so all a knob could do is
> quietly slow the driver's lift for a match. **The per-move speed on `moveTo()` is for autons and
> never reaches the bumpers** — pressing one cancels whatever move was running, at whatever speed,
> and takes the motors at 12 V.

Neither direction needs the lidar, which is why manual control is what still works when the sensor
is out: a height move gives up without it and this does not.

**Raw mode** (`cascade_raw_mode`) sends both bumpers straight to `driveLiftRaw()` — no bottom stop,
no sensor check, no controller — and cancels any active move every tick so nothing fights the driver
for the motors. It is a match-day escape hatch for a failed sensor, set in `tuning.cpp` before the
match rather than bound to a button, because a lift with no bottom stop should not be one
fat-fingered press away. **In raw mode the driver is the bottom stop.**

### 19.9 The ownership protocol

Only one thing may command the motors at a time, and there are three claimants: the move worker,
`dropToPin()` (itself a move), and `manualControl()`.

```cpp
void cancelMove() { cancelled = true; pid_active = false; }
```

**The rule:** whoever wants the motors **cancels first**, and the loser abandons **without issuing a
final motor command** — a parting `stop()` would fight whoever is about to drive them. The worker
notices within one 10 ms tick, either through `cancelled` or through `cmd_gen` changing underneath
it, which is how a newer `moveTo` supersedes an older one.

```cpp
// manualControl()
if (controller_1.ButtonL2.pressing()) {
  if (pid_active) cancelMove();
  driveLift(MANUAL_VOLTS);         // 12 V, always
}
...
} else if (!pid_active) {          // the idle branch is GUARDED
  liftStop(coast);                 // all three motors
}
```

> Without that guard this 10 ms `stop()` would **strobe** against the move's output and the lift
> would stutter instead of holding.

### 19.10 Where zero comes from

Nowhere. There is no `zeroHeight()` any more.

> The lidar is absolute: the lift does not have to be resting on the floor at power-on, and there is
> no reference carried forward for a bad start to corrupt.

`runPreAutonomous()` calls `cascade::start()` where the zeroing used to be, so the height is sampled
and live on the debug screen while the selector is up. `runDriver()` deliberately does not reset the
cascade motors either — there is nothing to reset.

### 19.11 Diagnostics exposed

| call | what it is for |
|---|---|
| `height()` | the height, in lidar inches — what everything reads |
| `sensorValid()` | is the lift inside the sensor's range — i.e. near the floor |
| `lidarInches()` | the sensor read again, raw, −1 for nothing |
| `atBottom()` | on the floor, down commands refused |
| `motorAmps()` | average lift current; nothing reads it |
| `targetHeight()` / `lastOutput()` | what the active move wants, and its last output |

> There are no dropout or reject counters any more: the lift leaves the sensor's range on every
> cycle, so a count of that would only be a count of how many times it went up.

---

## 20 · Color sorting

**Files:** `custom/include/subsystems/colorsort.h` (132 lines), `custom/src/subsystems/colorsort.cpp` (692 lines)

### 20.1 The game problem

Pins are **two-tone** and there are exactly four of them — **red/blue, yellow/blue, yellow/red,
yellow/yellow** — and each can be intaked either end first. The sorter reads **both ends** as the
pin crosses `pin_color`, which tells it which type of pin it is *and* which way round, then fires
`pin_swap` to turn the pin around if it is facing the wrong way.

**What "the wrong way" means is a TABLE, not a rule.**

### 20.2 The policy table

```cpp
// custom/src/config/tuning.cpp
//                          Red ally             Blue ally            Yellow mode
PinPolicy colorsort_policy[COLORSORT_PIN_TYPES] = {
  {PinType::RedBlue,      PieceColor::Red,     PieceColor::Blue,    PieceColor::None  },
  {PinType::YellowBlue,   PieceColor::Yellow,  PieceColor::Blue,    PieceColor::Yellow},
  {PinType::YellowRed,    PieceColor::Red,     PieceColor::Yellow,  PieceColor::Yellow},
  {PinType::YellowYellow, PieceColor::None,    PieceColor::None,    PieceColor::None  },
};
```

**Each cell is the end you want LEADING** once the pin is through the intake.
`PieceColor::None` means *never flip this type*. The column comes from what the sorter is keeping.

The default keeps your alliance colour forward when the pin has an end in that colour, and
otherwise puts the yellow (neutral, scoreable) end forward. **Yellow/yellow is symmetric, so it is
`None` everywhere — a flip cannot change it.**

**What the table expresses that the old rule could not.** The previous logic flipped every pin
whose leading end was not our colour, **including pins with no end of our colour at all**:

> a yellow/red pin on blue alliance came out non-blue whichever way round it went, so **the whole
> ~1 s flip sequence was spent to change nothing.**

### 20.3 Reading a pin

**Hue classification** — three bands, two edges:

```cpp
PieceColor classifyHue(double hueDeg) {
  if (hueDeg <= colorsort_red_max_hue)         return PieceColor::Red;      // <= 40
  else if (hueDeg <= colorsort_yellow_max_hue) return PieceColor::Yellow;   // <= 130
  else                                          return PieceColor::Blue;
}
```

Pins read roughly red 10, yellow 60, blue 220 on the V5 optical.

> **NOTE: `classifyHue()` has no wrap handling, and reds wrap through zero. A piece reading hue 357
> lands in the Blue branch.** (Recorded as a known limitation, not fixed.)

**`readPin()` — the crossing read:**

```cpp
static PinReading readPin() {
  ...
  wait(colorsort_lead_settle_msec, msec);          // 30 ms -- let the sensor fill with the pin
  if (!isNear()) { CSLOG("pin    gone before the settle finished   <-- TOO FAST"); return r; }

  bool saw_red = false, saw_yellow = false, saw_blue = false;
  PieceColor candidate = PieceColor::None;
  int run = 0;

  while (isNear() && r.dur_ms < colorsort_read_max_msec) {     // 400 ms ceiling
    PieceColor sample = classifyHue(hue());
    run = (sample == candidate) ? run + 1 : 1;
    candidate = sample;

    if (run == colorsort_confirm_ticks) {          // == not >=, so a long stretch confirms ONCE
      switch (sample) { ...set saw_*... }
      if (r.lead == PieceColor::None) r.lead = sample;
      r.trail = sample;
    }
    if (pieceAtFlip()) { r.cut_short = true; break; }
    wait(colorsort_tick_msec, msec);
    r.dur_ms += colorsort_tick_msec;
  }
  r.type = pinTypeFor(saw_red, saw_yellow, saw_blue);
  ...
}
```

Two details that are easy to miss:

- **`run == colorsort_confirm_ticks`, compared with `==` rather than `>=`**, so a long stretch of
  one colour confirms **once** instead of every tick.
- **The read ends early when the pin reaches `post_flip_sensor`.** Past that point there is no
  runway left to stage a flip, so continuing to read would only delay the decision until it could
  not be acted on.

**Why each band must be *confirmed* rather than believed on one sample:**

> The first reading of a crossing is still averaging in the empty intake behind the pin, and a
> single sample taken at the join between the two ends lands close to a coin flip — which is
> exactly what the trace's **MULTI-BAND** lines showed.

`colorsort_lead_settle_msec = 30` **must be at least `colorsort_integration_msec = 25`** or the
read counts smeared entry samples.

### 20.4 Pin type from the SET of bands — a self-validating design

```cpp
static PinType pinTypeFor(bool saw_red, bool saw_yellow, bool saw_blue) {
  if (saw_red && saw_blue && !saw_yellow)    return PinType::RedBlue;
  if (saw_yellow && saw_blue && !saw_red)    return PinType::YellowBlue;
  if (saw_yellow && saw_red && !saw_blue)    return PinType::YellowRed;
  if (saw_yellow && !saw_red && !saw_blue)   return PinType::YellowYellow;
  return PinType::Unknown;
}
```

**Taking the type from the SET rather than from an ordered pair is deliberate.** It does not care
which end arrived first, and — the important part — **it is self-validating**:

| Confirmed set | Interpretation |
| --- | --- |
| {R,B}, {Y,B}, {Y,R} | a real two-tone pin |
| {Y} | yellow/yellow — the only legitimate one-tone pin |
| **{R} or {B} only** | **Impossible.** No pin is one-tone red or one-tone blue, so the far end never got confirmed. Usually the pin crossed faster than the read window; lower `colorsort_read_power_pct`. |
| **{R,Y,B}** | All three bands in one crossing. The sensor sat over the join long enough to confirm a **phantom middle band**; raise `colorsort_confirm_ticks`. |
| **{}** | Nothing confirmed at all. |

Everything that is not one of the four real sets comes back `Unknown`, and **the sorter passes
those through untouched**:

> a partial reading is worse than no reading, because acting on one **turns correctly-oriented pins
> around**.

### 20.5 The decision — four ways to pass, one to flip

```cpp
PieceColor want = desiredLead(expected_color, pin.type);
const char* pass_reason = 0;

if (pin.type == PinType::Unknown) {
  pass_reason = "pin type unreadable";
} else if (want == PieceColor::None) {
  pass_reason = "policy leaves this type alone";
} else if (!pinHasEnd(pin.type, want)) {
  pass_reason = "policy wants an end this pin does not have   <-- POLICY IMPOSSIBLE";
} else if (want == pin.lead) {
  pass_reason = "already the right way round";
}
```

> Every pass path is identical below the log line, so **the reason is in the message rather than in
> the control flow.**

`POLICY IMPOSSIBLE` is a **configuration** error, not a tuning one: *"fix the table rather than the
tuning."*

`desiredLead` is a linear scan of four rows, run once per pin, and **deliberately not cached**:

> the brain's sort-policy screen writes straight into `colorsort_policy[]`, and re-reading here is
> what makes those edits take effect on the next pin with no reboot. Same reasoning as cascade
> rebuilding its PID from the globals per move.

### 20.6 The flip sequence

```cpp
power = colorsort_slow_power_pct;                       // 70 %
while (current_time < colorsort_time_limit_msec) {      // 2000 ms
  if (current_time >= colorsort_slow_to_slower_msec) power = colorsort_slower_power_pct;  // 50 % after 100 ms
  if (pieceAtFlip()) { arrived = true; break; }
  wait(colorsort_tick_msec, msec);
}

if (arrived) {
  power = colorsort_reverse_power_pct;   wait(colorsort_reverse_msec, msec);      // -75 % for 125 ms: SEAT
  power = 0;                             wait(colorsort_wait_to_flip_msec, msec); //  0 % for 300 ms
  bool moved = setSwap(!swap_state);                                              // TOGGLE the piston
  wait(colorsort_swap_settle_msec, msec);                                         // 300 ms
  power = colorsort_postflip_fwd_power_pct; wait(colorsort_postflip_fwd_msec, msec);  //  10 % for  50 ms
  power = colorsort_postflip_rev_power_pct; wait(colorsort_postflip_rev_msec, msec);  // -100 % for 250 ms
  ignore_until = Brain.timer(msec) + colorsort_ignore_window_msec;                // 600 ms
} else {
  CSLOG("TIMEOUT after %dms ... piece passes unflipped");
}
power = colorsort_default_power_pct;                    // 100 %
while (isNear()) wait(colorsort_tick_msec, msec);       // don't re-arm until the piece clears
```

Total sequence time when it fires: roughly 125 + 300 + 300 + 50 + 250 ≈ **1.0 s**, which is why
not flipping pins that cannot benefit matters.

**The piston TOGGLES, and this was a real bug:**

```cpp
static bool setSwap(bool value) {
  bool changed = (value != swap_state);
  swap_state = value;
  pin_swap.set(value);
  return changed;
}
```

> **Either stroke of the solenoid performs a swap**, so the flip **toggles** it rather than always
> driving it to `false`. Always driving `false` meant that a second flip arriving inside the
> watchdog's idle window commanded a state the piston was **already in**: no stroke, no swap, and
> the piece came out the way it went in. **The trace caught exactly that, twice.**

From the field that is indistinguishable from the sorter never having fired; in the trace it is a
`NO CHANGE` on the piston line.

**The re-detection window is a DEADLINE, not a flag:**

```cpp
if (Brain.timer(msec) < ignore_until) { /* pass, this is the piece we just flipped */ }
```

> It used to be a bare `bool` set after every flip and cleared only by the next detection — but a
> flipped piece **does not reliably come back past the sensor at all**, so the flag would sit armed
> indefinitely and **wave through whatever arrived next, seconds later and completely unrelated.**
> A deadline expires on its own.

**The read speed and the approach speed are different, and the read speed is lower:**

```cpp
double colorsort_read_power_pct = 50;    // while reading a crossing
double colorsort_slow_power_pct = 70;    // approaching the swapper after the decision
```

> Lower than `colorsort_slow_power_pct` because the read now stays on the pin for **BOTH** ends
> instead of exiting as soon as the leading end is confirmed. The pin covers more ground during the
> read, and it has to still have runway left to reach `post_flip_sensor` afterwards. **If the trace
> shows pins arriving at the flip point before the read finishes (`cut=1`), lower this.**

The sorter slows down **before** deciding, not after:

> Pins that turn out to need nothing pay this brief crawl and then resume — **that is the price of
> identifying the pin properly rather than guessing from a single tick.**

### 20.7 The four threads

```cpp
void start() {
  static thread sorter   = thread(sortTask);        // 10 ms  -- identify and flip
  static thread timer    = thread(timerTask);       // 10 ms  -- ticks the sort clock
  static thread watchdog = thread(watchdogTask);    // 10 ms  -- retracts the swap piston when idle
  static thread monitor  = thread(monitorTask);     //  5 ms  -- read-only console trace
}
```

**`colorsort_tick_msec` is ONE constant for all three of the 10 ms loops, deliberately:**

> `timerTask` advances the sort clock by this much per tick and `watchdogTask` advances its idle
> counter the same way, so a loop that **waited** a different amount than it **counted** would make
> `colorsort_time_limit_msec` silently mean something other than milliseconds. They were three
> separate literals that all happened to be 10.

**`monitorTask` samples faster than the sensor integrates on purpose:**

> its sample count is a measure of **how long the piece was in view**, not of how many independent
> readings were taken.

It is deliberately **independent of `sortTask`**, which stops looking at the sensor for the whole
flip sequence — so the monitor still reports pieces the sorter was too busy to notice.

**`watchdogTask`** retracts the piston once `post_flip_sensor` has seen nothing for
`colorsort_time_limit_msec`, restarting its timer on any detection, so the piston stays extended as
long as pieces keep passing.

### 20.8 The console trace — a diagnostic contract

Logging is `colorsort_log`, on by default while the sorter is being debugged (**turn it off for
competition**). Every line carries the brain timer in ms, which is what lets a `monitorTask` line
("what the sensor saw") be lined up against the `sortTask` lines ("what the sorter did about it")
for the same piece.

```cpp
#define CSLOG(fmt, ...)                                                        \
  do {                                                                         \
    if (colorsort_log)                                                          \
      printf("[cs %7d] " fmt "\n", (int)Brain.timer(msec), ##__VA_ARGS__);     \
  } while (0)
```

**Everything printed is an INTEGER on purpose:**

> Floating point in `printf` needs the `-u_printf_float` link flag, which this project only gets
> when the VEXcode app passes `PRINTF_FLOAT`; **without it a `%f` silently prints nothing and the
> trace would be useless exactly when it is needed.** Hue in degrees and distance in mm have no use
> for decimals anyway.

**The failure-mode table** — this is the single most useful diagnostic artefact in the project,
because it separates failures that look identical from across the field:

| Trace line | Means |
| --- | --- |
| **no line at all** | the optical never tripped — a **proximity** problem, not a hue one |
| `n=` low, `dur=` short | the piece crossed in less time than the sensor needs; `dur=` at or under `colorsort_integration_msec` means the hue is one smeared reading of whatever was in that window |
| `bands=RY`, `YB`, `RB` | **normal** — exactly what a two-tone pin should look like |
| `bands=RYB` → `MULTI-BAND` | all three in one crossing; one is a phantom read across the join. Raise `colorsort_confirm_ticks` |
| `bands=R` or `bands=B` | only one band and not yellow — the far end was missed entirely. Usually the crossing was too short |
| `type=Unknown` + `CUT SHORT` | the pin hit the flip point before both ends were read — lower `colorsort_read_power_pct` |
| `POLICY IMPOSSIBLE` | a cell names an end that pin does not have — **fix the table, not the tuning** |
| `piston -> … NO CHANGE` | the sorter ran the whole sequence but the solenoid never stroked |
| `raw=` disagrees with the sorter's type | `raw=` is inferred from *unconfirmed* samples; where the two disagree, `colorsort_confirm_ticks` is the difference |
| hue span near 360 (e.g. 3..357) | hue wrapped through zero; `classifyHue()` has no wrap handling, so the high samples land in Blue |

### 20.9 Cooperation with the intake

The sorter **does not own the intake motor**. It publishes a power:

```cpp
double intakePower() { return power; }
```

which `intake::manualControl()` applies while an intake button is held. That is how the sorter
slows, stops, and reverses the roller mid-flip **without fighting the driver for the motor**.

**One consequence noted in `readPin`:**

> A pin left parked at `post_flip_sensor` by `intake::loadUntilPiece()` will cut every read short
> at the first tick, so the pin behind it comes back `Unknown` and passes through unsorted. **That
> is the safe failure** — the alternative is staging a flip against a pin that is not the one we
> just read — and the trace calls it out as `CUT SHORT`.

### 20.10 History note

There used to be **two** optical sensors, mounted either side of the intake and hue-averaged so a
piece sitting off-centre on one of them still classified. The second was removed in hardware, so
`pin_color` reads alone now — which is why the hue band edges are flagged as worth re-checking:

> an off-center piece no longer has a second reading pulling it back toward the middle of its band.

---

## 21 · Intake, claw, and driver chassis control

### 21.1 Intake

**Files:** `custom/include/subsystems/intake.h` (88), `custom/src/subsystems/intake.cpp` (169)

It owns `intake_motor` and **does not decide its own speed**:

```cpp
void manualControl() {
  while (true) {
    bool alliance_button = controller_1.ButtonR1.pressing();
    bool neutral_button  = controller_1.ButtonY.pressing();
    bool reverse_button  = controller_1.ButtonDown.pressing();

    if (reverse_button) {
      intake_motor.spin(reverse, intake_reverse_power_pct, pct);    // 100 %, NO sorter
      running = true;
    } else if (alliance_button || neutral_button) {
      if (alliance_button) colorsort::useAllianceColor();
      else                 colorsort::setExpected(PieceColor::Yellow);
      intake_motor.spin(fwd, colorsort::intakePower(), pct);        // the SORTER owns the speed
      running = true;
    } else {
      intake_motor.stop();
      running = false;
    }
    wait(10, msec);
  }
}
```

**R1 and Y differ only in which column of the sort policy is used** — both run the roller the same
way. R1 is always "our colour" whichever alliance you picked, so it stays correct without the
driver thinking about it. R1 wins if both are held, *"because 'our alliance color' is the safer
default — keeping a neutral pin we did not mean to keep costs less than flipping out one of ours."*

**Down beats both and bypasses the sorter entirely:**

> That is deliberate: it is the unjam button, **so the sorter's idea of what the roller should be
> doing is exactly what it is overriding.** Deferring to `intakePower()` here would let it fight the
> command mid-flip.

**`loadUntilPiece()` — non-blocking auto-load for autons:**

```cpp
static void loadTask() {
  while (true) {
    if (!load_armed) { wait(intake_load_tick_msec, msec); continue; }
    load_active = true;  load_saw_piece = false;
    double elapsed = 0;  int confirm = 0;

    while (load_armed) {
      if (running) break;                                  // the DRIVER owns the motor
      if (load_timeout_ms > 0 && elapsed >= load_timeout_ms) break;
      intake_motor.spin(fwd, load_power, pct);
      if (colorsort::pieceAtFlip()) {
        if (++confirm >= intake_load_confirm_ticks) { load_saw_piece = true; break; }   // 2
      } else confirm = 0;
      wait(intake_load_tick_msec, msec);
      elapsed += intake_load_tick_msec;
    }
    if (!running) intake_motor.stop();                     // leave it alone if the driver is on it
    load_armed = false;  load_active = false;
  }
}
```

The calling pattern:

```cpp
intake::loadUntilPiece();          // starts feeding
moveToPoint(46, 21, -1, 1500);     // robot drives WHILE it loads
intake::waitForLoad();             // only if the next move needs the piece in
```

> **NON-BLOCKING**: it hands the job to a worker thread and returns immediately … **a blocking
> version would idle the robot** for however long the piece takes to arrive.

Design points:

- **One persistent worker, not a thread per call** — *"arming a fresh thread per call would burn a
  V5 task slot every time an auton loaded a piece."*
- **`loadUntilPiece()` retires the running attempt first** and waits for `load_active` to clear, so
  the worker starts with a fresh clock instead of inheriting the previous one's elapsed time.
- **The driver's buttons win.** Without the `if (running) break`, a load left armed into driver
  control would re-command the roller every tick against `manualControl()` — *"the same strobe the
  cascade macros used to cause."*
- **Stopping on timeout is deliberate** — *"a stalled roller with a jammed piece is worse than an
  empty intake."* Ask `sawPiece()` which of the two happened.
- **`intake_load_confirm_ticks = 2`** because *"one reading is enough to stop the roller early on a
  glitch, and stopping early leaves the piece short of where the next piece needs it to be."*

`pieceAtFlip()` is defined **once**, in `colorsort`, and both the sorter and the loader read it
through there **so they cannot disagree about where "in the intake" is.**

### 21.2 Claw

**Files:** `custom/include/subsystems/claw.h` (68), `custom/src/subsystems/claw.cpp` (92)

Two pistons, two threads, one shared state variable each:

```cpp
static bool claw_open = false;      // claw_piston:   true = open,  false = closed
static bool claw_raised = false;    // claw_position: true = up,    false = down
```

**Two ways in.** The driver gets a toggle per piston; autons get `open()`/`close()` and
`up()`/`down()`, which say *where the claw should end up* rather than which way to flip it. **Both
share the same state, so they cannot disagree** — calling one mid-match leaves the next button
press moving the claw the way the driver expects.

**A polarity bug worth recording:**

```cpp
// NOTE ON POLARITY: these must agree with positionControl() below, which writes
// claw_position.set(claw_raised) every tick. They used to be INVERTED relative to
// it -- up() drove the piston false while the button thread drove it true for the
// same state -- so a claw::up() call in an auton was silently undone the moment
// the driver thread ran, and pre-auton's claw::down() left the piston in the
// opposite state to the one claw_raised recorded.
void up()   { claw_raised = true;  claw_position.set(true);  }
void down() { claw_raised = false; claw_position.set(false); }
```

**Both watch loops fire on RELEASE:**

```cpp
static void waitForRelease(const controller::button& button) {
  while (button.pressing()) wait(button_poll_msec, msec);
}
```

> or a held button would flip its piston back and forth every 10 ms.

**And they are separate threads** because each *blocks* while its button is held, so one combined
loop would mean holding R2 froze B.

**History:** `claw_position` used to be the intake hood, and it used to latch itself down
automatically whenever the driver intaked with the lift low, releasing when the lift rose past a
threshold. That was replaced with an explicit button:

> a mechanism that moves on its own mid-match is hard to reason about from the driver's seat, and
> the latch depended on `cascade::isIntaking()`, which no longer exists now that the intake is its
> own subsystem.

### 21.3 Driver chassis control

**Files:** `custom/include/subsystems/chassis.h` (42), `custom/src/subsystems/chassis.cpp` (67)

**Split arcade — what is wired up:**

```cpp
void arcadeTick() {
  double forward = controller_1.Axis3.value() * driver_stick_to_volts;
  double turn    = controller_1.Axis1.value() * driver_stick_to_volts;
  driveChassis(forward + turn, forward - turn);
}
```

Stick values are $[-100, 100]$ and motors take $[-12, 12]$ V, so
`driver_stick_to_volts = 0.12` is exactly the conversion. It is called from `runDriver()`'s
own loop rather than a thread.

**Curvature-normalized — the alternative, not currently wired up:**

```cpp
void controlNormalized() {
  while (true) {
    double forward = deadband(controller_1.Axis3.value(), driver_stick_deadband);
    double turn    = deadband(controller_1.Axis1.value(), driver_stick_deadband);

    double normal = fabs(turn) + fabs(forward);
    double forward_result = 0, turn_result = 0;
    if (normal != 0) {
      forward_result = forward / normal, turn_result = turn / normal;
      if (fabs(turn) > fabs(forward)) { forward_result *= fabs(turn);    turn_result *= fabs(turn); }
      else                            { forward_result *= fabs(forward); turn_result *= fabs(forward); }
    }
    left_chassis.spin(fwd,  (forward_result + turn_result) * driver_stick_to_volts, volt);
    right_chassis.spin(fwd, (forward_result - turn_result) * driver_stick_to_volts, volt);
    wait(10, msec);
  }
}
```

$$
\text{scale} = \frac{\max(|f|, |t|)}{|f| + |t|}
\qquad\Longrightarrow\qquad
|f'| + |t'| = \max(|f|,|t|)
$$

> Scale both channels by their sum, then re-scale by whichever input is larger. The result keeps
> the **ratio** between forward and turn while capping the **total** at the dominant stick's
> magnitude, **so neither side of the drive saturates and steals authority from the other.**

To switch, replace the `arcadeTick()` loop in `driver.cpp` with
`thread drive = thread(chassis::controlNormalized);`.

**Deadband** stops a stick that does not quite re-centre from creeping the robot:

```cpp
float deadband(float input, float width) {
  if (fabs(input) < width) return 0;
  return input;
}
```

`driver_stick_deadband = 10` counts. Note `arcadeTick()` does **not** apply it — only
`controlNormalized()` does.
---

## 22 · The selector (the touchscreen UI)

**Files:** `custom/include/selector.h` (54), `custom/src/selector.cpp` (906)

The brain touchscreen. The V5 brain screen is **480 × 240 px**. One thread owns the whole
screen and redraws it ~25× a second into the back buffer; `Brain.Screen.render()` flips it
whole, which is what keeps a full-screen redraw from flickering. A 34 px tab bar across the
top picks one of four pages, and an alliance pill at its right edge flips sides at any time:

| Tab | Contents |
| --- | --- |
| **AUTON** | 2 × 5 routine grid on the left; a **field minimap that draws the selected routine's path** on the right (start = green dot, end = white ring); the **SORT** button opens the color-sort policy editor. Until an alliance is tapped this page is the big RED / BLUE chooser instead. |
| **DEVICES** | every motor with port + live temperature bar (amber at 45 °C, red at 55 °C where V5 motors throttle), every sensor with port, plugged-in status and a live reading |
| **SYSTEM** | brain battery (%, V, A, °C), controller battery + link, uptime, VEXos version, SD card, field-control state |
| **DEBUG** | the live telemetry that used to require `debug = true`: pose + MCL, the cascade's height and sensor state, and the color sorter's view — now one tap away, including mid-match |

The minimap previews are hand-digested waypoint lists (`previews[]` in selector.cpp) in field
inches — sketches, not simulations. **When a routine changes shape, update its list there.**

The grid still holds exactly 10 cells and the routine table fills all 10, which is still why the
SORT editor is a button rather than a grid cell, and why the debug-only tuning routines are
dispatched by a `switch` in `autons::run()` instead of being added to the table (§25.2).

Every tap fires on **release**, using the last touched point, so resting a finger on the screen
does not repeat-fire and a drag off a button acts where the finger ended up.

### 22.1 Nothing here blocks

```cpp
void start() {
  static thread ui_thread = thread(uiTask);
}
```

> `start()` spawns a thread and returns, so pre-auton finishes and **autonomous is never left
> waiting on a tap that may not come.**

### 22.2 Defaults — forgetting to select runs a real auton

```cpp
Routine  routine()  { return routine_selected  ? selected_routine  : default_routine; }
Alliance alliance() { return alliance_selected ? selected_alliance : default_alliance; }
bool wasSelected()  { return routine_selected; }
```

> Both selections start unset, and the getters fall through to the configured defaults, which is
> what makes "nobody touched the screen" safe. **Forgetting to select runs a real auton, not
> nothing.**

The routine screen prints `" (default)"` next to the name when nothing has been tapped, "so a
glance tells you both what will run and whether anyone actually chose it."

Current defaults:

```cpp
Routine  default_routine  = Routine::AWP;
Alliance default_alliance = Alliance::Blue;
bool debug = false;
```

> `debug` in `config/tuning.cpp` no longer touches the screen — the UI always runs and its
> DEBUG tab is the old telemetry screen. The flag still gates the console logs and the
> debug-only routines. **Set it to `false` before a competition.**

### 22.3 Touch handling

The UI thread tracks the touch while it is down and fires on **release**, using the last
touched point — so resting a finger on the screen does not repeat-fire, and a drag off a
button acts where the finger ended up. The UI stays interactive forever: the operator can
keep changing their mind until the match starts. Picking an alliance (the chooser or the
tab-bar pill) does:

```cpp
colorsort::setAlliance(a);
edit_mode = colorsort::expected();   // open the sort editor on the column that actually applies
```

### 22.4 The sort-policy editor

Tapping a row **cycles that pin's setting**; tapping the header cycles which **column** is being
edited.

```cpp
static PieceColor nextValueFor(PinType type, PieceColor current) {
  static const PieceColor order[] = {PieceColor::None, PieceColor::Red,
                                     PieceColor::Yellow, PieceColor::Blue};
  const int n = 4;
  int at = 0;
  for (int i = 0; i < n; i++) if (order[i] == current) { at = i; break; }
  for (int step = 1; step <= n; step++) {
    PieceColor candidate = order[(at + step) % n];
    if (candidate == PieceColor::None || colorsort::pinHasEnd(type, candidate)) return candidate;
  }
  return PieceColor::None;
}
```

**Only ends this pin actually has are offered.** Yellow-Yellow therefore cycles between `None` and
`Yellow` and every other type has three states.

> Deriving the choices from `colorsort::pinHasEnd()` rather than listing them here means **the
> screen and the sorter cannot end up disagreeing about what a pin is made of** — the screen
> cannot produce a cell the sorter would have to reject as `POLICY IMPOSSIBLE`.

The loop is bounded by `n` "so a cell holding something this pin cannot be still lands somewhere
sane."

Reading and writing go through one pair of accessors so the drawing and the tapping cannot
disagree about which column is being edited:

```cpp
static PieceColor policyCell(int row) {
  switch (edit_mode) {
    case PieceColor::Red:  return colorsort_policy[row].red_alliance;
    case PieceColor::Blue: return colorsort_policy[row].blue_alliance;
    default:               return colorsort_policy[row].neutral;
  }
}
static void setPolicyCell(int row, PieceColor value) { /* mirror */ }
```

**The value chip is filled in the colour it commands**, so the whole column reads at a glance;
`--` (no flip) stays unfilled, and yellow text is drawn in black for contrast.

**Two scoping notes:**

- The mode chip **deliberately does not touch `colorsort::setExpected()`**: this screen changes the
  *table*, never what the robot is currently keeping.
- **Nothing here is persisted.** *"config/tuning.cpp is the durable copy, so anything worth keeping
  has to be typed back in there."* Nothing in this project writes to the SD card.

Because `colorsort::desiredLead()` re-reads the table per pin, **a change takes effect on the very
next pin with no reboot.**

### 22.5 Layout, palette, and rendering

```cpp
static const int TAB_H = 34;                  // tab bar; every page owns y = 34..240
static const int TAB_W = 88;                  // 4 tabs end at x = 352
static const int CHIP_X = 398;                // the alliance pill, top right
static const int CELL_W = 149;                // 2 × 5 routine grid ends at x = 298
static const int MAP_X = 306, MAP_Y = 40, MAP_SIZE = 160;   // the minimap
```

Every colour on the screen comes from one palette block at the top of the file — the four tabs
read as one UI because nothing picks its own colours:

| Token | Value | Used for |
| --- | --- | --- |
| `BG` | `0x0E1116` | page background |
| `SURFACE` / `SURFACE2` | `0x1A2029` / `0x242D38` | cards / raised chips |
| `OUTLINE` | `0x3A4552` | hairlines |
| `TEXT` / `MUTED` | `0xE9EEF3` / `0x8C97A3` | values / labels |
| `ACCENT` | `0x38BDF8` | the active tab underline, selection, route lines |
| `OK_GREEN` / `WARN` / `DANGER` | `0x2BC46B` / `0xF5A623` / `0xEF4444` | status colours |
| `RED_TEAM` / `BLUE_TEAM` / `YELLOW_PC` | `0xE0303C` / `0x2E6BE6` / `0xE8C020` | alliances + the game-piece yellow |

Type: the proportional fonts (`prop20/30/40`) for tabs, buttons and headline numbers, centred
with `getStringWidth()`; the small monos (`mono15`, `mono12`) for data rows. The V5 has no
rounded-rectangle primitive, so pill-shaped chips are two circles and a rectangle (`fillPill`).

The draw loop is the part that matters:

```cpp
Brain.Screen.clearScreen(BG);
drawTabBar();
/* ...the active page... */
Brain.Screen.render();          // flips the back buffer, whole
wait(40, msec);
```

The first `render()` call switches the screen into double-buffered mode, so the full clear+redraw
every 40 ms lands on screen as one atomic flip — this is why the UI can redraw everything every
frame without the flicker the old screens avoided by only redrawing on change.

### 22.6 The minimap and route previews

The map is a 160 px square for the 144 in field, so the transform is just:

```cpp
static int mapX(double fx) { return MAP_X + (int)((fx + 72.0) * MAP_SIZE / 144.0); }
static int mapY(double fy) { return MAP_Y + (int)((72.0 - fy) * MAP_SIZE / 144.0); }
```

(+Y up on the field, down on the screen — hence the flip.) Under the route it draws the 6 × 6
tile grid; the route itself is a 2 px `ACCENT` polyline, **green filled dot = start, white ring =
end**.

The routes are `previews[]`: per-routine arrays of `RoutePt {int8_t x, y}` waypoints,
**worked out by stepping each routine's motion calls through ideal kinematics** — straight moves
end on their targets, swings pivot on the held wheel, wall resets change nothing, and a move into
a wall stops where the robot's front (4.25 in) or back (10.25 in) meets it. They are sketches that
say "this is the top-side auton and it ends in the far corner", not a record of a real run. The
wall-hit jogs are deliberately kept in them, because the toggle-mech hits are part of what the
routine does (§25.5). Two consequences:

- **When a routine changes shape, its preview list must be updated by hand** — nothing checks.
- A routine with no entry (or an empty one) draws as **"no drive path"** — correct for
  `TuneCascade`, a bug for a new driving routine someone forgot to add (§25.1).

`TrackingTest` has a single point (it sits still), and the two drive tuners are two-point lines.

### 22.7 Where the DEVICES and SYSTEM tabs get their data

**DEVICES** is driven by two tables at the top of the file, `motor_rows[]` and `sensor_rows[]`,
which **duplicate the port map in `config/devices.cpp`** — the file says it plainly: *"If a port
there changes, change it here too — the tables below are what the screen prints."* The sensor
rows are all different device classes, so each row carries two captureless lambdas (`ok`,
`value`) instead of a device pointer.

Presence is `installed()` per device; a missing motor prints **UNPLUGGED**, a missing sensor gets
a red dot and `--`. Motor temperature colours at the V5's own thresholds — amber from 45 °C,
red from **55 °C, where the firmware starts throttling the motor** — so red on this screen means
power is already being lost, not merely "warm". The bar is scaled to 70 °C.

**SYSTEM** reads `Brain.Battery` (capacity/voltage/current/temperature) and `Brain.SDcard`, and
for the rest drops below the C++ wrappers to the C SDK, because VEXcode has no C++ API for them:

| Call | Gives |
| --- | --- |
| `vexControllerGet(kControllerMaster, BatteryCapacity)` | controller battery % |
| `vexControllerConnectionStatusGet(kControllerMaster)` | offline / tethered / VEXnet |
| `vexCompetitionStatus()` | the `V5_COMP_BIT_*` field-control bits (not connected / DISABLED / AUTONOMOUS / DRIVER) |
| `vexSystemVersion()` | VEXos version, one byte per component |

Battery percentages colour at their own thresholds: red below 25 %, amber below 50 %. The bottom
strip repeats the armed auton and side (with `" (default)"` when nothing was tapped) so the SYSTEM
tab alone answers "what will this robot do if the match starts now".

---

## 23 · Telemetry and scoring

**Files:** `custom/include/telemetry.h` (154), `custom/src/telemetry.cpp` (474)

> None of this affects how the robot behaves. **It is safe to comment any of it out** — with one
> exception: `MoveStats` (§23.4), which the PID auto-tuner reads.

### 23.1 The live debug readout — now the DEBUG tab

The live screen no longer lives in this file: it is `drawDebugTab()` in `selector.cpp` (§22),
one tap away at any time — including during a match — instead of requiring `debug = true` and a
re-download. The fields survived the move intact, as three cards:

| POSE | CASCADE | COLOR SORT |
| --- | --- | --- |
| `X`, `Y`, `Th` — the odom pose | `Lift` — height, or `-- (up)` out of range | `Keep` — which colour the sorter keeps |
| `MCL X/Y` — the estimate | `Tgt` — target, or `TIMED`; `Out` — volts | `Sees` + `Hue` — detected colour, live hue |
| `n/b` — $N_{\text{eff}}$, beams used | `Sens` — `SEES` / `-` | `Pin` — last identified pin |
| | `Lidr` — raw sensor (−1 = out of range) | `Lead` — initial of the leading end |
| | | `Pwr` — published intake power |
| | `Btm` — `BOTTOM` / `-` | |

The MCL rows appear **only while MCL is enabled** (§14.14), in the same card as the `X`/`Y` the
estimate is meant to be compared against. The diagnostic procedure is unchanged:

> - With the lift on the floor `Lift` should read **~0** and `Btm` should show `BOTTOM`.
> - **`Sens` goes `-` a few inches up, and that is correct** — the beam only reaches the bottom of
>   the travel (§19.2). What matters is that it comes back to `SEES` on every descent, because
>   `atBottom()` is the only thing that ends a timed one early.
> - `Pin` **holds its value between pins on purpose.** Holding a stale value while pins are visibly
>   crossing means the reads are coming back `Unknown` — go to the console trace and look for
>   `CUT SHORT` or `MULTI-BAND`.
> - In **shadow mode** (`mcl_gain = 0`) the MCL rows should track the truth while `X`/`Y` drift
>   away from them. `n` near `mcl_particles` is a healthy cloud, `n` near 1 a collapsed one; `b`
>   dropping to 0 means every beam was gated, which mid-field is normal (§14.8).

### 23.2 The full cascade sensor log

```cpp
printf("t,lift,tgt,out,lidar_in,raw_mm,det,valid,size,src,rev,off,inrev,btm,drops,rej,amps,floor,lim,rsl,swr\n");
```

21 columns at 20 Hz, `debug` only. **For diagnosing the SENSORS, not the gains.** The three columns
that answer most questions:

| Column | Meaning |
| --- | --- |
| `det` / `valid` | the sensor's own view — `det` is `isObjectDetected()`, `valid` adds the ~9999 mm filter. **If these go 0 mid-travel, the beam is losing its target.** |
| `src` | what the control path did about it. **`ENC` while `det=1` means the reading was thrown out for being outside the trusted band — a completely different problem from the beam dropping.** |
| `size` | raw signal strength. **Falling as the lift rises is the beam sliding off its target rather than the target moving.** |

And the three that describe a landing: `lim` (debounced switch), `rsl` (re-seating), `floor`
(encoder position the switch last closed at). **A descent should end `lim=1 rsl=0`, with at most a
short burst of `rsl=1` just before.**

`swr` is the **switch read RAW**, every sample, and exists for a specific reason:

> `lim` is only refreshed inside `driveLift()`, i.e. while something is actually commanding the
> motors — so with the lift parked, `lim` shows whatever it last saw during a move, not what the
> switch is doing now. **Push the lever by hand and watch `swr`: that is the honest wiring test,
> and it works with the robot sitting still.**

Both this and `startMotionRun` begin with a blank line, because "the terminal usually has boot
chatter in it, and this makes the start of a capture unambiguous when it gets pasted somewhere."

### 23.3 The drive motion log

Gated on `motion_log`, called by the motion primitives (not by auton code).

**The run banner** records what the capture was produced *by*:

```cpp
void startMotionRun(const char* name) {
  ...
  printf("# RUN: %s\n", name);
  printf("# battery=%d%% (%.2fV) alliance=%s\n", ...);
  printf("# dist kp=%.3f ki=%.3f kd=%.3f | head ... | turn ...\n", ...);
  printf("# chase_power=%.2f min_output=%.1f wheel_in_per_rev=%.4f\n", ...);
}
```

> **Battery goes in the header because it is the usual explanation for two runs of the same auton
> landing in different places.** At a fixed `max_output` a tired battery is simply a slower robot.

Move numbering restarts per run, so two runs line up side by side.

**Marks** bracket phases the log cannot otherwise see (swings, claw work):

```cpp
void motionMark(const char* label) {
  printf("# >> %s @ (%.2f,%.2f,%.1f)\n", label, x_pos, y_pos, getInertialHeading());
}
```

> The pose here is what the **NEXT** move starts from. **A move that lands perfectly out of a mark
> that was already wrong is not the move's fault — this is how that shows up.**

**The per-tick CSV** — 12 columns at 20 Hz:

```
t,err,out,herr,hout,L,R,x,y,h,vel,w
```

| Column | Meaning |
| --- | --- |
| `t` | ms since the move started |
| `err` | the main PID's error — inches for drives, degrees for turns. For `moveToPoint`/`boomerang` this is distance to target (**boomerang measures to its carrot, so it does not go to zero the way the others do**) |
| `out` | what that PID asked for, in volts, **BEFORE** clamping and slew |
| `herr` | heading error in degrees |
| `hout` | the heading correction in volts |
| `L`,`R` | what was actually commanded, after everything |
| `x`,`y`,`h` | the odom pose |
| `vel` | speed in in/s, from the pose |
| `w` | turn rate in °/s |

**The two comparisons worth making**, spelled out in the source:

> `out` against `L,R` shows how much of what the PID wanted was thrown away by the clamp — **if
> they disagree for most of the move, `max_output` is what is controlling the robot, not the
> gains**; and `err` against `vel` at the end shows whether it arrived or stalled — **`err` flat
> and nonzero with `vel` at 0 and a couple of volts on `L,R` is a stall, not an arrival.**

It is throttled to one line in five:

> Printing on every tick costs enough loop time to move the derivative term, **which would make the
> log change the thing it is measuring.**

**The summary line splits the miss into two numbers with different causes:**

```cpp
double travel = degToRad(h + (motion_dir > 0 ? 0 : 180));
double dx = x_pos - motion_tx, dy = y_pos - motion_ty;
double along = dx * sin(travel) + dy * cos(travel);
double lat   = dx * cos(travel) - dy * sin(travel);
printf(" miss=%.2f along=%+.2f lat=%+.2f dh=%+.1f", hypot(dx, dy), along, lat, h - motion_ta);
```

$$
\text{along} = \mathbf{r}\cdot(\sin\psi,\ \cos\psi), \qquad
\text{lat} = \mathbf{r}\cdot(\cos\psi,\ -\sin\psi)
$$

— projections onto the forward unit vector and its right-hand normal (§3.1), with $\psi$ the
**direction of travel** (heading + 180 when reversing, so "along" always means "in the direction
the robot was going" and a negative number always means it stopped short).

| Number | Points at |
| --- | --- |
| `along` | the **exit condition and the distance PID**. A consistent negative means the move is quitting early or stalling out before it arrives. |
| `lat` | **heading.** The distance PID cannot fix this one — lateral miss comes from the heading gains, the heading target, or odometry. |

> A move that is 2 in short with `lat ~ 0` is a **completely different bug** from one that is on
> the plane but 2 in to the side, and without the split **they look the same on a tape measure.**

**The 150 ms settle:**

```cpp
if (exit) wait(150, msec);
```

> Read the pose **AFTER** the robot has stopped rolling. Sampling the instant the loop breaks
> measures where the robot was when it **gave up**, not where it **parked**, and the difference is
> most of what a miss looks like on the field. **Only for moves that stop:** a chained move is meant
> to still be moving here, and waiting would inject a pause into the sequence.

This is why the tuning file warns: **turn `motion_log` off at a competition** — it costs 150 ms of
auton time per settling move, plus the printing itself.

**`turnToPoint` has its own capture** (`turnPointBegin/Tick/End`), because a turn that ends up not
facing the point has two different causes the drive columns cannot separate: **the turn** (it
overshot, coasted or timed out, so the heading missed the target it was given) or **the pose** (it
hit its target exactly, but odometry computed that target from a wrong pose). Its CSV runs at
50 Hz, not 20, because a turn is over in well under a second:

```
t,tgt,h,err,rate,P,I,D,out,cmd,Lrpm,Rrpm,x,y,slide,w
```

`tgt` is the live target (it moves with the pose), `rate` is what the arrival gate checks, `P,I,D`
are the PID's terms in volts, `cmd` is what was sent after the clamp, `Lrpm,Rrpm` are what the
motors really did, and `slide` is how far odometry thinks the robot moved during what should be a
turn in place. The header records the starting pose, distance to the point (and how many degrees
an inch of pose error is worth from there), whether the robot was still moving, the lift height,
battery and the turn gains. The summary gives the final aim error split into **the turn's miss**
(exit error + coast after the stop) and **the target's shift** (pose movement during the turn),
the overshoot peak and when it happened (tracked on every tick), when each arrival band was
entered, and the tracker offsets implied by the turn. Two `# >>` lines say which cause it was.
It is not scored: nothing tunes against `turnToPoint`, so `lastMove()` is untouched.

### 23.4 `MoveStats` — the machine-readable channel

This is the one part of telemetry that is not optional. It is accumulated from the **same
`motionBegin/Tick/End` hooks**, but **on every tick and whether or not `motion_log` is on**:

> The log is a thing **you** read; this is a thing a **program** reads, and `tuner/pidtune.cpp` is
> what reads it. … Deliberately built on the existing hooks rather than on new instrumentation
> inside the motion functions: every motion primitive already reports its primary PID error here
> once per control tick, which is exactly and only what scoring a response needs. **Nothing in
> `custom/src/motion/` knows this exists.**
>
> The cost when `motion_log` is off is **one multiply-add per tick.**

```cpp
struct MoveStats {
  double itae;               // integral of time * |error|
  double iae;                // untimed integral of |error|
  double itae_heading;       // the same ITAE for the STEERING channel
  double peak_overshoot;     // furthest PAST the target, in error units
  double settle_msec;        // first time |error| entered and STAYED inside the band; -1 if never
  double final_err;
  double final_err_heading;
  double elapsed_msec;
  int ticks;
  const char* reason;
  bool valid;
};
```

**ITAE — the score:**

$$
\text{ITAE} = \int_0^{T} t\,\lvert e(t)\rvert\,\mathrm{d}t
$$

```cpp
double t = (now_s - stats_start) / 1000.0;
double abs_err = fabs(err);
move_stats.itae += t * abs_err * dt;
move_stats.iae  += abs_err * dt;
move_stats.itae_heading += t * fabs(head_target - getInertialHeading()) * dt;
```

> **Time-weighted on purpose:** error in the first instants is nearly free — the robot cannot
> teleport — while error that lingers is charged more the longer it lasts. That single number
> therefore prefers a response that **gets there quickly AND stays there**, and it **punishes
> oscillation without needing a separate overshoot term or any weighting to argue about.**

**IAE is reported alongside** because the ratio $\text{ITAE}/\text{IAE}$ is roughly *"when, on
average, the error happened"* — a way to see whether a configuration lost **early** (slow start) or
**late** (poor settling).

**`itae_heading` exists because every drive carries two loops** — the distance PID and the heading
PID — and they are tuned against different things. Scoring the steering separately is what lets
`tunePidHeading()` grade a straight drive's steering without the distance loop's error drowning it
out. It is meaningless for `turnToAngle()`, where the heading **is** the primary error.

**Overshoot is measured relative to the direction the move was actually going:**

```cpp
if (stats_err_sign == 0 && fabs(err) > 1e-9) stats_err_sign = (err > 0) ? 1 : -1;
double past = -err * stats_err_sign;      // > 0 once the error has flipped
if (past > move_stats.peak_overshoot) move_stats.peak_overshoot = past;
```

> Which sign counts as "past" depends on which way the move was going, so it is taken from the
> **FIRST tick's error** rather than assumed positive. A `turnToAngle()` to a heading BELOW the
> current one reports a **negative** error that rises to zero; measuring overshoot as "err went
> negative" would then report **the whole approach as overshoot** and record the initial error as
> the peak.

**Settle time is an unbroken stay, not a first touch:**

```cpp
if (fabs(err) <= stats_settle_band) {
  if (!stats_in_band) { stats_in_band = true; stats_settle_since = Brain.timer(msec); }
} else {
  stats_in_band = false;  stats_settle_since = -1;
}
```

> Tracked as "when the current unbroken stay began", **so a config that dips into the band and
> bounces back out does not get credit for the dip.**

At `motionEnd`, `settle_msec` is only reported if the error was still inside the band when the move
ended.

**The record is closed BEFORE the 150 ms settle wait:**

```cpp
void motionEnd(const char* reason, bool exit) {
  if (stats_active) {
    stats_active = false;
    move_stats.elapsed_msec = Brain.timer(msec) - stats_start;
    ...
  }
  if (!motion_log || !motion_active) return;
  ...
  if (exit) wait(150, msec);
  ...
}
```

> that wait belongs to the CSV's final-pose reading, and charging it to the move's elapsed time
> would make every logged move look slower than it was.

`setSettleBand()` is set per trial by the tuner, "because it is the only caller that knows which
[unit] is running."

### 23.5 `watchCascadeMove`

A blocking watcher for the manual lift tuning routine, streaming to both the brain screen and the
console every 50 ms:

```cpp
printf("%s t=%.0f tgt=%.2f ht=%.2f err=%.2f out=%.2f lidar=%.2f%s\n", ...);   // %s = " LOST"
```

> `tgt = -1` means a **timed move**, which has no height target at all. `lidar` is the sensor read
> again right here, `−1` once the lift leaves its range — which, for anything but a move near the
> floor, is most of the trace.

The 10 s ceiling is a safety net "if a move somehow never clears `isPidActive()`", and the 1 s
wait before the FINAL line lets the lift settle on the brake-hold before the final error is read.
---

## 24 · The tuners

**Files:** `tuner/sysid.{h,cpp}` (626), `tuner/sweep.{h,cpp}` (323), `tuner/autotune.{h,cpp}` (552),
`tuner/pidtune.{h,cpp}` (847) — 2,348 lines, or about 16% of the codebase.

Four tuners exist. They share a design philosophy that is worth stating before any of them:

1. **Measure the noise floor first.** Every automated tuner runs the *same* configuration several
   times before searching anything, and refuses to accept an improvement smaller than the spread
   of those runs.
2. **Never leave the robot reconfigured.** Every gain is saved on entry and restored on **every**
   exit path — normal finish, preflight refusal, drift stop, or a Button B abort. What comes out is
   a **paste-ready block**; installing it is a decision a human makes.
3. **Refuse to run when the answer would be meaningless.** Preflight checks are real, and every one
   of them exists because it produced a wasted run at some point.
4. **Say when nothing was found.** "No change recommended" is treated as a legitimate result, not a
   failure — and the message says what to look at instead.

All of them are reachable **only** by setting `debug = true` and `default_routine` in
`config/tuning.cpp`:

> because all of them drive the robot at speed across a large area, and **none of them belong one
> mis-tap away on a competition screen.**

### 24.1 `tuner::characterize()` — drivetrain system identification

**Model:**

$$
V = k_S\operatorname{sgn}(v) + k_V v + k_A a
$$

> `kS` is the voltage that goes nowhere — static friction and the motors' own stiction. `kV` is the
> voltage that buys speed. `kA` is the extra voltage that buys acceleration. **The quasistatic
> ramps hold acceleration near zero so kS and kV separate cleanly; the dynamic steps supply the
> acceleration that makes the kA column something other than noise.**

**Space requirements (the file leads with them in a box):**

> The linear tests need a **CLEAR STRAIGHT LANE about 110 inches long and 30 inches wide**. Start
> with the robot backed against one wall facing the far one. The field is 140.5 in across, so 90 in
> of travel plus the robot plus a 20 in margin fits — **but only from a wall, not from the middle.**
> The angular tests need the robot's footprint plus a foot; run them from field centre.
> **RUN THE WHOLE SEQUENCE WITH A HUMAN ON THE DISABLE SWITCH.** Press controller button B to abort.

#### The online least-squares solver

```cpp
class Regression {
 public:
  void reset();
  void add(double v, double a, double volts);
  bool solve(FeedforwardFit& out) const;
 private:
  double s11, s12, s13, s22, s23, s33;   // normal matrix
  double b1, b2, b3;                     // right-hand side
  double syy, sy;                        // for r-squared
  int n;
};
```

> **Nothing is stored per sample** — six normal-equation sums, three right-hand sides, and two more
> for r-squared. That $O(1)$ memory is the whole reason this fits on a V5 alongside a 16 KB
> trajectory buffer.

With the regressor $\mathbf{x} = [\operatorname{sgn}(v),\ v,\ a]^\top$ and $\boldsymbol{\beta} =
[k_S, k_V, k_A]^\top$, the normal equations are $\left(\sum \mathbf{x}\mathbf{x}^\top\right)
\boldsymbol{\beta} = \sum \mathbf{x}\,V$:

$$
\underbrace{\begin{bmatrix}
\sum \sigma^2 & \sum \sigma v & \sum \sigma a\\
\sum \sigma v & \sum v^2      & \sum v a\\
\sum \sigma a & \sum v a      & \sum a^2
\end{bmatrix}}_{S}
\begin{bmatrix}k_S\\ k_V\\ k_A\end{bmatrix}
=
\begin{bmatrix}\sum \sigma V\\ \sum v V\\ \sum a V\end{bmatrix},
\qquad \sigma = \operatorname{sgn}(v)
$$

```cpp
void Regression::add(double v, double a, double volts) {
  double sig = (v > 0) - (v < 0);
  s11 += sig * sig;   s12 += sig * v;  s13 += sig * a;
  s22 += v * v;       s23 += v * a;    s33 += a * a;
  b1  += sig * volts; b2  += v * volts; b3 += a * volts;
  sy  += volts;       syy += volts * volts;
  n++;
}
```

Note `s11 += sig*sig` is exactly the count of samples with non-zero velocity.

**Solved by Cramer's rule** — *"A matrix library would be three hundred lines to save these
nine."*

```cpp
double det = s11 * (s22*s33 - s23*s23)
           - s12 * (s12*s33 - s23*s13)
           + s13 * (s12*s23 - s22*s13);

double scale = fabs(s11 * s22 * s33);
if (scale < 1e-12 || fabs(det) < 1e-9 * scale) return false;
```

**The singularity test is SCALED to the magnitudes involved**, not an absolute epsilon — the
entries span orders of magnitude, so an absolute threshold means nothing.

> A near-zero determinant almost always means **the dynamic tests produced no acceleration and `a`
> is a column of zeros, which makes kA unidentifiable.**

**`double`, not `float` — and this is the counterpart to `Sample`'s floats:**

> With `a` in in/s² the `s33` contributions are around $10^4$ per sample while `s11` is just the
> count; over a couple of thousand samples **the normal matrix spans about seven orders of
> magnitude**, and the determinant is a difference of large products. **That is comfortable in
> double and destroys the fit in float.**

**Goodness of fit** is computed from the accumulated sums, since the samples are long gone:

$$
\text{SS}_{\text{res}} = \sum V^2 - 2\boldsymbol{\beta}^\top\mathbf{b} + \boldsymbol{\beta}^\top S \boldsymbol{\beta},
\qquad
\text{SS}_{\text{tot}} = \sum V^2 - \frac{\left(\sum V\right)^2}{n},
\qquad
R^2 = 1 - \frac{\text{SS}_{\text{res}}}{\text{SS}_{\text{tot}}}
$$

```cpp
double ss_res = syy - 2.0 * (kS*b1 + kV*b2 + kA*b3)
              + kS*kS*s11 + kV*kV*s22 + kA*kA*s33
              + 2.0 * (kS*kV*s12 + kS*kA*s13 + kV*kA*s23);
if (ss_res < 0) ss_res = 0;   // rounding, when the fit is near perfect
```

#### `selfTest()` — proving the solver before trusting it with a robot

```cpp
void selfTest() {
  Regression r;
  const double KS = 1.0, KV = 0.2, KA = 0.005;
  for (int i = 0; i < 400; i++) {
    double v = -50.0 + i * 0.25;
    double a = ((i % 7) - 3) * 20.0;
    if (fabs(v) < 1.0) continue;
    r.add(v, a, KS * ((v > 0) - (v < 0)) + KV * v + KA * a);
  }
  ...
  bool pass = ok && fabs(f.kS - KS) < 1e-4 && fabs(f.kV - KV) < 1e-6 && fabs(f.kA - KA) < 1e-7;
}
```

> Feeds the `Regression` synthetic data with known coefficients and prints whether it recovers
> them. **Costs nothing, moves nothing, and is the right way to prove the solver before trusting it
> with a robot.** It sweeps both signs of velocity and a spread of accelerations, so all three
> columns are populated and the matrix is well conditioned — **exactly what the real test protocol
> is trying to achieve on the field.**

It is run automatically at the top of `characterize()`.

#### Acceleration by central difference

```cpp
static const int RING = 7;
static bool ringCentral(double& v_mid, double& a_mid) {
  if (ring_n < RING) return false;
  int oldest = ring_head, newest = (ring_head + RING - 1) % RING, mid = (ring_head + RING/2) % RING;
  double dt = t_ring[newest] - t_ring[oldest];
  if (dt < 1e-3) return false;
  v_mid = v_ring[mid];
  a_mid = (v_ring[newest] - v_ring[oldest]) / dt;
  return true;
}
```

$$
a \approx \frac{v_{k+3} - v_{k-3}}{t_{k+3} - t_{k-3}}
$$

A **central difference over ±3 ticks (~60 ms)** rather than tick to tick:

> A single-tick difference of a **filtered** signal is almost entirely filter ripple.

Returning false until the ring fills is what drops the first three samples of every test; the
trailing three are dropped by the test simply ending.

#### Sample gates

| Gate | Threshold | Why |
| --- | --- | --- |
| settled | 250 ms since the command changed materially | the velocity filter has to have caught up. *The ramp changes continuously, so this only excludes the opening transient.* |
| moving | $\lvert v\rvert > 2$ in/s (0.15 rad/s angular) | $\operatorname{sgn}(v)$ has to mean something |
| unsaturated | $\lvert V\rvert <$ battery $- 0.5$ V | **samples above that are the ones that lie: the motor is saturated and the voltage axis no longer describes what it is doing** |

The dynamic tests deliberately have **no settle gate** — *"the transient IS the measurement. The
ring's three-sample warm-up already covers the step edge itself."* They also self-terminate once
acceleration dies away:

```cpp
if (fabs(a_mid) < 3.0) {
  if (flat_since < 0) flat_since = Brain.timer(msec);
  else if (Brain.timer(msec) - flat_since > 200) break;
} else flat_since = -1;
```

> Once acceleration has died away this is just a slower quasistatic test with less data, so stop
> and **give the time back to a test that is actually producing acceleration.**

#### The knee diagnostic — a linearity check, written for the previous drive

```cpp
static const int NBAND = 7;
static void bandAdd(double v, double volts) {
  int i = clamp((int)(fabs(v) / sysid_band_width_in_s), 0, NBAND - 1);   // 10 in/s bins
  band_sv[i] += fabs(v);  band_sV[i] += fabs(volts);  band_n[i]++;
}
```

> The previous drive's geared-up green middle motors free-ran much slower than the blues and
> **BACK-DROVE AS A BRAKE** above their own free speed. That is **a kink in the voltage-speed curve,
> not a friction term**, and no single kV can describe it — **a straight line fitted through a
> kinked curve is wrong at both ends.** The rebuilt all-blue drive should show no knee; this
> report is how you know.
>
> So rather than only fitting a line, **bin the quasistatic samples by speed and record the
> centroid of each bin. The secant slope between consecutive bin centroids IS the local kV**, and
> if the drivetrain is linear those slopes are all the same number. A slope that jumps in the top
> bins **is the knee, visible directly.** Three doubles per bin, no samples stored.

$$
k_V^{\text{local}}(i) = \frac{\bar V_i - \bar V_{i-1}}{\bar v_i - \bar v_{i-1}}
$$

Only **quasistatic** samples go in: with acceleration near zero the model collapses to
$V = k_S + k_V v$, so a bin centroid means something. Both signs are folded together via `fabs`,
"which is legitimate because the model is odd in $v$." Bins with fewer than 15 samples are skipped:
"reporting a secant slope through them invents a knee that is not there."

The verdict:

```cpp
if (have_first && worst_ratio > 1.35) {
  printf("#   >> KNEE DETECTED: local kV rises to %.2fx its low-speed value.\n", worst_ratio);
  printf("#      The single-line kV above is a compromise between two regimes\n");
  printf("#      and is wrong at both ends. Set path_max_vel BELOW the speed\n");
  printf("#      where the slope starts climbing, and re-run this test.\n");
}
```

#### The test sequence and safety

Nine tests, each preceded by `restBetweenTests()` (coast, clear the slew globals, rumble, 1.5 s):

1. linear quasistatic forward (0.25 V/s ramp, 15 s)
2. linear quasistatic reverse
3. linear dynamic step forward (6 V)
4. linear dynamic step reverse
5. linear dynamic step forward (9 V)
6. angular quasistatic CW (0.15 V/s ramp, 20 s)
7. angular quasistatic CCW
8. angular dynamic CW (5 V)
9. angular dynamic CCW

```cpp
static bool abortRequested(int dir) {
  if (controller_1.ButtonB.pressing())        { abort_why = "button B"; return true; }
  if (Brain.Battery.voltage(volt) < 10.5)     { abort_why = "battery below 10.5 V"; return true; }
  if (dir != 0) {
    vex::distance& lead = (dir > 0) ? front_sensor : back_sensor;
    if (lead.isObjectDetected() && lead.objectDistance(inches) < sysid_min_wall_in) {
      abort_why = "wall ahead"; return true;
    }
  }
  return false;
}
```

**Only the LEADING sensor is watched:** *"Watching both would abort the moment the robot starts
from a wall, which is exactly how the linear tests are set up."* A spin in place passes `dir = 0`
and gets no sensor gate at all.

**An abort skips the remaining tests entirely:**

> an abort usually means the robot is already at a wall, and the next test would drive it into one.

**`motion_log` is forced off for the duration** — *"the per-tick CSV would perturb the very loop
being measured."*

#### The angular tests

Same shape, spinning in place: $V_L = +V$, $V_R = -V$.

```cpp
ringPush(-degToRad(robot_omega_deg_s), Brain.timer(msec) / 1000.0);
```

The velocity axis is $\omega$ in **rad/s**, converted from the project's clockwise-positive
degrees, so $k_{V,\text{ang}}$ comes out in V/(rad/s) — the units the follower's `V_ang` term wants.

> The sign convention does not actually matter to the **fit** (the model is odd in $v$ and both
> signs are tested), but it matters **enormously to the follower**, so it is converted here rather
> than left ambiguous.

> The voltage that drives the rotation is the **DIFFERENTIAL half** of the command, which is what
> `volts` is here — each side gets $\pm$ it.

#### The report

```cpp
printf("double drive_kS = %.3f, drive_kV = %.4f, drive_kA = %.5f;\n", ...);
printf("double drive_kS_ang = %.3f, drive_kV_ang = %.4f, drive_kA_ang = %.5f;\n", ...);
printf("# SUGGESTED (0.85 of what was actually reached):\n");
printf("double path_max_vel = %.1f;\n", 0.85 * v_max);
```

> **0.85 of what was observed**, because the tests ran on one battery state on one floor. **A
> profile built to the absolute maximum has no headroom for the feedback terms to correct with, and
> a saturated follower cannot steer.**

And a fit-quality warning:

```cpp
if (fl.r2 < 0.95) {
  printf("#   >> r2 below 0.95 -- the linear model does not describe this\n");
  printf("#      drivetrain well. Read the knee report below.\n");
}
```

### 24.2 The shared trial harness

**File:** `tuner/autotune.cpp`, used by `sweepRamsete()`, `sweepLTV()` and `autotune()`.

> One scoring path, one way of driving it, one way of getting the robot back to the start line. All
> three go through these **so that their scores are comparable to each other** — three different
> copies of "drive an S-curve and measure it" would not be.

**The scoring path — an S-curve:**

```cpp
static const path::Waypoint S_CURVE[] = {
  { 0,  -60, 0, 0 },
  { 24, -24, 0, 0 },
  { 0,   12, 0, 0 },
};
```

> **both signs of curvature are exercised in one run — a controller with a sign error somewhere
> shows up here and cannot in a single-direction arc.** 72 in of travel, ±24 in lateral,
> comfortably inside the ±70.25 in half-field.

**Trial validity rules:**

```cpp
TrialResult runFollowTrial() {
  path::Limits lim = path::defaultLimits();
  lim.v_start = 0;                          // every trial starts from rest, whatever the robot last did
  path::Trajectory& tr = path::build(S_CURVE, S_CURVE_N, lim, 1);
  if (!tr.ok) { r.reason = tr.err; return r; }
  r.profiled_s = tr.total_t;

  path::follow(tr, tr.total_t * 1000.0 + 2500, true, 12, 0);
  const path::FollowStats& st = path::lastFollow();
  ...
  if (strcmp(st.reason, "stalled") == 0 || strcmp(st.reason, "timeout") == 0) return r;   // INVALID
  if (st.elapsed_s > 1.4 * tr.total_t) { r.reason = "too slow (>1.4x profiled)"; return r; }
  r.valid = true;
  return r;
}
```

> A trial that stalled or timed out **never finished the path**, and one that ran far over its
> profiled time **did not track it — it crawled along it, and its cross-track error is flatteringly
> low precisely because it was going slowly.** Neither is allowed to compete.

That second rule is the important one: without it the search would converge on whatever
configuration drives slowest.

**`returnToStart()` — the drift-control protocol:**

```cpp
void returnToStart() {
  stopChassis(vex::hold);
  prev_left_output = 0;  prev_right_output = 0;
  wait(500, msec);
  turnToAngle(180, 1500);
  moveToPoint(trial_start_x, trial_start_y, 1, 4000);
  turnToAngle(trial_start_h, 1500);
  resetPositionBack();
  resetPositionRight();
  setPos(x_pos, y_pos, trial_start_h);
  wait(300, msec);
}
```

> Re-anchor off the walls. **This is the whole reason the return leg ends square to one:** without
> it, every trial is scored against a pose that has drifted a little further than the last one, and
> **the search ends up chasing odometry error instead of gains.**

The final `setPos(x_pos, y_pos, trial_start_h)` re-seeds the heading **through the odom-set
protocol** (§5.4) so the trackers pick up the corrected pose rather than continuing from their own
accumulated one.

### 24.3 `tuner::autotune()` — the automated LTV tune

**~4 minutes, unattended.** Structure: save → preflight → noise floor → coordinate descent →
restore → report.

#### Why coordinate descent and not a grid

> A full grid over five tolerances is **thousands of trials** and the robot's odometry drifts long
> before it finishes; **by trial fifty a grid is scoring its own accumulated error.** So instead
> each knob is probed on its own, around the current best, and the search moves on — two passes,
> four knobs, two probes each. **Nineteen trials with the baselines, about four minutes, which is
> short enough that the pose at the end still means something.** The drift check is what makes that
> claim **testable rather than hopeful.**

**Knob order is deliberate:**

```cpp
static Knob KNOBS[] = {
  { "ltv_q_y",     &ltv_q_y,     0.50, 40.0 },  // in
  { "ltv_q_theta", &ltv_q_theta, 0.10, 20.0 },  // rad
  { "ltv_r_w",     &ltv_r_w,     0.25, 20.0 },  // rad/s
  { "ltv_q_x",     &ltv_q_x,     0.50, 40.0 },  // in
};
```

> `q_y` first because **cross-track error is what is being scored** and `q_y` is the term that acts
> on it directly, then `q_theta` and `r_w` which shape how the heading gets there, and `q_x` last
> because it governs **along-track timing, which the score barely sees.**

**The probes are MULTIPLICATIVE** (×0.5 / ×2, then ×0.7 / ×1.4):

> These are **tolerances** — their meaning is a **ratio**, not an offset — so halving one is the
> same size of step whether it started at 2 inches or at 20.

Bounds are *"sanity rails, not opinions: they stop a runaway multiply from walking a tolerance
somewhere the gain solve produces something absurd. A search that keeps hitting one of them is
telling you the good value is outside the range, which is worth knowing and is printed when it
happens."*

#### Preflight

```cpp
static bool preflight() {
  if (fabs(drive_kV) < 1e-6 || fabs(drive_kS) < 1e-9) {
    printf("# REFUSING TO RUN: drive_kV/drive_kS look unset ...\n");
    printf("#   Run tuner::characterize() first -- Routine::TuneSysId.\n");
    ok = false;
  }
  double batt = Brain.Battery.voltage(volt);
  if (batt < 12.0) { printf("# REFUSING TO RUN: battery at %.2f V ...\n", batt); ok = false; }
  if (!path::ltvBuildTable()) { printf("# REFUSING TO RUN: the LTV gain table will not build ...\n"); ok = false; }
  return ok;
}
```

> A follower **cannot fix a feedforward that was never measured.** If kV is zero the robot is being
> driven almost entirely by pose feedback, and **what this search would find is the least-bad way
> to paper over that.**
>
> A tune that browns out halfway produces tolerances **fitted to a flat battery**, which are then
> wrong for every match played on a full one.

#### The noise floor

```cpp
double base[3];
for (int i = 0; i < 3; i++) { ... base[i] = r.rms_cross; }

double noise = hi - lo;                                    // RANGE of three
double med = base[0] + base[1] + base[2] - lo - hi;        // MEDIAN of three
```

> Three runs of the **SAME** configuration. How far apart they land is how much this robot's score
> moves for reasons that have nothing to do with gains — odometry noise, battery sag, where exactly
> the wheels bit. Every comparison after this is measured against that number, **which is the
> difference between tuning and superstition.**

**Range, not a standard deviation:** *"with n = 3 the range is the honest statistic and the
conservative one."*
**Median as the incumbent:** *"so one unlucky run does not set a baseline that nothing can beat
(or one lucky run set one nothing can meet)."*

**And it says so when the noise floor is too big to work with:**

```cpp
if (noise > 0.5 * med) {
  printf("#  WARNING: the noise floor is more than half the score itself. This\n");
  printf("#  robot's run-to-run repeatability is poor enough that the search\n");
  printf("#  below will probably find nothing. That is a real answer -- fix\n");
  printf("#  odometry or the feedforward, do not tune around it.\n");
}
```

**A rejected baseline aborts the whole run:**

> The robot cannot drive its own scoring path cleanly, **so nothing measured after this would mean
> anything.**

#### The acceptance test

```cpp
bool better = r.valid && (r.rms_cross < best_score - noise);
```

$$
\text{accept} \iff \text{score} < \text{best} - \text{noise}
$$

**Nothing is ever accepted unless it beats the incumbent by more than the measured spread.**

#### Probes measured against the pass start, not the running best

```cpp
double pass_start = *knob.value;
double incumbent = pass_start;
for (int m = 0; m < PROBE_N; m++) {
  double cand = pass_start * mult[m];
  ...
}
```

> Compounding them instead would make the second probe of an accepted first probe land back on the
> **starting value** (×0.5 then ×2), **spending a trial to re-measure something already known.**

#### The drift check

```cpp
if (trials % 6 == 0 && !stop) {
  returnToStart();
  TrialResult d = runFollowTrial();
  double delta = fabs(d.rms_cross - best_score);
  if (!d.valid || delta > 2.0 * noise) {
    printf("#  STOPPING: odometry has drifted away from the pose these scores were measured against.\n");
    stop = true;  stop_why = "odometry drift";
  }
}
```

> Re-run the current best configuration and see whether it still scores what it scored before. If it
> does not, **the pose the robot is being graded against has moved and every comparison from here on
> is against a different field than the ones before it.** There is **no way to correct for that
> after the fact**, so the run stops and reports what it had confirmed while the basis was still
> good.

#### Save/restore and the report

```cpp
struct Saved { double qx, qy, qth, rv, rw; Follower follower; bool log; };
```

Note it saves `path_follower` too, because:

```cpp
if (path_follower != Follower::LTV) {
  printf("# note: path_follower is Ramsete; forcing LTV for the tune only.\n");
  path_follower = Follower::LTV;
}
```

> Tuning LTV tolerances while Ramsete is driving would **score the same number nineteen times.**

`restoreConfig()` also calls `path::ltvBuildTable()` "to put the table back in sync with the
restored values."

The result is reported **after** the restore, and the "nothing found" branch is as carefully
written as the success branch:

```
# NO CHANGE RECOMMENDED. Nothing the search tried beat the starting
# configuration by more than this robot's own run-to-run spread.
#
# This is a legitimate and common result, not a failure. It means the
# follower is no longer what limits path accuracy. The next thing
# worth time is the feedforward (tuner::characterize) or odometry.
```

### 24.4 `sweepRamsete()` and `sweepLTV()` — the 90-second manual option

> **THESE ARE THE NINETY-SECOND OPTION.** `tuner::autotune()` searches more of the space, runs
> unattended, and — the part that actually matters — **measures the robot's own run-to-run spread
> first and refuses to report an improvement smaller than it.** Prefer it when there is time.

**Two stages, seven trials — not a full grid, and the reason is drift:**

> Odometry error accumulates across trials, so by the end of a twelve-trial grid the robot is being
> scored against a pose that no longer matches the field: **the sweep would be measuring its own
> drift and calling it a gain.** Both controllers are also far less sensitive to their second
> parameter than their first, so searching them separately loses very little and costs half the
> runs.

| Sweep | Stage 1 | Stage 2 |
| --- | --- | --- |
| Ramsete | `b` ∈ {0.0006, 0.0013, 0.0026, 0.0052} at ζ = 0.70 | ζ ∈ {0.50, 0.90} at the best `b` |
| LTV | `q_y` ∈ {1.25, 2.5, 5.0, 10.0, 20.0} | `q_theta` ∈ {0.5, 8.0} at the best `q_y` |

The `b` grid is **inches-native** — roughly 0.9, 2.0, 4.0 and 8.0 m⁻², the range published values
live in. The `q_y` grid is geometric "because these are tolerances and their meaning is a ratio",
and is chosen to **bracket** the answer: "1.25 in is tight enough to ring on this drivetrain and
20 in is loose enough to visibly cut corners."

ζ = 0.70 is not re-run in stage 2 because stage 1 already measured it.

`sweepLTV` leaves `q_x` and `r_v` alone — "they govern along-track timing, which this score barely
sees."

**The expectations warning appears in both the header and the result:**

> **MANAGE YOUR EXPECTATIONS EITHER WAY.** Both controllers are far less sensitive to their gains
> than to the quality of the feedforward underneath. On a robot with a good kS/kV/kA the difference
> across a whole sweep is often **smaller than run-to-run odometry variation.** If every trial here
> scores within about ten percent of the others, **this is measuring noise, not gains** — keep the
> defaults and spend the time on characterization instead.

Both force their own controller for the duration and restore `path_follower`, the gains, and
`motion_log` on the way out. Both prompt the human to re-place the robot once mid-run
(`placeRobot(8)`), "since the robot has been driven back and forth several times by now."

### 24.5 `tuner::tunePid*()` — the four automated PID tunes

**File:** `tuner/pidtune.cpp` (734 lines). Four entry points, **one search**:

```cpp
enum TrialKind { TRIAL_TURN, TRIAL_DRIVE, TRIAL_HEADING, TRIAL_CASCADE };
```

> The modes differ in **which gains are the knobs, what the trial move is, and how the score is
> read back. Everything else is shared, because four copies of a coordinate descent is how four of
> them drift apart.**

The structure deliberately mirrors `autotune.cpp`: save/restore, preflight, noise floor, coordinate
descent with multiplicative probes, periodic drift check, paste-ready report. *"Where that file
follows an S-curve and scores cross-track error, this one runs a single movement and scores ITAE."*

#### RUN THEM IN THIS ORDER

| # | Routine | Tunes | Needs |
| --- | --- | --- | --- |
| 1 | `TunePidTurn` | `turn_kp/ki/kd` | nothing — `turnToAngle` runs **one** PID |
| 2 | `TunePidHeading` | `heading_correction_kp/ki/kd` | a clear lane; good turn gains |
| 3 | `TunePidDrive` | `distance_kp/ki/kd` | a clear lane; good heading gains |
| 4 | `TunePidCascade` | `cascade_kp/kf/ki/kd` | clear space around the lift |

> **Each is measured *through* the loops above it, so tuning one against a bad upstream loop fits it
> to that loop's mistakes.** Paste each result in and rebuild before running the next.

#### The score, and the tail term

```cpp
static double scoreWindow(double itae, double final_err, double elapsed_msec) {
  double window_s = pidtune_window_msec / 1000.0;
  double end_s = elapsed_msec / 1000.0;
  double score = itae;
  if (end_s < window_s) {
    score += final_err * (window_s * window_s - end_s * end_s) / 2.0;
  }
  return score;
}
```

The move's own ITAE covers however long it ran. If it ended before the window closed — which a
*good* one does — the remainder is charged at the error it finished on:

$$
\text{tail} = \int_{t_{\text{end}}}^{T} t\,\lvert e_{\text{final}}\rvert\,\mathrm{d}t
= \lvert e_{\text{final}}\rvert \cdot \frac{T^2 - t_{\text{end}}^2}{2}
$$

> which is **exactly** the integral of $t\lvert e\rvert$ from $t_{\text{end}}$ to $T$ with the error
> held at its final value. **That is what stops "arrive early, two inches short" from beating
> "arrive slightly later, on the target": ending sooner buys nothing if the error is still there,
> because the window keeps charging for it.**
>
> A move that **RAN OVER** the window is not truncated — it is already worse than anything that
> fit, and its full ITAE says by how much.

**Why the window is fixed** is the central design point of the whole tuner:

> Scoring "until the PID declares arrival" would **fold the arrival criteria into the thing being
> measured** — a configuration that quits early through the big-tolerance path would score well for
> exactly the wrong reason.

`pidtune_window_msec = 3000` ms, deliberately longer than a good move takes.
`pidtune_move_limit_msec = 4000` ms, generous on purpose: *"a move being cut off by its limit
scores as a bad move, which is correct, but a limit so tight that GOOD configurations hit it would
make the search blind."*

**Settle time and overshoot are measured and reported but do NOT enter the score** — *"so a losing
configuration tells you WHY it lost."*

#### The trials

**Turn:** every angle in `pidtune_turn_angles_deg = {20, 45, 90, 180}`, each turned right and then
back left, with **both legs scored**. One gain set has to serve every turn an auton makes, and a
180 (on the 12 V clamp most of the way) is a different problem from a 20 (mostly the last few
degrees), so tuning on a single 90 fitted the gains to the 90. Raw ITAE grows much faster than the
angle, so each angle is scored as a **percentage of what it scored on the first run** and the trial
score is the mean of those — every angle gets an equal say, the baseline lands near 100, and the
per-angle percentages are printed under each trial.

**Drive:** one scored drive of `pidtune_drive_in = 48"` out, then an unscored drive back and a
re-square. 48 in matches the existing `TuneDrive` routine "so the two are comparable."

**Heading:** the same drive, but graded on the **steering channel** (`itae_heading`), and — this is
the key — **started deliberately off-heading**:

```cpp
double home = correct_angle;
if (score_heading) {
  turnToAngle(home + pidtune_heading_offset_deg, pidtune_move_limit_msec);   // 5 deg
  correct_angle = home;              // aim the drive's heading PID back at the start line
  wait(pidtune_settle_pause_msec, msec);
}
driveTo(pidtune_drive_in, pidtune_move_limit_msec);
```

> A drive that begins square gives the heading PID **nothing to reject**, and every candidate scores
> the same near-zero number. The turn rotates the robot, then `correct_angle` is put back to the
> original heading — **so `driveTo()` aims at where the robot WAS pointing, and the heading loop has
> a real step to close. Without this the mode measures nothing.**

When grading the heading channel, settle time and overshoot are reported as **absent** rather than
misleading, because they are measured on the primary (distance) channel.

**Cascade:** sampled by the trial function itself rather than through the `MoveStats` hook:

> `cascade::pidTask()` does not call `telemetry::motion*`, **and it must not start**: cascade moves
> are **NON-BLOCKING and run concurrently with drive moves in real autons**, so a single global
> `MoveStats` would have a lift move and a drive move overwriting each other's scores. Sampling
> here keeps the two independent, and costs nothing but this loop.
>
> Sampling for the whole window also means **no tail term is needed** — the settling is measured
> rather than extrapolated.

**The UP move is the one scored:** *"it fights gravity the whole way and covers the stall zone where
up-moves are documented to settle short."* And `cascade_kf` is searched **second**, right after
`kp`, "for the same reason — it addresses that directly rather than by waiting for error to pile
up."

#### Preflight

```cpp
if (fabs(*m.knobs[0].value) < 1e-9) {
  printf("# REFUSING TO RUN: %s is zero. The probes here are MULTIPLICATIVE,\n", m.knobs[0].name);
  printf("#   so a gain at zero can never move. Put a rough value in first.\n");
}
```

> **A zero proportional gain is not a starting point the search can work from:** every
> multiplicative probe of 0 is 0. (`ki` and `kf` legitimately start at 0 and are **stepped off it**
> — `kp` is the one that must already be roughly right.)

The step-off-zero rule:

```cpp
if (fabs(pass_start) < 1e-12) cand = (knob.hi > 0) ? fmin(0.01, knob.hi) : 0.0;
```

Cascade-specific preflight:

```cpp
if (pidtune_cascade_low_in <= cascade_bottom_stop_in + cascade_bottom_arrive_in)  /* ends on the FLOOR */
if (pidtune_cascade_high_in >= cascade_lidar_max_in)   /* readings thrown out there — the lift goes BLIND */
if (!cascade_pid_moves)                                /* there are no gains in the loop to tune */
```

The low height (3.0) has to clear the bottom stop, because **a move that reaches it ends on
`atBottom()` rather than on the controller** — it would score the floor instead of the gains and
drive the lift into the ground once per trial. And the whole routine refuses to run while
`cascade_pid_moves` is false, since a bang-bang move does not read the gains it is searching.

#### Two things the tuner disables, and why

```cpp
motion_log = false;
```

> The per-tick CSV costs enough loop time to move the derivative term — **and the derivative term
> is one of the things being searched.** Scoring runs independently of this flag, so turning it off
> loses nothing the tuner needs.

```cpp
heading_correction = false;
```

> The heading-hold thread drives the chassis whenever no movement owns it, **which is precisely the
> settling window this tune measures.**
>
> **NOTE this does not come back:** `correctHeading()` returns when the flag goes false, and its
> `static thread` will not respawn. Harmless for a debug routine that ends the autonomous period,
> but it is why the *flag* is restored below rather than the thread.

#### Results on the brain screen

```cpp
static void showResult(const Mode& m, bool improved, ...) {
  Brain.Screen.setFont(mono20);
  Brain.Screen.setPenColor(improved ? green : yellow);
  Brain.Screen.printAt(10, 22, false, "%s PID: %s", m.name, improved ? "IMPROVED" : "NO CHANGE");
  ...
  controller_1.Screen.print("%s %s", m.name, improved ? "IMPROVED" : "NO CHANGE");
}
```

> `mono20` gives about eight usable rows on the 480×240 panel, which fits four gains plus the score
> and the verdict — the console gets the full per-trial table.
>
> **Left on the screen when the routine returns, deliberately:** the whole point of putting it here
> is that somebody can read it off the robot after it has stopped moving, **without a laptop
> attached.**

The verdict also goes to the **controller** screen, "so it is readable from the field."

#### Search parameters

```cpp
double pidtune_turn_angles_deg[6] = {20, 45, 90, 180};
double pidtune_drive_in = 48;
double pidtune_move_limit_msec = 4000;    double pidtune_window_msec = 3000;
double pidtune_settle_band_in = 0.5;      double pidtune_settle_band_deg = 1.0;
double pidtune_settle_pause_msec = 600;
int    pidtune_baseline_runs = 3;         int pidtune_drift_every = 6;
double pidtune_heading_offset_deg = 5;
double pidtune_cascade_low_in = 3.0;      double pidtune_cascade_high_in = 10.0;
double pidtune_kp_lo = 0.02, pidtune_kp_hi = 20.0;
double pidtune_ki_lo = 0.0,  pidtune_ki_hi = 2.0;
double pidtune_kd_lo = 0.0,  pidtune_kd_hi = 60.0;
double pidtune_kf_lo = 0.0,  pidtune_kf_hi = 8.0;
```

Probe multipliers: pass 1 is ×0.5 / ×2.0, pass 2 is ×0.75 / ×1.35 (slightly tighter than
`autotune`'s ×0.7 / ×1.4).

`pidtune_settle_pause_msec = 600` because *"the drivetrain has to actually stop, and the velocity
estimate is filtered with a ~28 ms time constant, so a trial started too soon after the last one
inherits its motion."*

The baseline statistic differs slightly from `autotune`: with $n$ baseline runs it uses the
**range** as the noise and the **mean with the extremes dropped** as the incumbent:

```cpp
double noise = hi - lo;
double med = (n_base > 2) ? (sum - lo - hi) / (n_base - 2) : sum / n_base;
```

`pidtune_baseline_runs` is clamped into $[3, 7]$.
---

## 25 · Autonomous routines

**Files:** `custom/include/autons.h` (78), `custom/src/autons.cpp` (749)

### 25.1 The routine table and how to add one

```cpp
struct Entry {
  Routine id;
  const char* name;   // shown on the selector; ~18 characters max at mono20 in a 240 px cell
  void (*run)();
};

const Entry table[] = {
    {Routine::Skills,       "Skills",       skills},
    {Routine::AWP,          "AWP",          awpAuto},
    {Routine::TwoWallCups,  "Two Wall Cups", twoWallCups},
    {Routine::OtherQuadrant, "Other Quadrant", otherQuadrant},
    {Routine::OneEach,      "One Each",     oneEach},
    {Routine::DoubleWall,   "Double Wall",  doubleWall},
    {Routine::TrackingTest, "Tracking",     trackingTest},
    {Routine::TuneDrive,    "Tune: Drive",  tuneDrive},
    {Routine::TuneTurn,     "Tune: Turn",   tuneTurn},
    {Routine::TuneCascade,  "Tune: Lift",   tuneCascade},
};
const int count = sizeof(table) / sizeof(table[0]);
```

**To add a routine — three steps, and there is no fourth:**

1. add a value to `enum class Routine` in `config/types.h`
2. declare it in `autons.h` and write it in `autons.cpp`
3. add one row to `table[]`

The selector picks it up automatically. **The grid fits exactly 10 and the table fills all 10** —
past that, grow `GRID_ROWS` in `selector.cpp` (§22). A routine that drives should also get a
minimap preview added to `previews[]` there, or its map will say "no drive path".

### 25.2 Debug-only routines, dispatched before the table

```cpp
void run(Routine id) {
  switch (id) {
    case Routine::TuneSysId:      tuner::characterize();   return;
    case Routine::TuneRamsete:    tuner::sweepRamsete();   return;
    case Routine::TuneLTV:        tuner::sweepLTV();       return;
    case Routine::TuneAutoLTV:    tuner::autotune();       return;
    case Routine::TunePidTurn:    tuner::tunePidTurn();    return;
    case Routine::TunePidHeading: tuner::tunePidHeading(); return;
    case Routine::TunePidDrive:   tuner::tunePidDrive();   return;
    case Routine::TunePidCascade: tuner::tunePidCascade(); return;
    case Routine::PathTest:       pathTest();              return;
    default: break;
  }
  for (int i = 0; i < count; i++) if (table[i].id == id) { table[i].run(); return; }
}
```

> The debug-only routines are dispatched here rather than added to the table, **so the table stays
> at exactly the 10 rows the selector grid can draw.** … They are reachable **ONLY** by setting
> `debug = true` and `default_routine`, which is deliberate: **all of them drive the robot at speed
> across a large area, and none of them belong one mis-tap away on a competition screen.**

`name()` mirrors the same switch so the controller readout says what is about to run instead of
`"?"`.

### 25.3 `runAutonomous`

```cpp
void runAutonomous() {
  chassis::startTracking();     // no-op if pre-auton already started it
  cascade::start();             // no-op until a move is commanded

  if (heading_correction) {
    static thread heading_hold = thread(correctHeading);
  }

  double auton_start = Brain.timer(msec);
  autons::run(selector::routine());
  double auton_time = (Brain.timer(msec) - auton_start) / 1000.0;

  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("%s: %.2f s", autons::name(selector::routine()), auton_time);
}
```

The elapsed time on the controller screen is there so *"you can see at a glance whether the routine
finished or ran out of match time."*

### 25.4 The vocabulary a routine is written in

```cpp
setPos(12, -60, 180);       // tell odometry where we're starting -- ALWAYS FIRST
resetPositionBack();        // snap the pose off the back wall
cascade::moveBy(13, 5000);  // non-blocking: returns immediately
driveTo(3, 500, false);     // false = don't settle, chain into the next move
```

| Call | Meaning |
| --- | --- |
| `setPos(x, y, h)` | seed odometry. **A routine's first job, always** — everything after is relative to it |
| `resetPosition*()` | snap one axis off a wall (§13) |
| `driveTo(in, ms, exit, max, exit_radius)` | straight line, encoder-measured |
| `turnToAngle(deg, ms, exit, max)` | turn in place |
| `swing(deg, side, dir, ms, exit, max)` | pivot about one side |
| `swingToPoint(x, y, dir, side, ms, exit, max)` | pivot about one side until facing a coordinate |
| `curveCircle(deg, radius, dir, ms, exit, max)` | constant-radius arc |
| `moveToPoint(x, y, dir, ms, ...)` | drive to a coordinate |
| `boomerang(x, y, dir, angle, dlead, ms, ...)` | arrive at a coordinate **on a heading** |
| `path::followWaypoints(...)` | full trajectory following |
| `cascade::moveTo/moveBy/dropToPin` | the lift |
| `claw::open/close/up/down` | the claw |
| `intake::loadUntilPiece/waitForLoad` | non-blocking auto-load |
| `telemetry::startMotionRun/motionMark` | label the log |

**To capture waypoints:** drive the robot where you want it by hand, tap **X**, and copy the
printed `(x, y, heading)` out of the terminal.

### 25.5 The shared opening

```cpp
static void startFromBackWall(const char* label, double start_y, double start_heading) {
  telemetry::startMotionRun(label);
  setPos(60, start_y, start_heading);
  resetPositionBack();
  correct_angle = start_heading;
  telemetry::motionMark("seeded off the back wall");
  cascade::moveTo(2, 5000);

  telemetry::motionMark("toggle mech hits");
  driveTo(4, 500, false);
  driveTo(-15, 400, true, 12);
  driveTo(4, 500, false);
  driveTo(-15, 400, true, 12);
  cascade::moveTo(-2, 5000);

  telemetry::motionMark("to the first goal");
  moveToPoint(46, 21, -1, 1500, false, 8);
  driveTo(-1, 1500, true, 4);
  claw::down();
  wait(750, msec);
  claw::open();
  wait(500, msec);
}
```

Used by `oneEach`. `topCup` and `bottomCup` used to share it too; the routines differed only in starting Y and heading.

**Two idioms worth naming:**

**(a) The toggle-mech hit.** The short move backs off the wall, the long reverse move drives into
it hard, and the pair runs twice:

> Hit the toggle mech. [...] one hit is not reliable enough to count on. **This is not a squaring-up
> move — the heading is already handled** — so the 1.8 s it costs buys the toggle, not the pose.

**These hits are scoring moves, not odometry moves.** The pose and heading are already set by
`setPos()` / `resetPosition*()` / `correct_angle` immediately above, and the wall resets later in
each routine are what keep them honest. `driveTo` is the right call for them for a separate reason
— it measures off the encoders and **does not care that the pose is wrong yet** (§8).

**(b) Targeting the goal, not the contact point:**

> Target the goal itself, **deliberately**. The robot cannot reach (46, 21) — its rear meets the
> goal about 12 inches out and it stops there — **and that is the point: driving into the goal is
> how the claw ends up on it.** A target at the contact point instead leaves the robot parked a
> foot short, **which arrives beautifully and scores nothing.**

This is also why `stall_timeout_msec` matters: the move ends on the stall watchdog rather than
burning its full time limit pushing on the goal.

**`awpAuto` deliberately does NOT use the helper:**

> it seeds off the **FRONT** sensor, hits the toggle on the opposite side, and runs the intake
> through the opening, so folding it in here would mean **four flags and a helper that does nothing
> recognisable.**

### 25.6 The routines

| Routine | Start pose | Shape |
| --- | --- | --- |
| `skills` | (−66, −4) h=270 | programming skills: preload onto the first goal, swings round to the match loader, then **six pin cups** (four to goals, two to the center), each marked `// pin cup #N`. Lift runs on timed moves (§19.6). **The current `default_routine`.** |
| `awpAuto` | (60, 4) h=90 | autonomous win point; front-sensor seed, opposite-direction toggle-mech hits, intake running through the opening |
| `twoWallCups` | (−66, −4) h=270 | a copy of `awpAuto`; took `topCup`'s selector slot |
| `otherQuadrant` | (−4, −66) h=180 | the other quadrant; took `bottomCup`'s selector slot |
| `oneEach` | (60, 4) h=270 | shared opening → cross for the second cup |
| `doubleWall` | (−66, −4) h=270 | double wall auton; fills the tenth selector cell |
| `trackingTest` | (0, 48) h=0 | prints the pose every 3 s forever — push the robot by hand and watch it track |
| `calibratePID(1..3)` | (0,0,0) | fixed test move + a pose readout |
| `pathTest` | (0, −60) h=0 | build, print and follow one demo S-curve |

`skills` is the longest routine (~150 lines). It replaced `skills1`, which was deleted outright
rather than archived — it was the only routine that enabled MCL, so **nothing turns MCL on at the
moment** (§14). Older retired routes are collected in `docs/auton-archive.md`:

> They are kept because **the coordinates in them are real** — somebody drove the robot to those
> points and wrote them down — and re-deriving a route is much more work than reading one.
> **None of this is live code.** Treat every line as a starting point to re-test.

### 25.7 `pathTest` — the demo, and the verification discipline

```cpp
static void pathTest() {
  setPos(0, -60, 0);
  correct_angle = 0;

  const path::Waypoint route[] = {
    { 0,  -60, 0, 0 },
    { 24, -24, 0, 0 },
    { 0,   12, 0, 0 },
  };

  path::Limits lim = path::defaultLimits();
  path::Trajectory& tr = path::build(route, 3, lim, 1);

  path::print(tr);                                          // check the TRAJECTORY
  if (path_follower == Follower::LTV) path::ltvPrintTable(); // check the GAINS
  if (!tr.ok) return;

  path::follow(tr, 6000, false, 12, 3);   // exit_radius = 3
  moveToPoint(0, 12, 1, 1200);            // hand the last inches to a settling move
}
```

> An S-curve: **both signs of curvature in one run, which is the only shape that catches a sign
> error in the steering feedforward. A single arc would look fine with the sign inverted.**
>
> Print the whole trajectory **before driving anything**. Every generation bug is obvious in this
> CSV — plot x vs y, v vs t, and k vs s — **and invisible on the field, where it just looks like
> the robot drove somewhere odd.**
>
> And the gains it is about to be followed with. Same idea one layer up: a wrong gain table is
> obvious in this CSV — **k2 and k3 should rise smoothly with speed and nothing should be
> negative** — and invisible on the field.

The `exit_radius` + settling move pattern is the prescribed way to end every path (§15.7).

### 25.8 `calibratePID` and `trackingTest` — a recurring API trap

Both open with a comment about the same mistake:

```cpp
setPos(0, 0, 0);
```

> **`setPos()`, not a direct write:** the odom thread is already running, and assigning
> `x_pos`/`y_pos` underneath it **races its own integration**. `setPos` hands the request to the
> tracker, which applies it and re-seeds its `prev_*` state in one iteration.
>
> It also uses **`setRotation()`** internally. `setHeading()` — which this used to call — **moves a
> DIFFERENT accumulator** to the one `getInertialHeading()` and all of odometry read, so **the
> heading here never actually zeroed.**

---

## 26 · The SD card

Optional equipment. Nothing in this project needs a card; pull it and every feature below
degrades to exactly what the code did before the card existed. That rule is stated at the top of
`custom/include/sdcard.h` and it is not negotiable — there is no card at a competition, or it is
full, or somebody formatted it wrong, and none of that is allowed to cost you an auton.

**Full documentation: [docs/sd-card.md](sd-card.md).** In brief:

| Feature | Writes / reads | Flag | Why |
|---|---|---|---|
| Localization replay | `MCLnnnnn.CSV` | `mcl_replay_log` | logs the filter's **inputs**, so a run can be re-run offline at different `mcl_*` values instead of re-driven |
| Characterization capture | `SYSIDnnn.CSV` | `sysid_sd_capture` (on) | the on-brain `Regression` is O(1) memory and discards every sample; this keeps them so the fit can be redone |
| Brain-screen artwork | `FIELD.BMP`, `LOGO.BMP`, `LOGO24.BMP` | `sd_images` (on) | field minimap, boot splash, tab-bar logo |

Two design points worth carrying in your head:

- **`sd::Writer` batches into a 2 KB buffer and latches off on failure.** An SD write is a
  blocking flash transaction; retrying one every line would put a failing transaction inside the
  loop the capture is only supposed to be watching. `open()` does not touch the card at all —
  the first *flush* creates and truncates the file, so a capture that logs nothing leaves no file.
- **Both offline tools have a `--verify` mode, and it is not optional.** Each capture records
  what the firmware itself computed from the same data (and, for MCL, the RNG state per update).
  `--verify` re-runs the offline port against those answers. An offline port of a filter is worth
  exactly as much as your confidence that it still matches `mcl.cpp`, and that confidence decays
  every time somebody edits `mcl.cpp`. Run it first; if it fails, fix the port before believing
  anything else the tool prints.

The one thing the replay **cannot** do: changing a parameter and re-running is an *open-loop
counterfactual*. The real trajectory was shaped by the corrections the robot really made, so the
replay is feeding a new filter the old run's odometry and the old run's beams. Read a sweep as
"which settings would have seen this evidence better", not "where the robot would have ended up".

---

## Appendix A — complete constant reference

Every tunable in `custom/src/config/tuning.cpp`, with its current value. Names marked **†** are
referenced by the motion library and **must not be renamed**.

### Robot geometry †

| Constant | Value | Units | Notes |
| --- | ---: | --- | --- |
| `distance_between_wheels` | 11.25 | in | left wheel centre to right wheel centre |
| `wheel_distance_in` | `(36/48)·2.75·π` = 6.4795 | in/rev | travel per motor revolution |

### Drive PID gains †

| Constant | Value | Notes |
| --- | ---: | --- |
| `distance_kp` | 1.1 | V/in |
| `distance_ki` | 0.05 | breaks static friction in the last 3 in |
| `distance_kd` | 8 | `driveTo` and `curveCircle` only |
| `point_distance_kd` | 2 | `moveToPoint` / `boomerang` only (§11.1) |
| `turn_kp` | 0.4 | V/° |
| `turn_ki` | 0.02 | |
| `turn_kd` | 2.13 | |
| `heading_correction_kp` | 0.6 | V/° |
| `heading_correction_ki` | 0 | |
| `heading_correction_kd` | 4 | |

### Tracking wheels †

| Constant | Value | Units |
| --- | ---: | --- |
| `using_horizontal_tracker` | `true` | |
| `using_vertical_tracker` | `true` | |
| `horizontal_tracker_dist_from_center` | 3 | in, + = behind centre |
| `vertical_tracker_dist_from_center` | 0 | in, + = right of centre |
| `horizontal_tracker_diameter` | 2.012 | in |
| `vertical_tracker_diameter` | 2.012 | in |

### Distance-sensor mounting offsets † and field geometry

| Constant | Value | Constant | Value |
| --- | ---: | --- | ---: |
| `front_sensor_offsetX` | 6.5 | `front_sensor_offsetY` | 3.6 |
| `left_sensor_offsetX` | −6.5 | `left_sensor_offsetY` | −3.75 |
| `right_sensor_offsetX` | 6.5 | `right_sensor_offsetY` | −3.75 |
| `back_sensor_offsetX` | 5.25 | `back_sensor_offsetY` | −4.75 |
| `field_half_size` | 70.25 in | | |

### Wall-reset gates †

| Constant | Value | Units | Purpose |
| --- | ---: | --- | --- |
| `WALL_RESET_MAX_SAMPLES` | 21 | — | `#define`; sizes the stack array |
| `wall_reset_cone_half_angle_deg` | 12.5 | ° | sensor FOV half-angle; 0 = naive model |
| `wall_reset_max_incidence_deg` | 40.0 | ° | specular + error amplification limit |
| `wall_reset_max_correction_in` | 8.0 | in | 0 disables |
| `wall_reset_samples` | 5 | — | median together |
| `wall_reset_max_spread_in` | 1.0 | in | |
| `wall_reset_corner_margin_in` | 4.0 | in | |
| `wall_reset_max_speed_in_s` | 3.0 | in/s | 0 disables |
| `wall_reset_max_omega_deg_s` | 20.0 | °/s | 0 disables |
| `wall_reset_settle_msec` | 150 | ms | wait for the two gates above |
| `wall_reset_min_signal` | 0 | — | disabled |
| `wall_reset_max_range_in` | 100.0 | in | |

### Monte Carlo Localization (§14)

| Constant | Value | Units | Purpose |
| --- | ---: | --- | --- |
| `MCL_MAX_PARTICLES` | 300 | — | `#define`; sizes the five static arrays (12 KB `.bss`) |
| `mcl_particles` | 200 | — | live count, clamped to the above |
| `mcl_update_msec` | 40 | ms | sensor refresh is 20–30 Hz; faster re-weights stale data |
| `mcl_noise_floor_in` | 0.02 | in | prediction spread every update regardless |
| `mcl_noise_per_in` | 0.05 | in/in | prediction spread per inch travelled |
| `mcl_noise_per_deg` | 0.02 | in/° | prediction spread per degree turned |
| `mcl_sigma_in` | 1.0 | in | base measurement stddev |
| `mcl_sigma_slope` | 0.02 | in/in | added stddev per inch of range |
| `mcl_outlier_floor` | 0.08 | — | uniform mixture weight; keeps a bad beam uninformative, not destructive |
| `mcl_max_range_in` | 40.0 | in | **far below the 78 in spec on purpose** — long beams are stack bait |
| `mcl_max_incidence_deg` | 40.0 | ° | as the wall resets |
| `mcl_corner_margin_in` | 4.0 | in | as the wall resets |
| `mcl_gate_short_in` | 8.0 | in | **the obstruction gate** — shorter than expected means something is in the beam |
| `mcl_gate_long_in` | 15.0 | in | nothing can *add* range; loose by design |
| `mcl_resample_neff_frac` | 0.5 | — | resample when $N_{\text{eff}}$ falls below this × count |
| `mcl_inject_frac` | 0.02 | — | particles re-scattered per resample |
| `mcl_inject_spread_in` | 8.0 | in | stddev of that scatter, and of a lost-cloud re-seed |
| `mcl_bad_updates_reseed` | 8 | updates | consecutive all-at-the-floor updates before a wide re-seed |
| `mcl_gain` | 0.2 | — | fraction of the disagreement applied per update; **0 = shadow mode** |
| `mcl_max_step_in` | 0.5 | in | per-update correction cap → 12.5 in/s maximum drag |
| `mcl_seed_spread_in` | 2.0 | in | cloud stddev when seeded at a known pose |
| `mcl_reseed_jump_in` | 8.0 | in | a delta this big in one update is a `setPos()`, not motion |
| `mcl_log` | `false` | — | CSV trace incl. the `update_ms` CPU check |

### Advanced motion tuning †

| Constant | Value | Purpose |
| --- | ---: | --- |
| `heading_correction` | `true` | hold heading while stationary (auton only) |
| `heading_hold_integral_range_deg` | 5 | ° |
| `dir_change_start` / `dir_change_end` | `true` / `true` | accuracy over speed |
| `min_output` | 10 | V, floor while chaining |
| `max_slew_accel_fwd` / `decel_fwd` | 24 / 24 | V per 10 ms (effectively unlimited) |
| `max_slew_accel_rev` / `decel_rev` | 24 / 24 | V per 10 ms |
| `chase_power` | 2 | boomerang slip cap |
| `stall_timeout_msec` | 350 | ms; 0 disables |
| `motion_log` | `false` | **off for competition** |

### Motion loop, slew, PID internals

| Constant | Value | Notes |
| --- | ---: | --- |
| `motion_tick_msec` | 10 | ~100 Hz |
| `slew_unlimited` | 24 | V/tick sentinel |
| `chain_drive_volts` | 24 | V, above the ceiling on purpose |
| `pid_nominal_tick_s` | 0.010 | **not a tuning knob** — rescales every ki/kd |
| `pid_min_dt_s` | 0.002 | |
| `pid_max_dt_s` | 0.100 | |
| `pid_d_filter_alpha` | 1.0 | **1.0 = no filtering** |

### Stall watchdog

| Constant | Value | Units |
| --- | ---: | --- |
| `stall_min_volts` | 1.5 | V |
| `stall_min_vel_in_s` | 1.0 | in/s |
| `stall_min_omega_deg_s` | 8.0 | °/s |
| `stall_window_msec` | 50 | ms |

### Turn and drive PID envelopes

| Constant | Value | Constant | Value |
| --- | ---: | --- | ---: |
| `turn_tolerance_deg` | 1 | `drive_tolerance_in` | 0.5 |
| `turn_big_tolerance_scale` | 3 | `drive_big_tolerance_scale` | 3 |
| `turn_settle_rate_deg_s` | 15 | `drive_settle_rate_in_s` | 2.0 |
| `turn_integral_range_deg` | 3 | `drive_integral_range_in` | 3 |
| `swing_integral_range_deg` | 5 | `drive_integral_max_volts` | 3 |
| `turn_integral_max_volts` | 2 | `drive_small_settle_msec` | 50 |
| `turn_small_settle_msec` | 50 | `drive_big_settle_msec` | 500 |
| `turn_big_settle_msec` | 250 | `heading_integral_range_deg` | 1 |
| `turn_point_small_settle_msec` | 100 | | |
| `turn_point_big_settle_msec` | 500 | | |

### Point moves and arcs

| Constant | Value | Units |
| --- | ---: | --- |
| `move_close_radius_in` | 8 | in |
| `move_cross_check_radius_in` | 10 | in |
| `boom_cross_check_radius_in` | 10 | in |
| `move_exit_tolerance_in` | 0 | in, + exits early |
| `boom_exit_tolerance_in` | 0 | in |
| `boom_arrive_radius_in` | 1.5 | in |
| `boom_blend_start_in` | 12.0 | in |
| `curve_min_sweep_deg` | 0.5 | ° |
| `curve_tolerance_in` | 0.5 | in |
| `curve_big_tolerance_in` | 1.5 | in |

### Odometry internals and the heading graph

| Constant | Value | Units |
| --- | ---: | --- |
| `vel_min_dt_s` | 0.002 | s |
| `odom_request_timeout_msec` | 60 | ms |
| `odom_heading_epsilon_rad` | 1e−6 | rad |
| `odom_min_delta_in` | 1e−6 | in |
| `graph_span_px` | 230 | px |
| `graph_draw_stride` | 3 | draws 1 tick in 3 |

### Path following

| Constant | Value | Units | Notes |
| --- | ---: | --- | --- |
| `vel_filter_alpha` | 0.30 | — | ≈28 ms time constant |
| `drive_kS` | 1.0 | V | **placeholder — run `characterize()`** |
| `drive_kV` | 0.220 | V/(in/s) | placeholder |
| `drive_kA` | 0.0045 | V/(in/s²) | placeholder |
| `drive_kS_ang` | 1.5 | V | placeholder |
| `drive_kV_ang` | 1.35 | V/(rad/s) | placeholder |
| `drive_kA_ang` | 0.070 | V/(rad/s²) | placeholder |
| `drive_kP_vel` | 0.15 | V/(in/s) | per-side inner loop |
| `path_max_vel` | 40 | in/s | budget; free speed is 64.8 |
| `path_max_accel` | 55 | in/s² | |
| `path_max_decel` | 65 | in/s² | brakes beat accelerates |
| `path_max_lat_accel` | 90 | in/s² | curvature slip cap |
| `path_resolution_in` | 1.0 | in | 512-sample buffer |
| `path_v_end` | 4.0 | in/s | **must not be 0** |
| `path_follower` | `Follower::LTV` | — | **the rollback switch** |
| `ramsete_b` | 0.0013 | in⁻² | ≈2.0 m⁻² |
| `ramsete_zeta` | 0.70 | — | |
| `ltv_q_x` | 2.5 | in | |
| `ltv_q_y` | 5.0 | in | |
| `ltv_q_theta` | 2.0 | rad | |
| `ltv_r_v` | 40.0 | in/s | |
| `ltv_r_w` | 2.0 | rad/s | |
| `ltv_dt` | 0.01 | s | |
| `ltv_table_v_min` | 2.0 | in/s | table floor |
| `ltv_solve_max_iter` | 5000 | — | backstop, not a knob |
| `ff_kS_band_in_s` | 1.0 | in/s | softSgn band |
| `ff_kS_band_rad_s` | 0.15 | rad/s | softSgn band |
| `batt_comp_min` / `max` | 1.00 / 1.25 | — | **never scales down** |
| `follow_stall_min_ref_v` | 1.5 | in/s | arms the watchdog |
| `sysid_quasi_ramp_v_s` | 0.25 | V/s | |
| `sysid_quasi_ramp_ang_v_s` | 0.15 | V/s | |
| `sysid_step_volts` | 6.0 | V | |
| `sysid_max_travel_in` | 90 | in | |
| `sysid_min_wall_in` | 20 | in | |
| `sysid_band_width_in_s` | 10.0 | in/s | knee bins |

### Cascade lift

| Constant | Value | Units | Notes |
| --- | ---: | --- | --- |
| `cascade_pid_moves` | `false` | | bang-bang on the lidar; `true` runs the PID below |
| `cascade_move_volts` | 12 | V | default speed; the last argument (volts) overrides |
| `cascade_move_tolerance_in` | 0.5 | in | arrival band — crossed, not settled into |
| `cascade_kp` | 3.0 | V/in | PID only |
| `cascade_ki` | 0.05 | | PID only |
| `cascade_kd` | 18 | | PID only |
| `cascade_kf` | 1.0 | V | gravity feedforward, PID only |
| `cascade_lidar_invalid_mm` | 9000 | mm | at/above this the sensor sees nothing |
| `cascade_lidar_max_in` | **3.0** | in | **how far up the beam can still see the lift** |
| `cascade_lidar_min_size` | 35 | — | real target 47–62, false 3–23 |
| `cascade_max_height_in` | 50 | in | vestigial clamp on a `moveTo` target |
| `cascade_pin_height_in` | 3.0 | in | |
| `cascade_bottom_stop_in` | 0.75 | in | the floor, as the lidar reads it |
| `cascade_bottom_arrive_in` | 0.5 | in | slack when a move ends on the bottom |
| `cascade_integral_max_volts` | 8 | V | PID only |
| `cascade_integral_range_in` | 5 | in | PID only |
| `cascade_tolerance_in` | 0.25 | in | PID only |
| `cascade_big_tolerance_in` | 0.75 | in | PID only |
| `cascade_small_settle_msec` | 50 | ms | PID only |
| `cascade_big_settle_msec` | 250 | ms | PID only |
| `cascade_settle_rate_in_s` | 2.8 | in/s | PID only |
| `cascade_drop_grace_msec` | 500 | ms | |

### Color sort

| Constant | Value | Units |
| --- | ---: | --- |
| `colorsort_red_max_hue` | 40 | ° |
| `colorsort_yellow_max_hue` | 130 | ° |
| `colorsort_integration_msec` | 25 | ms |
| `colorsort_lead_settle_msec` | 30 | ms (≥ integration) |
| `colorsort_confirm_ticks` | 2 | samples |
| `colorsort_read_max_msec` | 400 | ms |
| `colorsort_read_power_pct` | 50 | % |
| `colorsort_slow_power_pct` | 70 | % |
| `colorsort_slower_power_pct` | 50 | % |
| `colorsort_flip_trigger_mm` | 150 | mm |
| `colorsort_wait_to_flip_msec` | 300 | ms |
| `colorsort_slow_to_slower_msec` | 100 | ms |
| `colorsort_reverse_power_pct` | −75 | % |
| `colorsort_reverse_msec` | 125 | ms |
| `colorsort_swap_settle_msec` | 300 | ms |
| `colorsort_postflip_fwd_power_pct` | 10 | % |
| `colorsort_postflip_fwd_msec` | 50 | ms |
| `colorsort_postflip_rev_power_pct` | −100 | % |
| `colorsort_postflip_rev_msec` | 250 | ms |
| `colorsort_time_limit_msec` | 2000 | ms |
| `colorsort_ignore_window_msec` | 600 | ms |
| `colorsort_default_power_pct` | 100 | % |
| `colorsort_log` | `true` | **off for competition** |
| `colorsort_tick_msec` | 10 | ms, **shared by three loops** |
| `colorsort_monitor_tick_msec` | 5 | ms |
| `COLORSORT_PIN_TYPES` | 4 | `#define` |

### Intake, driver, and match-day defaults

| Constant | Value | Units |
| --- | ---: | --- |
| `intake_reverse_power_pct` | 100 | % |
| `intake_load_tick_msec` | 10 | ms |
| `intake_load_confirm_ticks` | 2 | samples |
| `driver_stick_to_volts` | 0.12 | V per count |
| `driver_stick_deadband` | 10 | counts |
| `button_poll_msec` | 10 | ms |
| `driver_start_x` / `_y` / `_heading` | 0 / −48 / 0 | in, in, ° |
| `default_routine` | `Routine::AWP` | |
| `default_alliance` | `Alliance::Blue` | |
| `debug` | `false` | **must be false at a competition** |

### PID autotuner

| Constant | Value | Constant | Value |
| --- | ---: | --- | ---: |
| `pidtune_turn_angles_deg` | 20, 45, 90, 180 | `pidtune_baseline_runs` | 3 |
| `pidtune_drive_in` | 48 | `pidtune_drift_every` | 6 |
| `pidtune_move_limit_msec` | 4000 | `pidtune_heading_offset_deg` | 5 |
| `pidtune_window_msec` | 3000 | `pidtune_cascade_low_in` | 3.0 |
| `pidtune_settle_band_in` | 0.5 | `pidtune_cascade_high_in` | 10.0 |
| `pidtune_settle_band_deg` | 1.0 | `pidtune_kp_lo` / `_hi` | 0.02 / 20.0 |
| `pidtune_settle_pause_msec` | 600 | `pidtune_ki_lo` / `_hi` | 0.0 / 2.0 |
| | | `pidtune_kd_lo` / `_hi` | 0.0 / 60.0 |
| | | `pidtune_kf_lo` / `_hi` | 0.0 / 8.0 |

---

## Appendix B — design decision and failure log

Every entry below is a change made in response to something that **actually failed**, with the
measured evidence. This is the section most useful for an engineering notebook, because each item
is a complete *problem → evidence → fix → why this fix* cycle.

### B.1 Odometry and pose

| # | Problem | Evidence | Fix |
| --- | --- | --- | --- |
| 1 | Writing the pose directly races the odom thread. The tracker's stale `prev_heading` makes the next tick see a huge $\Delta\theta$, and because the tracker offsets are non-zero the arc formula converts that phantom rotation into a phantom **translation**. | — | `setPos()` posts a request the tracker applies **and re-seeds its own state from** in one iteration, with a 60 ms direct-write fallback. |
| 2 | `setHeading()` does not reset what the code reads. `getInertialHeading()` uses `rotation()`, a different accumulator. | `trackingTest()` and `calibratePID()` "never actually zeroed" | Use `setRotation()` / `setPos()` everywhere; documented in 4 places. |
| 3 | A wall reset routed through the `setPos` path would re-seed the trackers and zero the velocity mid-move. | — | Separate `pose_fix_*` channel: a pure translation **delta**, so motion integrated during the few ms of sampling is not thrown away. |
| 4 | `trackYOdomWheel` integrates with `sin`/`cos` swapped — the pose is mirrored about the 45° line. | derivation vs. every other tracker | **Documented, not fixed** — the tracker is dormant. Flagged with a "fix this first" warning. |

### B.2 The PID class

| # | Problem | Evidence | Fix |
| --- | --- | --- | --- |
| 5 | Uninitialized members. The constructor's init list missed target, the settle tolerance, output, and every working value — "whatever the stack happened to hold". | — | Full init list. *"Harmless while every caller set every setter, which is not a property you want a control loop to depend on."* |
| 6 | `setIntegralMax(0)` meant "accumulate without limit". `turnToAngle`, `swing` and `turnToPoint` all passed 0 while `turn_ki = 0.02`. | **the turn integral was genuinely unbounded** | 0 now means **no integral**; `turn_integral_max_volts = 2` gives them a real ceiling. |
| 7 | Arrival compared the **gain-scaled D term**, so re-tuning `kd` silently moved the finish line. | `drive_derivative_tolerance = 5` with `kd = 8` implied **62 in/s** on a robot that does ~48 → **the gate always passed**, and arrival had no speed condition at all | Arrival now tests `error_rate` in real error-units/second, independent of `kd`. |
| 8 | Differentiating the **error** turns a target step into an infinite rate. `boomerang` switched heading sources mid-move. | **113 V then 230 V** of heading correction in a single tick | Derivative **on the measurement**. A target step now contributes nothing. |
| 9 | Loop jitter rode on the derivative — the control loop shares a core with odometry, the cascade worker and the telemetry printer. | the turn functions' 1-in-3 draw throttle existed to work around it | Measure the real interval, normalize to `pid_nominal_tick_s`, clamp $dt$ into [2, 100] ms. |
| 10 | A stopped robot with 1 in of error is asked for 1.1 V and does not move. | a logged `driveTo(-1)` travelled **0.00 in** | A small `ki` gated to the last 3 in, capped at 3 V, whose whole job is breaking stiction. |
| 11 | The big-tolerance arrival fired before the integral could build. | `driveTo(-1)` declared arrival after **261 ms** having travelled 0.00 in | `drive_big_settle_msec` 250 → **500** ms. |

### B.3 Motion primitives

| # | Problem | Evidence | Fix |
| --- | --- | --- | --- |
| 12 | `driveTo` took `fabs()` per side before averaging, so a **pure rotation read as forward travel**. | **8.7 in of "travel" logged during a 95° turn** | Signed average. (Theory predicts $\tfrac{W}{2}\Delta\theta = 9.3$ in.) |
| 13 | An unsigned distance can only grow, so past the target the PID reverses and driving back makes the error larger. | **22 inches travelled on a `driveTo(-4)`** | Same fix; the runaway is structurally impossible with a signed measurement. |
| 14 | `swing` was four chained branches plus a separate settling loop, and the two **disagreed** about motor signs. | (right, forward) chained spun `+output`, settling spun `-output`; (left, reverse) drove identically to (left, forward) | One loop, two explicit signs: `motor_sign` (which side is driven) and `sweep_sign` (which way the heading travels). |
| 15 | `swing`'s per-branch clamp raised a **negative** output up to `+min_output`, making its own `-max_output` arm unreachable. | — | Symmetric clamp. |
| 16 | `curveCircle` took `fabs()` of the inner radius, so inside half a track width both sides drove the same way and the robot left the arc. | — | **Signed** inner radius; ratio goes negative and the inner wheel counter-rotates. `scaleToMin` gated on `ratio > 0`. |
| 17 | A zero-sweep `curveCircle` read as "sweep round the long way" and drove **a complete lap**. | — | No-op guard **before** the unwrap; also keeps `out_arc` away from 0, which would hand the drive NaN volts. |
| 18 | The point moves drove the distance PID with a **constant 0 as the measurement**, so `distance_kd = 8` contributed **exactly zero volts**. | — | Invert: fixed target 0, distance as the measurement. Separate `point_distance_kd = 2` so tuning them cannot detune `driveTo`. |
| 19 | `boomerang`'s third heading phase pinned the target to a constant `a`, **throwing away the boomerang** — heading error stopped bending the path, the robot rotated on the spot, and the `cos()` factor collapsed the linear term while the correction did not. | drive commanding $+\max/-\max$ against itself until the time limit | A single continuous squared blend from carrot bearing to final angle over the last 12 in. |
| 20 | The crossing-plane test fired on odometry noise far from the target. | **logged firing 13.65 in out, 119° off heading** | Gated to inside 10 in, and only on a fresh transition. |
| 21 | `boom_arrive_radius_in = 1` was unreachable once the old final-heading phase had the robot rotating in place, so the move ran to its time limit. | — | Ungated check + blend → 1.5 in costs no heading. |
| 22 | `getRadius` omitted half the cross-track term. | carrot dead ahead returned $d/2$ → a **3.1 V cap at one inch**; negative denominators produced **NaN**, so every comparison was false and the clamp silently did nothing | Full projection onto the right-hand normal, magnitude, 999 ceiling. |
| 23 | A failed `boomerang` wrote `correct_angle = a` even when it was 110° away, turning the next `driveTo` into a spin. | *"how a single failed boomerang takes the rest of the routine with it"* | `correct_angle = reached_target ? a : getInertialHeading()`. Same rule in `path::follow()`. |
| 24 | A move told to drive into a wall burns its whole time limit. | — | Pose-based stall watchdog; rotation counts as moving. |
| 25 | `stall_min_volts = 2.0` missed the boomerang case. | ~1.7 V at 1.9 in of error → **sat for 600 ms** | Lowered to 1.5. |
| 26 | `heading_hold_integral_range_deg` was `fabs(correct_angle)/2.5`, which **evaluates to 0 when `correct_angle` is 0** — meaning "never reset the accumulator". | harmless only because `heading_correction_ki` is 0 | Fixed 5°. |
| 27 | The slew/chaining block was copy-pasted into four functions with a fifth partial copy. | — | `motion::resolveSlew` / `applySlew` in one place. |

### B.4 Wall resets

| # | Problem | Fix |
| --- | --- | --- |
| 28 | Bucketing heading into 90° quadrants picks the wall the sensor points *toward*, which near a corner is not the wall the beam *hits*. | Ray-cast to the nearest wall actually reached; also yields where along the wall the beam lands. |
| 29 | A ToF sensor does not measure along its axis. The naive $\cos$ model **over-corrects at small angles and under-corrects at large ones**. | Cone model: $p = r\cos(\max(0, i - \gamma))$. |
| 30 | Resets are called the instant a move ends, but the velocity estimate is filtered with a ~28 ms constant, so the motion gate rejected good resets. | **Wait** up to 150 ms for the gates rather than refusing. |
| 31 | A rejected reset was silent, so nothing distinguished "reset ran and agreed" from "reset never happened" — *"how a start position ends up inches out with every move after it inheriting the error."* | Every gate exits through `rejectReset()`, which logs the reason and the numbers. |

### B.5 Monte Carlo Localization

Entries 32 and 37 are the ones worth reading: both are failures the design had *before it reached
the robot*, caught by porting the algorithm off-board (§14.15) rather than by driving it.

| # | Problem | Evidence | Fix |
| --- | --- | --- | --- |
| 32 | **The cloud cannot recover from a displacement it does not already cover.** If the truth lies outside the cloud every particle bottoms out at the mixture floor, so the weights come back *equal* — which means $N_{\text{eff}} \approx N$, the resampler never fires, injection happens around an estimate that is already wrong, and the likelihood is flat so there is no gradient home. The filter is stable, confident and wrong. | simulation: **a 6 in kidnap was never recovered**, while $N_{\text{eff}}$ sat at a healthy ~200 the whole time | Augmented-MCL re-seed keyed on the **mean unnormalised weight**, not $N_{\text{eff}}$, which is blind to this. 8 consecutive all-at-the-floor updates → re-seed at `mcl_inject_spread_in`. Recovers to < 0.7 in. |
| 33 | Sharing `pose_fix_pending` with the wall resets. A reset **blocks** on that flag until a tracker consumes it, and the old `skills1()` called `resetPositionRight()`/`Front()` mid-run — a 40 ms writer would overwrite a reset's `dx`/`dy` inside that window. | — | A second channel, `mcl_fix_*`. It also gives MCL a consumption receipt the shared flag could not (the reset clears it too). |
| 34 | MCL's own corrections return to it inside the odometry delta. Absorbed as motion, the filter posts a correction, sees the pose move, moves the whole cloud to match, and finds the same disagreement again — **the estimate slides indefinitely**. | — | The ledger: subtract `posted_*` exactly once, on the update after `mcl_fix_pending` clears. Never post while one is outstanding. |
| 35 | The sensors sit **below stack height**, so beams range on stacks and goals the four-plane field model has no representation for. A symmetric gate wide enough for honest corrections also admits stack readings; one tight enough to exclude stacks excludes honest corrections. | — | Exploit the asymmetry — *an obstruction can only shorten a reading* — with a tight short gate (8 in) and a loose long one (15 in), plus `mcl_max_range_in = 40` so beams cross little enough field to be blocked. |
| 36 | A pure Gaussian likelihood lets one surviving bad beam annihilate the cloud: a 20 in residual scores $e^{-200}$ for the **correct** particle as readily as a wrong one, destroying what the other three beams knew. | — | Gaussian **+ uniform floor** mixture. A hopeless beam costs every particle the same factor, which normalisation removes — the beam becomes uninformative rather than destructive. |
| 37 | Doing the sensor trig per particle. | 200 × 4 × (2 sin + 2 cos + acos) = **4000 transcendental calls per update** on a core already running eleven loops | Every particle shares the IMU heading (§14.3), so all of it hoists out of the loop: **20 calls per update**. What remains per particle is a ray-cast and an `exp`. |

### B.6 Path following

| # | Problem | Evidence | Fix |
| --- | --- | --- | --- |
| 38 | Re-deriving Ramsete in compass form risks a sign error that is stable one way and divergent the other. | *"passes a straight-line test and then leaves the field on the first curve"* | All of `path::` works in the math frame; conversion at the boundary via an involution. |
| 39 | `b` is a reciprocal length **squared**, and this project is in inches. | pasting WPILib's 2.0 makes the gain **1550× too large** | Documented in three places; the sweep grid is inches-native. |
| 40 | The same trap for LTV tolerances, one layer up. | pasting 0.0625 asks for 1/16 in of accuracy → **~40× too hot** | Defaults are WPILib's, **converted**. |
| 41 | $\omega = \kappa v$ with the **signed** $v$ inverts the steering feedforward on every reverse path. | *"the robot steering confidently the wrong way off the field"* | $\omega = \kappa\dot s$ with the unsigned speed, computed **before** $v$ is negated. |
| 42 | A profile ending at $v = 0$ leaves the controller with **zero gain** (Ramsete) or an **uncontrollable** lateral axis (LTV). | — | `path_v_end = 4.0` in/s + hand the last inch to a settling move. |
| 43 | A bare `sgn()` on the commanded turn rate chatters on a straight path. | *"a shimmy … the log shows a square wave"* | `softSgn` with the same bands the characterization used. |
| 44 | Differentiating the commanded $\omega$ for $\alpha$ feeds the controller's own noise back through $k_{A,\text{ang}}$. | — | Take $\alpha$ from the profile's own `w` column. |
| 45 | Battery compensation that scales down makes a freshly charged robot **slower** than a half-flat one. | — | `batt_comp_min = 1.0`. |
| 46 | The stall watchdog fires on corners the profile deliberately slowed. | — | Gated on `fabs(ref.v) > follow_stall_min_ref_v`. |
| 47 | Stacking the project's heading PID on top of the pose controller would be two controllers fighting one axis. | — | No heading PID inside `follow()`; `V_ang` occupies the log's `hout` column. |
| 48 | A 16 KB `Trajectory` on a VEX thread stack corrupts memory. | — | One file-static buffer + a `static_assert`; `float` fields halve it. |
| 49 | Interpolating two headings straddling ±π gives the direction **exactly opposite** the right one. | — | Interpolate through `wrapPi(θ − θ_prev)`. |
| 50 | A path ends up to one resolution short of its final waypoint, so `exit_radius` is measured from the wrong point. | — | Always emit a tail sample on the final waypoint (if > 0.25 resolution away). |
| 51 | `sin(e)/e` returns **NaN** at $e = 0$ — where a well-tracking robot spends nearly all its time. | — | Guarded `sinc`. |
| 52 | Value iteration diverges rather than returning something wrong at $v = 0$. | lateral error is formally uncontrollable at a standstill | Table starts at 2 in/s; below it $k_2$ **fades linearly to zero**. |

### B.7 The cascade lift

> **Rows 54–62, 64–66 and 69 are history rather than current design.** Their fixes were the encoder
> fusion and the bottom limit switch, and both are gone — the lidar's mount was rebuilt so the beam
> sees the lift through its whole travel, and the anti-backdrive string removed the re-spooling
> failure the switch was there to catch. They are kept because they record what the sensor and the
> mechanism actually did, which is what makes the current one-sensor design defensible. See §19.7.

| # | Problem | Evidence | Fix |
| --- | --- | --- | --- |
| 53 | The lidar reads ~9999 mm at the bottom, which looks like *very high*. | macros comparing raw mm `< 15` never ran their raise loop | Always read `cascade::height()`. |
| 54 | Above ~13 in the beam ranges on the cascade's own intermediate stage. | lidar moved **4.97 in while the encoder moved 8.6 in** — ratio 0.58, exactly half speed | `cascade_lidar_max_in = 13`; above it the reading is **wrong-by-half**, not wrong-by-a-bit. |
| 55 | A second object appears at a **fixed ~5.3 in**, and the sensor alternates between it and the lift, reporting **both as valid, det=1, no dropout**. | readings flipping **5.28 ↔ 25.08 every 50 ms while the lift sat still** | Four independent tests; the signal-strength one is the strongest because it does not depend on the height estimate. |
| 56 | `cascade_lidar_jump_in = 3.0` was too loose. | one 3.1 in false reading **captured the estimate** — from then on the wrong target was inside the gate and the real one outside | — |
| 57 | `cascade_lidar_jump_in = 1.5` was too tight. | good readings thrown away once the fused height was 2 in out; **a logged descent spent 11 s locked out** | Settled on 2.5, with the size filter as the real defence. |
| 58 | Any such gate would reject the truth forever if the **encoder** were the wrong one. | — | Resync: a disagreement persisting 3 s with mutually consistent readings re-anchors the encoder. *"The false target cannot fake this, because it keeps getting interrupted by the real one."* |
| 59 | A stale resync timer authorized a bad re-anchor. | put the fused height **3 in above the floor and let the string unspool** | Only the **jump** test advances the timer; every other rejection resets it. |
| 60 | Switching height sources at the band boundary **steps** the signal, and a step through `kd = 18` is a large spurious kick. | — | Encoders carry, lidar corrects an **offset** — continuous and monotonic through the handoff. |
| 61 | The fused height as a bottom stop. | read **0.43 in with the lift 4.96 in up**, stopping a descent four inches short | Limit switch. |
| 62 | The encoder floor reference drifts. | **five revolutions in a single cycle**, lift stopping 8.8 in high | Every landing re-establishes `rev_floor` at the switch's actuation point. |
| 63 | Motor-current slack detection. | **~0.45 A lowering the lift vs ~0.68 A holding station** — *less* current carrying the load | Removed; no threshold separates the two. Documented as a known coverage gap. |
| 64 | Landing at speed pushes past the switch, which re-**opens**; the bottom is lost and the next tick drives further past. **The overshoot feeds itself.** | lift free-falls ~16 in/s; motors measured 654 rpm vs 600 free | Latched landing + creep back up at 4 V until it re-closes. |
| 65 | A two-phase decelerating descent existed only because the stop was a guessed height. | — | Removed. Full volts to a **physical** switch — there is nothing to overshoot. |
| 66 | Ending a descent on the first switch close hands the motors back **during the window the overshoot happens in**. | — | `bottomSettled()` requires 250 ms of continuous closure. |
| 67 | `dropToPin` drove down and watched for the lidar height to stop changing. When the claw lands the lift stops but **the motors keep turning, paying string off the spool** — the one thing encoders cannot see. | — | Now an ordinary height move. |
| 68 | Two loops commanding the motors 10 ms apart made the lift stutter. | — | `isPidActive()` / `cancelMove()` protocol; the idle branch of `manualControl` is guarded. |
| 69 | The live `in/rev` estimator reported **4.368**. | it was dividing a 20 in false-target jump by a fraction of a revolution | Only trustworthy once false readings are rejected; now reports 1.441 up / 1.502 down → **1.47**. |

### B.8 Color sorting

| # | Problem | Evidence | Fix |
| --- | --- | --- | --- |
| 70 | The leading-end-only rule flipped every pin whose lead was not our colour, **including pins with no end of our colour at all**. | a yellow/red pin on blue alliance comes out non-blue either way → **~1 s spent to change nothing** | A policy **table** of pin type × sort mode. |
| 71 | A single hue sample at the join between two ends is close to a coin flip. | trace `MULTI-BAND` lines | `colorsort_confirm_ticks` consecutive agreeing samples per band. |
| 72 | A partial read is worse than no read — acting on one **turns correctly-oriented pins around**. | — | Type from the **set** of confirmed bands; `{R}` or `{B}` alone is proof the far end was missed → `Unknown` → pass through. |
| 73 | The flip always drove the piston to `false`. A second flip inside the watchdog window commanded a state it was **already in**: sequence ran, no stroke, piece unflipped. | **the trace caught exactly that, twice** | `setSwap(!swap_state)` — either stroke swaps — and `setSwap` reports whether the state changed (`NO CHANGE`). |
| 74 | The post-flip ignore flag was a bare `bool` cleared by the next detection, but a flipped piece **does not reliably come back at all** — so it sat armed and waved through an unrelated piece seconds later. | — | A **deadline** that expires on its own. |
| 75 | Three separate `10` literals for the sort loop, its timer, and the watchdog. | a loop that waited a different amount than it counted would make the time limit mean something other than ms | One `colorsort_tick_msec`. |
| 76 | `%f` in `printf` silently prints nothing without the `-u_printf_float` link flag. | — | Every trace value is an integer. |

### B.9 Application layer

| # | Problem | Fix |
| --- | --- | --- |
| 77 | `telemetry::startDebugScreen()` blocked forever, so pre-auton never returned and the competition tasks never started. | It spawns a thread and returns. |
| 78 | `while(1)` with no `wait()` in `macros.cpp` pinned a task at 100% CPU and starved the other driver threads. | Every loop waits `button_poll_msec`. |
| 79 | `claw::up()`/`down()` were **inverted** relative to `positionControl()`, so an auton's `claw::up()` was silently undone the moment the driver thread ran. | One polarity convention, documented in `devices.h`. |
| 80 | The claw's auto-latching hood moved on its own mid-match and depended on a `cascade::isIntaking()` that no longer exists. | Explicit B button. |
| 81 | `correctHeading()` was documented and flagged but **nothing ever spawned the thread** — it was dead code. | Started by `runAutonomous()`. *"If autons behave differently now than they used to, set `heading_correction` false to get the old behavior back."* |
| 82 | A load left armed into driver control re-commands the roller against `manualControl()` every tick. | `if (running) break` in `loadTask`. |
| 83 | The selector's sort screen could offer a colour a pin does not have, producing a cell the sorter must reject. | Choices derived from `colorsort::pinHasEnd()`. |
| 84 | Scoring a move "until the PID says arrived" folds the arrival criteria into the measurement — a config that quits early through the big-tolerance path scores well **for exactly the wrong reason**. | Fixed ITAE window with a tail term charging the leftover error. |
| 85 | A tuner that scores `rms_cross` rewards a robot that crawls. | Trials over 1.4× profiled time are rejected outright. |
| 86 | A tuner that reports any improvement reports noise. | Measure the noise floor from identical runs first; accept only `score < best − noise`. |
| 87 | Odometry drift makes late trials incomparable with early ones, and it cannot be corrected after the fact. | Drift check every 6 trials; **stop and report what was confirmed while the basis was good.** |
| 88 | A heading tune on a drive that starts square gives the loop nothing to reject — every candidate scores the same near-zero number. | The trial deliberately starts 5° off-heading and restores `correct_angle`. |
| 89 | Cascade moves are non-blocking and overlap drive moves, so a single global `MoveStats` would have them overwriting each other. | The cascade trial samples `cascade::height()` itself. |
| 90 | The per-tick CSV costs enough loop time to move the derivative term — the very thing being searched. | Scoring runs independently of `motion_log`; tuners force it off. |

---

## Appendix C — known issues and documentation drift

### C.1 Acknowledged in the code

| Item | Location | Status |
| --- | --- | --- |
| **`trackYOdomWheel` has `sin`/`cos` swapped** — pose mirrored about the 45° line | `motion/odometry.cpp:388–408` | Documented, deliberately not fixed. **Dormant**: needs `using_vertical_tracker && !using_horizontal_tracker`, and both are `true`. **Fix before ever setting `using_horizontal_tracker = false`.** |
| **`classifyHue()` has no wrap handling** — reds wrap through zero, so hue 357 lands in the Blue branch | `subsystems/colorsort.cpp:218` | Documented in `tuning.cpp` and in the monitor trace legend. Not fixed. |
| **A binding cascade stage partway down is not detected** | `subsystems/cascade.cpp`, the removal note | Known coverage gap left by removing slack detection. The lidar *can* see it — the height stops changing while a down command is held — but nothing acts on that yet. |
| **`correctHeading()`'s thread does not come back** once `heading_correction` goes false | `motion/turn.cpp`, `tuner/pidtune.cpp:428` | Documented. Harmless for a debug routine that ends the autonomous period. |
| **The wall reset's ray-cast reads the pose it is correcting** | `motion/wall-reset.cpp:80–86` | Documented; the corner margin is sized to accommodate it. **MCL removes this from the likelihood** (it ray-casts per particle) but its *gates* still read the pose — same justification, §14.7. |
| **MCL cannot recover from a large error while its beams are blocked** | §14.15 | By construction, not a defect: the 8 in short gate rejects blocked beams, but it also rejects *honest* ones once the pose is more than 8 in wrong, so recovery needs at least one clear sensor. The wall resets, which any routine running MCL should keep, are the backstop. |
| **MCL does not estimate heading, and cannot tell heading error from position error** | `motion/mcl.h`, §14.3 | Deliberate scope cut. A drifted IMU produces a *confidently wrong* estimate: at 40 in, 1° is worth 0.7 in of predicted range. Heading particles are the stated v2. |
| **The lift has no height feedback above ~3 in** | `subsystems/cascade.h`, §19.2 | By design, given where the lidar is mounted. Above the band autons drive it on **durations** (`moveFor`), repeatable at the two ends and drifting in the middle as the battery sags. The sensor's remaining job is ending descents on the floor. |
| **`drive_kS/kV/kA` are placeholders**, computed from gearing rather than measured | `tuning.cpp:621–636` | **`tuner::characterize()` has not been run and pasted in.** This is the single highest-value outstanding task — every follower doc says "fix the feedforward first". |
| **MCL has never been run on the robot** | §14 | Written and verified against an off-board port of its own algorithm (§14.15); the shadow-mode sequence has **not** been executed on hardware. Treat the tuning defaults as starting points, and do not run it with `mcl_gain > 0` until step 4 of that sequence passes. |
| **MCL's sensor mounting offsets are unverified, and it is far more sensitive to them than the wall resets** | `tuning.cpp:125–135` | `front_sensor_offsetX = 6.5` and `back_sensor_offsetX = 5.25` place *both* sensors well to the **right** of centre, which is worth confirming against the actual robot. A reset fires a handful of times a run; MCL applies the same error 25 times a second and converges the pose onto it. |
| **The minimap previews are hand-maintained sketches** — nothing checks `previews[]` against the routines it depicts | `selector.cpp`, §22.6 | Documented at the table: *"When a routine changes shape, update its list here."* A stale preview draws a confidently wrong route. |
| **The DEVICES tab duplicates the port map** — `motor_rows[]` / `sensor_rows[]` repeat the ports from `config/devices.cpp` | `selector.cpp`, §22.7 | Documented at the tables: a port moved in `devices.cpp` must be moved here too, or the screen labels the wrong port. The device *pointers* stay correct either way; only the printed numbers can drift. |

### C.2 Not acknowledged in the code

**The two drive-encoder trackers appear to have a sign error in the left-wheel arc term.**
Both `trackNoOdomWheel` and `trackXOdomWheel` compute:

```cpp
double delta_local_y_left_in  = sin_multiplier * (delta_left_in  / delta_heading_rad + distance_between_wheels / 2.0);
double delta_local_y_right_in = sin_multiplier * (delta_right_in / delta_heading_rad + distance_between_wheels / 2.0);
```

Using the derivation in §5.1, with the ICR at signed lateral distance $R$ to the robot's right and
clockwise-positive heading, the two wheels sit at $R + W/2$ (left) and $R - W/2$ (right) from the
ICR, so

$$
R = \frac{\Delta d_L}{\Delta\theta} - \frac{W}{2} = \frac{\Delta d_R}{\Delta\theta} + \frac{W}{2}
$$

The **right**-wheel form matches the code; the **left**-wheel form should be a minus. The
consequence is a phantom forward step on any rotation. Checking with a pure spin in place
($\Delta d_L = +\tfrac{W}{2}\Delta\theta$, $\Delta d_R = -\tfrac{W}{2}\Delta\theta$):

$$
\text{as written: } \frac{1}{2}\left[2\sin\!\tfrac{\Delta\theta}{2}\cdot W + 0\right]
= W\sin\!\tfrac{\Delta\theta}{2} \approx \frac{W}{2}\Delta\theta
\qquad\text{vs. the correct }0
$$

Over a 90° turn that is $5.625 \times 1.571 = 8.8$ in of phantom translation.

**Both trackers are dormant** — `trackXYOdomWheel` runs — so this does not affect the robot as
configured. It should be corrected alongside the `trackYOdomWheel` bug if either drive-encoder
tracker is ever enabled. (Note the numerical coincidence with entry B.3 #12, which attributed
8.7 in of phantom travel over a 95° turn to a *different* `fabs()` bug in `driveTo`; the two are
independent and would compound.)

### C.3 Stale documentation

| Document | Claim | Reality |
| --- | --- | --- |
| `docs/pid-tuning.md` §2 | *"There is no `dt`. The derivative is `kd * (error - previous_error)` — a raw per-tick difference"* | **Superseded.** The PID measures its real interval and normalizes to `pid_nominal_tick_s`, and the derivative is taken on the **measurement**, not the error (§6.2, §6.4). The *conclusion* about gain magnitudes ("`kd` values look enormous, `ki` values look tiny — do not fix this") is still correct. |
| `docs/pid-tuning.md` §2 | *"`setIntegralMax(0)` means no limit, not no integral"* | **Inverted.** 0 now means **no integral at all** (§6.6). |
| `docs/curve-circle.md` | *"implemented in `src/motor-control.cpp`"* | That file is deleted; `curveCircle` lives in `custom/src/motion/curve.cpp`. |
| `custom/include/autons.h` | *"`awpAuto` — starts at (12, −60) facing 180"* | The implementation seeds `setPos(60, 4, 90)`. |
| `custom/src/config/tuning.cpp` | comment block listing the routine table | Duplicated from `autons.cpp`; a second copy that can drift. |
| **this document** | §16–18 describe the follower as `ramsete.cpp` / `ltv.cpp` only | `custom/src/path/follower.cpp` and `follower.h` exist and are built (the makefile globs), but predate no section here and are **undocumented**. They were also missing from the `.v5code` manifest until the MCL change added them. |

### C.4 Competition checklist

Derived from the warnings scattered through the code:

- [ ] **`debug = false`** — otherwise the selector is skipped and the defaults run
- [ ] **`motion_log = false`** — costs 150 ms per settling move plus print time
- [ ] **`colorsort_log = false`** — no reason to spend serial bandwidth in a match
- [ ] **`mcl_log = false`** — same, and it prints every 40 ms for the whole skills run
- [ ] **`mcl_gain`** — `0` leaves MCL in shadow mode (reports, never corrects). Set it to `0.2`
      only once the §14.15 sequence has passed on the actual robot; leaving it at 0 is the safe
      state and costs nothing but the correction
- [ ] **The lift must be resting on the floor at power-on** — this is the only time its zero is set
- [ ] Battery charged above ~12.5 V — a pack at 11 V makes a well-tuned robot look under-tuned
- [ ] `default_routine` / `default_alliance` set to something safe, in case nobody taps the screen
- [ ] Sort-policy edits made on the brain are **RAM only** — copy anything worth keeping back into
      `tuning.cpp`

---

## Appendix D — glossary

| Term | Meaning in this codebase |
| --- | --- |
| **Boomerang** | A move that arrives at a coordinate *on a commanded heading*, by chasing a carrot point that slides onto the target as the robot closes. |
| **Bryson's rule** | Choosing LQR weights as the reciprocal of the square of a maximum acceptable value, so each weight is a *tolerance* in its own unit. |
| **Carrot** | A virtual point behind the target along the approach direction that the robot steers toward; it converges onto the target. |
| **Chaining** (`exit = false`) | Ending a move without settling, handing over to the next one mid-motion. Relies on `prev_left_output`/`prev_right_output` persisting across calls. |
| **Compass frame** | The project's convention: degrees, $0 = +Y$, clockwise positive. Everything outside `path::`. |
| **Cross-track error** | Geometric distance from the path (not from the time-indexed reference point). |
| **DARE** | Discrete Algebraic Riccati Equation — the fixed-point equation an LQR gain solves. |
| **Derivative on measurement** | Differentiating the sensor reading rather than the error, so a target step contributes nothing. |
| **Feedforward** | Predicting the volts a planned motion needs ($k_S/k_V/k_A$) instead of waiting for error and reacting. |
| **ITAE** | Integral of Time × Absolute Error, $\int t\lvert e\rvert\,\mathrm{d}t$ — the automated PID tuner's score. |
| **Importance weight** | How well a particle explains the current sensor readings; the sampled stand-in for the measurement likelihood $p(\mathbf{z}\mid\mathbf{x})$. |
| **Kidnapped robot** | The pose being wrong by more than the particle cloud covers — typically the robot being shoved or lifted. Requires an explicit recovery path; see the lost-cloud detector, §14.10. |
| **Knee** | A kink in the voltage–speed curve. The previous drive had one where its geared-up green motors began back-driving as a brake; the all-blue rebuild should not. |
| **LTV** | Linear Time-Varying — the default pose controller; an LQR solved per reference speed. |
| **Lidar inches** | The cascade height sensor's own scale, which every lift height in the code is written in. It measures the **second moving stage** of the telescopic lift, so it is proportional to the claw's height rather than equal to it — see §19.1. |
| **Math frame** | Radians, $0 = +X$, counter-clockwise positive. Everything inside `path::`. |
| **MCL** | Monte Carlo Localization — the $(x,y)$ particle filter of §14. Skills runs only. |
| **$N_{\text{eff}}$** | Effective sample size, $1/\sum_i (w^{[i]})^2$. Near $N$ = healthy cloud, near 1 = collapsed onto one particle. The resample trigger, and the `n` of `n/b` on the DEBUG tab. |
| **Noise floor** | The spread of scores across identical repeated runs; nothing smaller than it is ever accepted as an improvement. |
| **Particle** | One candidate position, plus a weight saying how plausible it currently looks. 200 of them approximate the pose posterior. |
| **Overturn** | Reducing the drive term so the heading correction survives the output clamp intact. |
| **Ramsete** | A nonlinear Lyapunov-based trajectory tracking controller; the rollback alternative to LTV. |
| **Re-seat** | The lift creeping back up at 4 V to re-close a limit switch it overshot past. |
| **Resampling** | Replacing a weighted particle set with an unweighted one drawn from it, so particles concentrate where the posterior has mass. Done low-variance (systematic), and only when $N_{\text{eff}}$ says the cloud has degenerated. |
| **Shadow mode** | `mcl_gain = 0`: MCL runs and reports but never touches the pose. The way it is validated before being trusted. |
| **Sample** | One point on a finished trajectory: pose, curvature, speed, turn rate, acceleration, timestamp. |
| **Slew** | The per-tick limit on how fast a commanded voltage may change. |
| **`softSgn`** | A sign function ramped linearly through zero, so the $k_S$ term does not chatter. |
| **Stall watchdog** | Gives up on a move that has been commanding real voltage without the pose changing. |
| **Wall reset** | Snapping one axis of the pose off a field wall using a distance sensor, with the beam ray-cast and every reading gated. |
| **Waypoint** | An input to the trajectory generator: position, heading (compass), optional tangent length. |

---

*End of document.*
