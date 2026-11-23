# Retuning the PIDs

Everything you change lives in [custom/src/config/tuning.cpp](../custom/src/config/tuning.cpp).
You should never have to open an implementation file to tune the robot — this
guide only points at implementation to explain *why* a knob behaves the way it
does.

There are four loops:

| Loop | Gains | Error is | Output is | Where it runs |
| --- | --- | --- | --- | --- |
| Drive straight | `distance_kp/ki/kd` | inches | volts | `driveTo`, `moveToPoint`, `boomerang`, `curveCircle` (arc length) |
| ↳ point-move D | `point_distance_kd` | inches | volts | `moveToPoint` and `boomerang` use this **instead of** `distance_kd` |
| Turn in place | `turn_kp/ki/kd` | degrees | volts | `turnToAngle`, `swing` |
| Heading hold | `heading_correction_kp/ki/kd` | degrees | volts, added to one side and subtracted from the other | inside every straight move, and inside `curveCircle` |
| Cascade height | `cascade_kp/ki/kd`, `cascade_kf` | inches | volts | [subsystems/cascade.cpp](../custom/src/subsystems/cascade.cpp) — **off unless `cascade_pid_moves`** |

`curveCircle` has no gains of its own — it runs the drive-straight loop against
arc length and the heading-hold loop against where along the arc it should be
pointing. Its geometry and sign conventions are in
[curve-circle.md](curve-circle.md).

**Trajectory following is not on this list.** `path::follow()` uses none of
these gains — it runs a feedforward plus a pose controller (LTV or Ramsete) and
is tuned entirely separately. See [ltv-tuning.md](ltv-tuning.md), which also
covers the automated tuner for it.

---

## 1. Before you change a single number

- **Charge the battery.** Tune above ~12.5 V and keep it there. A pack at 11 V
  makes a well-tuned robot look under-tuned, and you will chase it with gains
  that then overshoot on a fresh battery.
- **Tune on the surface you compete on.** Foam tiles vs. carpet is easily a 30%
  difference in `distance_kp`.
- **One gain at a time**, and write down the value you started from. Two changes
  at once and you cannot tell which one helped.
- **Three runs per value.** A single good run is luck; PID tuning is about the
  worst of three, not the best of three.
- The tuning routines **Tune: Drive** and **Tune: Turn** are off the selector
  screen since 2026-11-16 (its ten cells are match routines). Set
  `default_routine` in `config/tuning.cpp` to `Routine::TuneDrive` /
  `Routine::TuneTurn`, and don't tap a routine on the selector.

---

## 2. How *this* PID class behaves

Read this once. Half of "the PID is being weird" is one of these five things.
Source: [src/pid.cpp](../src/pid.cpp).

**1. There is no `dt`.** The derivative is `kd * (error - previous_error)` — a
raw per-tick difference, not a rate — and the integral is a plain sum of errors,
not an integral over time. Every loop ticks at 10 ms, so this is only a scale
factor, but it has two consequences:

- `kd` values look enormous compared to other teams' code (8, 18) and `ki` values
  look tiny (0.02–0.05). That is expected. Do not "fix" it.
- Anything that makes a loop tick slower jitters the D term. This is why the
  turn loop only draws its graph every third iteration.

**2. `setIntegralMax(0)` means *no limit*, not *no integral*.** The clamp is
skipped when the max is 0 (`integral_max != 0` guards it). Same trap with
`setIntegralRange(0)`: it means the integral accumulates at *every* error, not
that it never does.

**3. The integral is thrown away constantly, on purpose.** `sum_error` resets to
zero whenever the error is outside `integral_range`, whenever the error changes
sign (overshoot), and whenever the error is inside `small_error_tolerance`. So
the integral only ever does anything in the band between "arrived" and
"integral_range" — it exists to break a stall near the target, nothing else.

**4. Arrival is two independent stopwatches.** The move finishes if *either*:
error ≤ `small_error_tolerance` **and** |derivative| ≤ `derivative_tolerance` for
`small_error_duration` ms, **or** error ≤ `big_error_tolerance` (with the same
derivative condition) for `big_error_duration` ms. The second one is the "close
enough, stop fighting" escape hatch. Note the derivative condition is on the
*scaled* derivative (`kd *` the difference), so **changing `kd` changes what
counts as arrived** — if raising `kd` makes moves start timing out instead of
finishing, that is why.

**5. `arrived` latches.** A `PID` object never un-arrives, which is why every
cascade move constructs a fresh one instead of calling `setTarget` on the old.

---

## 3. The order to tune in (any loop)

Always **P → D → I**, and usually you never get to I.

1. **Start from `kd = 0`, `ki = 0`.** Yes, even if the current values look fine.
   You are tuning P against a known-empty D.
2. **Raise `kp`** until the robot reaches the target briskly and overshoots a
   *little* — one visible overshoot, maybe a small oscillation. Steps of about
   +50% when it is clearly too slow, +20% once you are close. If it oscillates
   forever, come back down ~25%.
3. **Add `kd`** to kill that overshoot. Start around `5 * kp` for this codebase
   (remember: no `dt`) and step up until the approach is smooth. Too much `kd`
   shows up as buzzing/chattering near the target — the D term is amplifying
   sensor noise — or as a move that creeps in slowly and times out.
4. **Only then consider `ki`**, and only for one specific symptom: the robot
   consistently stops *short* and just sits there. Start at 0.02 and go up in
   0.01 steps. If instead the robot overshoots and comes back, that is not an
   integral problem.
5. **Re-check the tolerances** if arrivals feel wrong — a move that "never
   finishes" is usually a tolerance/derivative-tolerance problem, not a gain
   problem (see §2.4).

**Symptom → knob**

| What you see | What to change |
| --- | --- |
| Slow, sluggish, never quite gets there | `kp` up |
| Overshoots, then comes back and settles | `kd` up |
| Oscillates around the target forever | `kp` down (then `kd` up) |
| Buzzes / chatters when it is nearly there | `kd` down |
| Stops short every single time, sits still | `ki` up (or `cascade_kf` on the lift) |
| Reaches the target but the routine hangs until timeout | tolerances too tight, or `kd` too high (§2.4) |
| Fine at low speed, wild at high speed | `kd` up, or lower `max_slew_*` |

---

## 4. Drive straight — `distance_kp/ki/kd`

Test: **Tune: Drive** (`calibratePID(1)`), which runs `driveTo(48, 5000)` and
prints the pose. It resets the pose and the drive encoders first, so a clean run
prints ≈ `(0, 48, 0)`.

Tune in this order:

1. **Geometry before gains.** If 48" of commanded travel is consistently 46" or
   50", that is `wheel_distance_in`, not `distance_kp`. Fix it first — a gain
   cannot correct a scale error, it will just fight it. Same for
   `distance_between_wheels` on turns, and the tracker diameters for odometry.
2. `distance_kp` per §3. Overshoot on a 48" drive is obvious; watch for the
   robot rocking back after it stops.
3. `distance_kd` — this is the one that stops a heavy robot from lunging past.
4. Leave `distance_ki` at 0 unless the robot parks 1–2" short every time.
5. Re-test at 12" *and* 48". A `kp` tuned only on long moves is usually too weak
   for short ones.
6. **`point_distance_kd` is separate and starts low.** `moveToPoint` and
   `boomerang` substitute it for `distance_kd`. They spent a long time with no
   derivative at all — they drove the loop with a constant `0` as the
   measurement, and `pid.cpp` differentiates the measurement, so `distance_kd`
   evaluated to zero volts in both. Now that it is wired up, tune it on its own
   against a point move rather than inheriting the `driveTo` number: raise it
   until the approach stops overshooting the point, stop before the last few
   inches get buzzy.

Two things that are not gains but look like them:

- `max_slew_accel_*` / `max_slew_decel_*` cap how fast the output may change per
  10 ms tick. If the wheels slip on launch, lower the accel slew before touching
  `kp`.
- `min_output` is the voltage floor used while *chaining* moves. If a chained
  move stalls between segments, raise it.

## 5. Turn — `turn_kp/ki/kd`

Test: **Tune: Turn** (`calibratePID(2)`). The live green/red graph on the brain
screen is the actual tuning tool — the red trace is heading vs. time, and you are
looking for it to meet the green target line without crossing it more than once.

- The arrival threshold is 1° with a derivative tolerance of 4.5 (see
  `turnToAngle`), so a turn that ends 1° off is *correct* behavior, not a tuning
  failure.
- `turn_ki` is genuinely useful here (it is 0.02 today) because a turn that ends
  half a degree short has almost no P term left to finish it. `integral_range` is
  3°, so it only acts inside the last few degrees.
- Test 90°, 180°, and 45°. Small turns are where a too-high `kp` shows up as
  oscillation.
- If turns are consistently off by a *percentage* (90° commanded, 85° every
  time), that is `distance_between_wheels` or a drifting inertial — recalibrate
  the inertial and re-measure the track width first.

## 6. Heading hold — `heading_correction_kp/ki/kd`

This one runs *inside* straight moves, so tune it last, after the drive PID.

- Symptom of too low: the robot arcs during a long `driveTo`.
- Symptom of too high: the robot visibly weaves/snakes down the field, or shakes
  while sitting still with `heading_correction = true`.
- Its tolerances are all set to 0 on purpose — it never "arrives", it just keeps
  correcting for as long as the move lasts. Don't try to tune it by watching for
  an exit.

---

## 7. Cascade lift — times, not gains

> **Historical (2026-09-22 rebuild).** The lidar cascade this section describes is gone; the lift is
> now a winch rotation sensor and 12 V moves with no gains at all (`subsystems/cascade.h`). Kept for
> the record; `TuneCascade` and `TunePidCascade` no longer exist.

> **The lift is not on a controller at all.** The lidar can only see it for the
> first ~3 in of travel, so above that there is no height to close a loop
> around. Autons drive it with **`cascade::moveFor(msec)`** — positive up,
> negative down, full speed — and the only thing to tune is the duration.
> **§7b is the whole of it.** §7c covers the PID, which is still in the file
> behind `cascade_pid_moves` and only means anything near the floor.

### 7a. One sensor, and what that means

The lift has **one** sensor: `cascade_height_sensor`, an upward-facing lidar,
read straight. No encoder behind it, no limit switch under it — both used to
exist and both are gone (§19.7 of [overview.md](overview.md) has the record).

**And it is a bottom detector, not a height signal.** Where it ended up mounted
the beam loses the lift after about three inches of travel. Inside that band the
reading is good and answers the one question worth asking — *is the lift on the
floor* — and above it the sensor reports nothing and `sensorValid()` goes false.
That is normal, not a fault, and nothing in the code treats it as one.

**The beam is aimed at the second moving stage** of the telescopic lift
(stationary section, then three moving stages). A reading is that stage's
travel, not the claw's height — proportional to it, but not equal. Every auton
target and every constant here is already in the sensor's units, so nothing
converts, and nothing should start to.

To go between the two by hand:

```
claw height (real in)  ~=  1.5 * lidar + 1.3
lidar reading          ~=  (claw height - 1.3) / 1.5
```

Measured: **the claw at 38 in reads 24.5**. The 1.5 is the stage ratio, the 1.3
is the sensor's offset at the bottom. So a `moveTo(15)` puts the claw near
24 in, and `moveTo(25)` near 39 in.

What that buys: an absolute measurement, no zero to establish at power-on, and
nothing that drifts. **What it costs: a dropout is not a degraded height, it is
no height at all.**

| on the debug screen | what it means |
| --- | --- |
| `Sens: SEES` | the lift is inside the sensor's range — i.e. near the floor |
| `Sens: -` | out of range. **Normal for most of the travel** |
| `Lift: -- (up)` | same thing: there is no height to show up there |
| `Btm: BOTTOM` | on the floor. Down commands refused, and a timed descent ends here |
| `Tgt: TIMED` | a `moveFor()` is running, which has no height target |

Heights are in **lidar inches**, which is not a tape held against the claw —
see above, and note the sensor also reads ~1.3 in low (0 with the lift about
1.3 in up, saturating at 0.04 for the first ~0.7 in). That offset is part of the
scale. Every auton height was written in it, so leave it alone.

**The check that matters, and it takes one minute.** Turn on `debug`, run the
lift up and down on L1/L2, and watch the debug screen:

1. `Lift` reads ~0 with the cascade on the floor, and `Btm` shows `BOTTOM`.
2. Raise it: `Sens` goes `-` a few inches up. That is the range, and it is fine.
3. **Lower it: `Btm` comes back on, every time.**

(3) is the one that matters. It is the only thing stopping a timed descent, so a
landing that does not set `BOTTOM` means the next descent runs its full duration
with the lift already on the floor. If it is unreliable, raise
`cascade_bottom_stop_in` — the reading at the moment of landing is what it has to
sit above.

Note where `Sens` drops out while you are there: that is `cascade_lidar_max_in`
(3.0), and it should sit a little **below** the real edge so a marginal reading
at the limit of the beam's reach is never mistaken for the floor.

Also measure **`cascade_pin_height_in`** once: raise the lift until the claw
sits on the pin and read `Lift` off the screen.

### 7b. Tuning a timed lift

There is one knob per call — the duration — and two globals under it:

| knob | default | what it does |
| --- | ---: | --- |
| `cascade_move_volts` | 12 V | default speed. `moveFor(ms, volts)` overrides it per call |
| `cascade_bottom_stop_in` | 0.75 in | the floor: down commands refused at or below it, and where a timed descent ends |

```cpp
cascade::moveFor(2500);       // up, 2.5 s, full speed (12 V)
cascade::moveFor(-1200);      // down, 1.2 s — or until it lands, whichever first
cascade::moveFor(800, 6);     // up, 0.8 s at 6 V — a gentle set-down
```

**Speed is in volts, 0–12, and defaults to full.** Turning it down for one call
is how you make one move gentle; lowering `cascade_move_volts` slows *every*
move that doesn't name a speed. To convert a percentage: volts = % × 12 / 100
(50% → 6, 75% → 9).

**Time the raises; be generous with the descents.** A descent ends on the floor,
so over-running one costs nothing — that is why every descent in `skills` is
`-1000` and nobody has to measure it. A raise has nothing to end it but the
clock, so its number is the number that decides where the lift stops.

**Both ends are repeatable; the middle is not.** Over-run a descent and the lift
sits on the floor. Over-run a raise and it sits against the hard stop. Either
way the next cycle starts from a known place, and that is what keeps a timed
lift honest across a match. A stop *part-way* — setting a goal down on a stack —
is the one that drifts as the battery sags, so:

- prefer to end each cycle at an end,
- give a deliberate stall into the hard stop a lower voltage (`moveFor(t, 5)`),
  since 12 V into a stop just heats the motors,
- re-time any mid-travel stop that starts landing wrong late in a match.

**Where the drift comes from**, worst first: battery voltage (a raise is slower
on a flat pack), load in the claw, and direction (down is gravity-assisted and
covers more ground per second than up).

### 7c. The gains — only with `cascade_pid_moves` set

Everything below applies once `cascade_pid_moves = true` in `tuning.cpp`. The
PID closes on the same lidar height; only the control law changes.

1. `cascade_kd = 0`, `cascade_ki = 0`, `cascade_kf = 0`. Raise `cascade_kp`
   until a `moveTo(28)` gets up there briskly with at most one small overshoot.
   Because of gravity, the honest test is the *up*-move; a down-move will look
   fast at any `kp`.
2. Add `cascade_kd` (start ~`5 * kp`) until the overshoot damps. Jitter here is
   the D term amplifying sensor noise — back it off.
3. **Now `cascade_kf`, before `ki`.** This is a constant voltage added to every
   output to hold the lift's weight. If up-moves settle short, `kf` is the right
   fix and the integral is the wrong one: `kf` responds instantly and does not
   have to be built up out of accumulated error. Raise it until the lift roughly
   holds its height with no error. The current 1.0 V is a starting point; the
   real holding voltage grows with extension (~2.7 V low, ~6+ V near the top),
   which is what the integral is left to cover.
4. `cascade_ki` last, for the residual. It is allowed to wind up to 8 V and only
   accumulates inside 5" of error (`cascade_integral_max_volts` /
   `cascade_integral_range_in`), because that is the up-move stall zone.

`TuneCascade` on the selector automates the search. It refuses to run if
`cascade_pid_moves` is false, if `pidtune_cascade_low_in` is low enough to end
on the bottom stop (it would score the floor, not the gains), or if
`pidtune_cascade_high_in` reaches `cascade_lidar_max_in`, where readings are
thrown out as implausible.

### 7d. Feel knobs for the driver (not gains)

The driver's bumpers are **12 V in both directions, always**, and that is not a
tunable — `MANUAL_VOLTS` in `cascade.cpp`. `cascade_manual_volts` was removed
rather than left at 12: there is nothing to ramp toward in either direction, so
all a knob could do is quietly slow the driver's lift for a match. The per-move
speed on `moveTo()` is for autons and never touches the bumpers.

- L2 is deliberately **unbounded**: `cascade_max_height_in` is a ceiling on
  commanded moves only, and a manual raise is never blocked at any height.
- L1 stops at `cascade_bottom_stop_in`, the same place `moveTo(0)` does.
- `cascade_raw_mode` sends both bumpers straight to the motors with the bottom
  stop and the sensor check off. It is the match-day answer to a dead lidar, and
  in it **the driver is the bottom stop.**

---

## 8. When it still will not tune

Check these before adding another decimal place to a gain:

- **Battery.** Again. Most "it changed overnight" is the pack.
- **Mechanical.** Backlash, a loose spool, a dragging chain — a PID will chase
  slop forever and no gain fixes it.
- **Sensors.** Is the inertial drifting when the robot sits still? Does `Lift`
  read 0.00 with the cascade on the floor? Tune the sensor, not the gain.
- **Scale factors.** `wheel_distance_in`, `distance_between_wheels`, tracker
  diameters. A wrong scale is a fixed percentage error that
  looks exactly like a badly tuned P term but cannot be fixed by one.
- **Loop rate.** Anything blocking a control thread (a screen redraw, a `printf`
  per tick) skews the dt-less D term.
