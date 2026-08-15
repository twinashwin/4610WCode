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
| Cascade height | `cascade_kp/ki/kd`, `cascade_kf` | inches | volts | [subsystems/cascade.cpp](../custom/src/subsystems/cascade.cpp) |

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
- The tuning routines are on the selector screen: **Tune: Drive**, **Tune:
  Turn**, **Tune: Lift**. With `debug = true` the selector is skipped, so set
  `default_routine` to the one you want, or set `debug = false` and tap it.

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

## 7. Cascade lift — `cascade_kp/ki/kd`, `cascade_kf`, `cascade_in_per_rev`

The lift runs on **both** sensors, because neither is good everywhere:

| | Good for | Blind / wrong |
| --- | --- | --- |
| **Lidar** | absolute height, no drift ever | below ~3" (claw inside its minimum range); near full extension (the cascade bends and the beam wanders off target) |
| **Encoders** | never blind, never drop out | relative — the zero comes from pre-auton and drifts on any slip |

The **encoders carry** the height and the **lidar re-anchors** them whenever its
reading falls inside `cascade_lidar_min_in .. cascade_lidar_max_in`. Outside
that band the lift is dead-reckoned until it comes back into it. Heights are in
**lidar inches** — the scale the auton numbers were always written against, and
*not* what a tape measure reads.

**The beam gets blocked by the lift itself.** Above ~13.5" the cascade's own
intermediate stage rises into the beam path and the sensor starts ranging on
*that* — reported as perfectly valid, at a plausible height, moving at **half**
the right speed. Measured: over one stretch the lidar moved 4.97" while the
encoder moved 8.6" of lift, a ratio of 0.58. The sensor never drops out doing
this (`drops=0` across two full captures), so nothing about validity catches it.

Three independent checks reject it, and all three earned their place:

| Check | Constant | Catches it by |
|---|---|---|
| Height band | `cascade_lidar_max_in` = 13 | staying out of the region entirely |
| Signal strength | `cascade_lidar_min_size` = 35 | real target returns 47–62, the stage 3–23 |
| Agreement with the encoder | `LIDAR_JUMP_IN` = 1.5 | the lift can't teleport between ticks |

The jump gate alone was tried at 3" and **failed**: one false reading 3.1" off
slipped through, dragged the offset 3" toward the wrong target, and from there
the wrong target was inside the gate and the right one outside it. The rest of
that run used a corrupted offset, and the bottom stop fired 3.4" early, leaving
the lift hanging in the air with L1 dead. Hence a tight gate *plus* two checks
that don't depend on the height estimate being right.

`rej` in the log counts everything thrown out — expect it to climb whenever the
lift is above the band. If the *encoder* is the wrong one (slipped string, bad
zero), a disagreement persisting 3 s with self-consistent readings re-anchors
anyway; the false target can't fake that, since the real one keeps interrupting
it.

Test: **Tune: Lift** (`calibratePID(3)`). It runs up 6", down 2", relative +3",
up to 28", then home to 0, streaming a line per 50 ms to the console:

```
up 6 t=350 tgt=6.00 ht=4.82 err=1.18 out=5.30 lidar=4.79 rev=3.19 src=LIDAR
```

The lift is not like the drive: **gravity is always pulling one way**, so up-moves
and down-moves behave differently with the same gains. Tune the up-move first,
then check that down-moves are not slamming.

**Before anything else: power on with the lift resting on the floor.** Pre-auton
is inside the lidar's bottom blind zone, so `cascade::zeroHeight()` is the only
thing that can seed the encoder there. Unlike the encoder-only build, a bad zero
is no longer permanent — the lidar corrects it on the first pass through its
band — but the bottom stop is wrong until it does.

### 7a. Calibrate `cascade_in_per_rev` first

It converts motor revolutions into **lidar** inches. Get it right and the
handoff between sensors is invisible; get it wrong and the height steps every
time the lift crosses the ceiling, which `cascade_kd = 18` turns into a kick.

1. Power on with the lift on the floor.
2. Raise and lower the lift a few times through the middle of the range — inside
   the lidar's band, where the measurement is taken.
3. Read **in/rev** on the debug screen and copy it into `tuning.cpp`. It is
   computed live (lidar inches travelled ÷ motor revolutions turned) and does
   **not** depend on the current value, so it stays honest while that value is
   wrong.

Currently **1.47**, measured off two clean stretches of a logged run (1.441
climbing, 1.502 descending). The tape says 1.525 over the full travel, so lidar
inches and real inches agree to within a few percent — the 4.368 the estimator
once reported was the false target above, dividing a 20" jump by a fraction of a
revolution. Only trust `in/rev` now that those readings are gated out.

Then set the band:

- **`cascade_lidar_max_in`** — raise the lift slowly and watch `Src` and `Valid`.
  Take whichever comes first: the reading where dropouts start, or ~30 real
  inches converted through the scale you just measured.
- **`cascade_lidar_min_in`** — ~3, a property of the sensor. Should not need
  changing.

If **Rev** goes *negative* as the lift rises, the motors' reported direction is
flipped from what `cascade.cpp` assumes (up = `spin(reverse)`) — fix the reverse
flags on `left_cascade`/`right_cascade` in `config/devices.cpp` rather than
putting a negative number in `tuning.cpp`.

**Verify the handoff.** Run the lift slowly up through `cascade_lidar_max_in`
and back down, watching `Lift` as `Src` flips LIDAR↔ENC. It must not jump. A
visible step is `cascade_in_per_rev` still being wrong, and it is much easier to
see here than in a move log.

**It is not perfectly linear**, and that is fine. A 0.25" core is small enough
that wrap layers grow the effective spool diameter as string winds on, so travel
per revolution is larger near the top than at the floor, and one constant can
only be the average. That is exactly why the lidar re-anchoring matters: the
accumulated error gets corrected on every pass through the band instead of
riding along.

Also measure **`cascade_pin_height_in`** once, the same way: raise the lift until
the claw is on the pin and read `Lift`. That is where `dropToPin()` now goes — it
is an ordinary height move, because when the claw lands the lift stops but the
motors keep turning, so there is nothing for an encoder to detect.

### 7b. The gains

1. `cascade_kd = 0`, `cascade_ki = 0`, `cascade_kf = 0`. Raise `cascade_kp`
   until a `moveTo(28)` gets up there briskly with at most one small overshoot.
   Because of gravity, the honest test is the *up*-move; a down-move will look
   fast at any `kp`.
2. Add `cascade_kd` (start ~`5 * kp`) until the overshoot damps. Jitter here is
   the D term amplifying encoder quantization — back it off.
3. **Now `cascade_kf`, before `ki`.** This is a constant voltage added to every
   output to hold the lift's weight. If up-moves settle short, `kf` is the right
   fix and the integral is the wrong one: `kf` responds instantly and does not
   have to be built up out of accumulated error. Raise it until the lift roughly
   holds its height with no error. The current 1.0 V is a starting point; the
   real holding voltage grows with extension (~2.7 V low, ~6+ V near the top),
   which is what the integral is left to cover.
4. `cascade_ki` last, for the residual. It is allowed to wind up to 8 V and only
   accumulates inside 5" of error (`setIntegralMax(8)` / `setIntegralRange(5)` in
   `pidTask`), because that is the up-move stall zone.

### 7c. Checking the bottom

**This is the test that matters most.** The lift hangs from a string on a winch:
drive down after it is already on the ground and the string pays out its slack,
re-wraps the other way, and hauls the lift back up. The lidar re-anchors the
height on the next pass through its band, so this is no longer permanent — but
it is still a wrecked spool and a lift that climbs when you asked it to stop.

From ~10", run `moveTo(0)` (or hold L1) and watch the *spool*, not the screen.
The lift comes down at **full volts with no deceleration** and is stopped by the
switch closing.

**Right:** it lands, `Btm:` shows `BOTTOM` (possibly flickering `RESEAT` first),
`lim` in the log goes 1, holding L1 does nothing more, and no slack appears on
the spool.

### Overshoot and the reseat

Stopping at full speed is not instant. The motors are cut the tick the switch
closes, but the lift and the spool carry on and can push straight **past** the
actuation point — at which point the switch re-opens. That is worse than it
sounds: with the switch open the down command is no longer refused, so the next
tick drives it further past. The overshoot feeds itself.

So a landing **latches** (`landed`), and while it is latched but the switch is
open, the lift creeps back **up** at `RESEAT_VOLTS` until the switch closes
again. Every descent therefore finishes on the switch's own actuation point
rather than wherever momentum left it, which also makes the encoder re-zero
repeatable.

Three constants in `cascade.cpp`, none of which normally need touching:

- `RESEAT_VOLTS` (4 V) — the creep. Must **exceed the holding voltage** (~2.7 V
  near the bottom) or it does not move at all. Raise it if a reseat visibly
  stalls; lower it toward 3 V if the reseat itself overshoots upward.
- `RESEAT_TIMEOUT_MS` (1500) — give up if the switch never comes back, so a
  broken switch cannot have the lift climbing indefinitely.
- `LAND_SETTLE_MS` (250) — how long the switch must stay closed before a floor
  move is allowed to finish. This is the window the overshoot happens in; ending
  on the first close would hand back the motors with nothing left watching.

`RESEAT_MAX_RISE_REV` (1.0) drops the latch if the lift ends up that far *above*
where the switch fired — that is somebody lifting it by hand, not an overshoot,
and creeping further up would be exactly wrong.

### The stops, in order

1. **The limit switch** — `cascade_bottom` on port E. This is the bottom, both
   while closed and while latched through a reseat. It re-zeroes `floorRev()` on
   every close, which is what stops the encoder drift accumulating.
2. `BOTTOM_BACKSTOP_REV` — the raw encoder, well below the known floor. Only
   fires if the switch didn't, i.e. it is stuck open or unwired. `rev` running
   past it in a log means the switch failed.

Until **`cascade_limit_installed`** is set true in `tuning.cpp`, neither is in
charge and the older sensor-based bottom still runs — an unwired switch reads
"not pressed" forever, and trusting it early would leave descents with nothing
but the backstop. Check `lim` in the log actually goes 1 when the lift lands
*before* flipping the flag.

Why the switch replaced everything else: the fused height read 0.43" with the
lift 4.96" up and stopped a descent four inches short; the encoder floor drifted
five revolutions in one cycle and left the lift stopping 8.8" high; the lidar
ranges on an intermediate stage above 13". Each was a proxy for a question a
switch answers directly.

There used to be a slack detector here — motor current collapsing while
commanding down — meant to catch a stage binding *mid-travel*, where the lift
never reaches the switch at all. It is **gone**: measured, the motors drew
~0.45 A lowering the lift and ~0.68 A holding station, i.e. less current under
load than without, so no threshold separated the two and it was never enabled.
That failure mode is now covered only by `BOTTOM_BACKSTOP_REV`, which catches it
0.75 rev late. If binding comes back, current is still the right signal — it
needs a sensor that can actually resolve it.
- **Stops visibly high:** check `lim` in the log. If it is 1, the switch is
  closing early — that is mounting, not code. If it is 0, the backstop stopped
  the descent instead; compare `rev` against `floor` in the same row.
- **`rsl` stuck at 1:** the reseat is running and never finding the switch. The
  lift climbs for `RESEAT_TIMEOUT_MS` and then holds. Either the switch is not
  closing at all, or `RESEAT_VOLTS` is too low to lift it.
- **`Lift` is not ~0.00 with the lift on the ground:** the robot was powered on
  with the lift up, or something moved it without the motors turning. Raise the
  lift into the lidar's band and it will re-anchor itself; restart with the lift
  down if you want it right immediately.

### 7d. Feel knobs for the driver (not PID gains)

Descents have **nothing to tune** beyond the reseat constants in 7c. Auton
`moveTo(0)` and the driver's L1 are the same motion: full volts down until the
limit switch closes, then stop — with a slow creep back up if the landing
overshot past it. There is no approach ramp and no controller; the target is a
switch, not a height.

That is a deliberate trade. The lift free-falls at ~16 in/s and the motors barely
slow it (measured 654 rpm against a 600 rpm free speed), so the switch takes that
impact every single descent. If the switch or its mounting starts suffering, the
fix is an approach ramp, not a softer stop.

In `cascade.cpp`:

- `MAX_HEIGHT_IN` — the software ceiling on **commanded moves only**. L2 is
  open-loop 12 V and is deliberately *not* bounded: a manual raise goes to the
  top at full power and is never blocked at any height.
- `BOTTOM_BACKSTOP_REV` — how far below the known floor the raw-encoder backstop
  sits. Generous on purpose; it must never be what stops a normal descent.
- `LIMIT_RELEASE_MS` — how long the switch must read open before we believe it.
  The press is instant; only the release is debounced, because a bounce read as
  "released" would let a down command through with the lift already on the floor.

And in `tuning.cpp`, the sensor band: `cascade_lidar_min_in` /
`cascade_lidar_max_in` (§7a). Lowering the ceiling makes the lift trust the
encoders sooner — the safe direction if the beam is unreliable, at the cost of
dead-reckoning more of the travel.

---

## 8. When it still will not tune

Check these before adding another decimal place to a gain:

- **Battery.** Again. Most "it changed overnight" is the pack.
- **Mechanical.** Backlash, a loose spool, a dragging chain — a PID will chase
  slop forever and no gain fixes it.
- **Sensors.** Is the inertial drifting when the robot sits still? Does `Lift`
  read 0.00 with the cascade on the floor? Tune the sensor, not the gain.
- **Scale factors.** `wheel_distance_in`, `distance_between_wheels`, tracker
  diameters, `cascade_in_per_rev`. A wrong scale is a fixed percentage error that
  looks exactly like a badly tuned P term but cannot be fixed by one.
- **Loop rate.** Anything blocking a control thread (a screen redraw, a `printf`
  per tick) skews the dt-less D term.
