# The LTV path follower, and tuning it

This is about **path following** — `path::follow()` and the trajectories in
[custom/src/path/](../custom/src/path/). It is not about the PIDs; those are in
[pid-tuning.md](pid-tuning.md), and they are what `driveTo`, `turnToAngle`,
`moveToPoint` and `boomerang` use. Nothing here changes any of those.

> **Choosing between LTV and Ramsete** — what separates them, when to prefer
> each, and how to set the follower per routine or per path — is
> [path-followers.md](path-followers.md). This document is the deep version of
> one of the two: what LTV is and how to tune it.

Everything you edit lives in
[custom/src/config/tuning.cpp](../custom/src/config/tuning.cpp).

---

## 1. What the follower does, and which one is running

When the robot drives a *trajectory* (a spline through waypoints, time-stamped
with a speed at every point), three things stack on top of each other:

| Layer | What it does | Where |
| --- | --- | --- |
| 1. Feedforward | `kS/kV/kA` predicts the volts the planned motion needs | [ramsete.cpp](../custom/src/path/ramsete.cpp) |
| 2. Per-side velocity feedback | absorbs battery sag and the mixed cartridges | same loop |
| 3. **Pose feedback** | pulls the robot back onto the path when it is off it | Ramsete *or* **LTV** |

Layer 3 is the only thing this document is about. Which controller fills it is
one line:

```cpp
Follower path_follower = Follower::LTV;   // or Follower::Ramsete
```

**That line is also the rollback.** If LTV ever misbehaves at a competition, set
it to `Follower::Ramsete`, rebuild, and the old `ramsete_b` / `ramsete_zeta`
gains are live again exactly as they were. Both controllers are built, both
work, and everything else in the loop is identical between them — which is what
makes comparing them a fair test rather than a vibe.

That line is the project-wide default. A single routine can name its own
controller in the routine table in [autons.cpp](../custom/src/autons.cpp), and a
single path can name one in its `follow()` call; both outrank it. See
[path-followers.md](path-followers.md) §4.

### Why LTV is the default

Ramsete's two knobs are `b` and `zeta`. `zeta` is damping, and `b`… is a
reciprocal length squared. Nobody can look at `b = 0.0013` and say whether it is
sensible, which is exactly how the "paste 2.0 from a WPILib example and it is
1550× too big" trap in `tuning.cpp` exists.

LTV replaces them with **tolerances in units you can measure with a tape**:

> "Five inches off the path is about as much as I will accept, and I am willing
> to spend two radians per second of turning to fix it."

You state that; the controller solves for the gains that make it true. Same
maths as an LQR, done once at power-on for a table of speeds. It is also what
makes the auto-tuner in section 4 possible — a machine can search tolerances
meaningfully in a way it cannot search `b`.

---

## 2. The knobs

All six live under `----- LTV tolerances -----` in `tuning.cpp`.

| Knob | Units | Default | Bounds what |
| --- | --- | --- | --- |
| `ltv_q_x` | inches | 2.5 | how far **ahead of / behind** schedule along the path is acceptable |
| `ltv_q_y` | inches | 5.0 | how far **left / right** of the path is acceptable |
| `ltv_q_theta` | radians | 2.0 | how far **off heading** is acceptable |
| `ltv_r_v` | in/s | 40 | how much **speed correction** you will spend fixing that |
| `ltv_r_w` | rad/s | 2.0 | how much **turn correction** you will spend fixing that |
| `ltv_dt` | seconds | 0.01 | the follower's loop period. Leave it alone. |

Two rules that make these much easier to reason about than gains:

**Smaller `q` = tighter tracking = hotter gain.** They are tolerances, so
tolerating less means correcting harder. Smaller `r` runs the other way: it
means you are less willing to spend correction, so the gain gets *softer*.

**Only the ratio matters.** Halving a `q` and halving the matching `r` leaves the
robot driving identically. So there is no point scaling everything at once —
change one knob's *relationship* to its partner.

### Which one to move, by symptom

| What you see | Change |
| --- | --- |
| Cuts corners, swings wide on curves | lower `ltv_q_y` |
| Oscillates left/right down a straight | raise `ltv_q_y`, or raise `ltv_r_w` |
| Finishes the path pointing off-heading | lower `ltv_q_theta` |
| Snakes, over-rotates, feels twitchy | raise `ltv_q_theta` or `ltv_r_w` |
| Runs behind schedule the whole path | **fix `kV`/`kA` first**, then lower `ltv_q_x` |
| Surges and lurches along the path | raise `ltv_q_x` |

Do not guess your way down that table if you have four minutes and a field. Run
the auto-tuner; it searches all of it.

---

## 3. Order of operations — this part is not optional

**A follower cannot fix a bad feedforward.** If the robot does not drive a
straight trajectory correctly on layer 1 alone, no value of any knob in section
2 will save it — all you will do is tune layer 3 into papering over layer 1,
and it will come apart the moment the battery or the surface changes.

1. **Charge the battery.** ≥ 12.0 V. The auto-tuner refuses to start below that,
   for the same reason [pid-tuning.md](pid-tuning.md) opens with it.
2. **Run `tuner::characterize()`** — `Routine::TuneSysId`. Paste its
   `drive_kS/kV/kA` output into `tuning.cpp`. Read the space requirements at the
   top of [sysid.cpp](../custom/src/tuner/sysid.cpp) first; it drives the length
   of the field.
3. **Run `Routine::PathTest`** and watch the straight sections. It prints both
   the trajectory *and* the gain table as CSV — plot them. If the robot is
   consistently late along a straight, go back to step 2.
4. **Then, and only then,** tune the follower.

### The one thing LTV cannot do

Look at the robot at a dead stop. It cannot move sideways. So at zero speed,
lateral error is not correctable *at all* — not by this controller, not by
Ramsete, not by anything on a tank drive. The maths says the same thing: the
gain on cross-track error goes to zero with speed, and
[ltv.cpp](../custom/src/path/ltv.cpp) fades it out deliberately below 2 in/s
rather than pretending otherwise.

The practical consequence is already built into the defaults: `path_v_end = 4.0`
ends paths with a little speed left, and you hand the last inch to a settling
move:

```cpp
path::follow(tr, 6000, false, 12, 3);   // stop 3 in short, still rolling
moveToPoint(0, 12, 1, 1200);            // let a settling move finish it
```

If the robot is missing the *end point* of paths, that is what to fix — not
`ltv_q_y`.

---

## 4. The auto-tuner

`Routine::TuneAutoLTV`. Roughly four minutes, entirely unattended: it drives the
scoring path, drives itself back, re-anchors its own pose off the walls, and
repeats.

### Setup

- A **full field**, clear. The path runs from `(0, -60)` to `(0, 12)` and reaches
  about 24 inches either side of the centre line. The robot also drives itself
  back down that corridor between every trial.
- **Battery ≥ 12.0 V.** It checks and refuses.
- **`tuner::characterize()` already done.** It checks that too, as far as it can
  — it can see whether `kS`/`kV` were ever set, not whether they are *right*.
- A **console open** (the VEXcode terminal). The result is printed, not shown on
  the brain screen — the debug screen thread owns that screen and would
  overwrite it.

### Running it

In `tuning.cpp`:

```cpp
bool debug = true;
Routine default_routine = Routine::TuneAutoLTV;
```

Download, place the robot at `(0, -60)` facing **+Y** (heading 0), and start the
autonomous period. It rumbles and gives you 8 seconds to get clear.

**Hold Button B** on the controller to abort. It checks at every trial boundary,
so it stops within one trial rather than instantly.

### What it prints, and what each part means

**Step 1 — the noise floor.** It runs the *same* configuration three times
before it changes anything:

```
#  baseline 1/3: rms=1.84 in  max=3.10 in  final=1.20 in  t=2.41 s  (path_end)
#  baseline 2/3: rms=1.79 in ...
#  baseline 3/3: rms=2.02 in ...
#  noise floor = 0.230 in  (runs: 1.84 / 1.79 / 2.02, median 1.84)
```

That 0.23 in is how much the score moves for reasons that have nothing to do
with gains — odometry, battery, exactly where the wheels bit. **It is the most
important number in the run.** Nothing is accepted later unless it beats the
incumbent by more than this. It is the difference between tuning and
superstition, and it is why this is worth more than a bigger grid search.

**Step 2 — coordinate descent.** Each tolerance is probed on its own, ×0.5 and
×2 in the first pass, ×0.7 and ×1.4 in the second:

```
#  ltv_q_y     2.5000 -> rms=1.51 in  max=2.60  t=2.44 s  (path_end)  ACCEPTED
#  ltv_q_y    10.0000 -> rms=1.88 in  max=3.31  t=2.39 s  (path_end)  no better than noise
```

`no better than noise` is not a failure — it is the tuner declining to bank a
difference it cannot distinguish from luck. Expect most lines to say it.

**The drift check**, every six trials:

```
#  [drift check] best config re-run: rms=1.53 in vs 1.51 expected (delta 0.02, limit 0.46)
```

It re-runs the current best and checks it still scores what it scored. If it
does not, odometry has walked away from the pose the earlier trials were graded
against, every comparison from here on is against a different field, and the
run **stops** and reports what it had confirmed while the basis was still good.
Stopping early is the correct behaviour, not a crash.

**The result.**

```
# improvement .......... 0.330 in (17.9%), ABOVE the noise floor
# PASTE INTO config/tuning.cpp:
double ltv_q_x = 2.5000;
double ltv_q_y = 2.5000;
...
```

**Nothing is changed on the robot.** Every tolerance is restored on the way out —
on a normal finish, on an abort, on the drift stop, on Button B. What you get is
a recommendation; pasting it in and rebuilding is your decision. That is
deliberate: a tuner that silently reconfigures the robot is a tuner that can
lose you a match after an interrupted run.

### When it says "NO CHANGE RECOMMENDED"

This is **a legitimate and common result.** It means nothing the search tried
beat the starting configuration by more than the robot's own run-to-run spread —
i.e. the follower is no longer what limits path accuracy.

Believe it. The time is better spent on:

- **The feedforward** — `tuner::characterize()`, and check `drive_kP_vel`.
- **Odometry** — if the noise floor came out large (the tuner warns when it is
  more than half the score itself), the robot does not know where it is well
  enough for any follower to help. That is a tracking-wheel or drift problem.
- **The trajectory itself** — `path_max_lat_accel` too high means the *plan*
  asks the robot to slide through corners, and no follower can track a plan the
  robot physically cannot execute.

### The 90-second version

`Routine::TuneLTV` (`tuner::sweepLTV()`) is a coarse two-stage grid over `q_y`
and `q_theta` only. It needs a human to re-place the robot once, and it does
*not* measure the noise floor — it prints the same "if the best and worst are
within 10% of each other you measured noise" warning the Ramsete sweep does and
leaves the judgement to you. Use it when there is no time for the full run.

`Routine::TuneRamsete` is the same thing for `b`/`zeta`, unchanged.

---

## 5. Checking the maths, off the field

The gain table is pure arithmetic, so it can be proven before the robot ever
moves — and it was, before this shipped. `Routine::PathTest` prints it:

```
# built in 12.4 ms.  k1 = 14.771118 (in/s per in, speed-independent)
v,k2,k3
2.000,0.396788,1.603483
...
```

Three things to check by eye:

1. `k2` and `k3` both rise smoothly with `v`. No jumps, no negatives, no `nan`.
2. `k1` is a single number and does not appear in the table — the along-track
   axis genuinely does not depend on speed. (That is why "linear *time-varying*"
   only really refers to `k2` and `k3`.)
3. Nothing is `TABLE NOT READY`.

And if you change anything in [ltv.cpp](../custom/src/path/ltv.cpp), re-run the
reference check first — plain Python, no numpy, no scipy, so it runs on whatever
laptop is at the competition:

```sh
python docs/ltv-reference.py
```

It solves the same problem in honest matrix form, diffs it against the
hand-expanded arithmetic `ltv.cpp` actually runs, and checks the Riccati
residual and the closed-loop eigenvalues across the whole speed range —
including the interpolated points between rows, which is where an interpolation
bug would hide. It prints `all checks passed` or tells you exactly what broke.
Keep the constants at the top of it in sync with `tuning.cpp`.

If the table fails to build, the follower **falls back to Ramsete and says so on
the console**, rather than driving with no pose feedback. The usual cause is a
zero or negative tolerance in `tuning.cpp`.

---

## 6. Quick reference

| Want to | Do |
| --- | --- |
| Switch controllers project-wide | `path_follower` in `tuning.cpp` |
| Switch for one routine / one path | see [path-followers.md](path-followers.md) §4 |
| Tune LTV properly | `Routine::TuneAutoLTV`, ~4 min, unattended |
| Tune LTV quickly | `Routine::TuneLTV`, ~90 s, one human intervention |
| Tune Ramsete | `Routine::TuneRamsete` |
| Measure the drivetrain | `Routine::TuneSysId` — **do this first** |
| See the trajectory and gains | `Routine::PathTest` |
| Panic at a competition | `Follower::Ramsete`, rebuild |
