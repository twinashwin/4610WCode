# The two path followers, and choosing between them

This is about **path following** — `path::follow()` and the trajectories in
[custom/src/path/](../custom/src/path/). It is not about the PIDs that `driveTo`,
`turnToAngle`, `moveToPoint` and `boomerang` use; those are
[pid-tuning.md](pid-tuning.md), and nothing here touches them.

Two controllers are built, both work, and either can drive any path. This
document is what separates them and how to pick. For tuning LTV in depth — the
tolerances, the auto-tuner, the off-robot proof — go to
[ltv-tuning.md](ltv-tuning.md). For writing the paths themselves — headings,
tangents, what curvature costs you — go to [waypoints.md](waypoints.md).

---

## 1. What a follower actually is

When the robot drives a *trajectory* (a spline through waypoints, time-stamped
with a speed at every point), three things stack:

| Layer | What it does | Where |
| --- | --- | --- |
| 1. Feedforward | `kS/kV/kA` predicts the volts the planned motion needs | [ramsete.cpp](../custom/src/path/ramsete.cpp) |
| 2. Per-side velocity feedback | absorbs battery sag and the mixed cartridges | same loop |
| 3. **Pose feedback** | pulls the robot back onto the path when it drifts off | **Ramsete *or* LTV** |

Layer 3 is the follower, and it is the only thing that changes when you switch.
Both controllers answer the same question — *"the robot is here, the plan says it
should be there, what `(v, w)` closes that gap"* — and both hand their answer to
the same feedforward, the same battery compensation, the same slew clamps, the
same stall watchdog. In `follow()` it is literally one `?:`.

That matters more than it sounds: it means an A/B between them is a fair
comparison and not a vibe. Nothing else differs.

**A follower cannot fix a bad feedforward.** If the robot does not drive a
straight trajectory correctly on layer 1 alone, neither controller will save it.
Run `tuner::characterize()` (`Routine::TuneSysId`) *first*. This is not advice,
it is the order the layers depend on each other in.

---

## 2. The two of them

### Ramsete

A nonlinear tracking law. It computes the error in the robot's own frame and
corrects it directly:

```
k = 2*zeta*sqrt(rw^2 + b*rv^2)
v = rv*cos(e_th) + k*e_x
w = rw + k*e_th + b*rv*sinc(e_th)*e_y
```

Two knobs, in [tuning.cpp](../custom/src/config/tuning.cpp):

| Knob | Units | Default | What it does |
| --- | --- | --- | --- |
| `ramsete_b` | **in⁻²** | 0.0013 | how hard it converges on the path. Bigger = harder, and rings if pushed. |
| `ramsete_zeta` | none | 0.70 | damping, `0 < zeta < 1`. 0.7 is the standard value. |

**The units on `b` are a trap and the file says so.** `b` multiplies `v²` to
produce something with the units of `w²`, so it is a reciprocal length squared,
and this project is in inches while every published value is metric. The
canonical `b = 2.0 m⁻²` is `2.0 / 39.3701² = 0.0013 in⁻²`. Pasting `2.0` from a
WPILib example makes the gain **1550× too large**.

What is good about it: it was derived with a Lyapunov argument that holds for
*any* starting error, not just a small one, and the shape of the law shows it.
The `cos(e_th)` factor cuts forward speed when the robot is badly off-heading —
it slows down to sort the heading out rather than driving hard in the wrong
direction. It also costs nothing at startup: the gains are computed from `b`,
`zeta` and the reference speed in about five floating-point operations per tick.

What is bad about it: nobody can look at `b = 0.0013` and say whether it is
sensible. It is not a quantity you can measure, estimate, or sanity-check, which
makes tuning it a search rather than a decision — and makes an automated search
over it much less meaningful.

### LTV

Same error state, but the gains are *solved* rather than picked. It linearizes
the error dynamics about the reference speed, solves an LQR at each of 41 speeds
at power-on, and interpolates:

```
v = rv + k1*e_x
w = rw + k2*e_y + k3*e_th
```

Five knobs, and every one is a **tolerance in a unit you can measure with a
tape**:

| Knob | Units | Default | Bounds what |
| --- | --- | --- | --- |
| `ltv_q_x` | inches | 2.5 | how far ahead of / behind schedule is acceptable |
| `ltv_q_y` | inches | 5.0 | how far left / right of the path is acceptable |
| `ltv_q_theta` | radians | 2.0 | how far off heading is acceptable |
| `ltv_r_v` | in/s | 40 | how much speed correction you will spend fixing it |
| `ltv_r_w` | rad/s | 2.0 | how much turn correction you will spend fixing it |

(`ltv_dt` is the sixth and it is the loop period. Leave it alone.)

You say *"five inches off the path is about as much as I will accept, and I will
spend two radians per second of turning to fix it"* and the controller solves for
the gains that make that true. Smaller `q` = tighter tracking = hotter gain;
smaller `r` = stingier corrections = softer gain. **Only the ratio matters**, so
halving a `q` and its matching `r` changes nothing.

What is good about it: the knobs mean something, the gains adapt to speed on
their own (`k2` and `k3` are a function of `v` — that is the "time-varying"), and
because tolerances are meaningful a *machine* can search them, which is what
makes the four-minute unattended auto-tuner possible.

What is bad about it: the linearization is exact only near the path. At very
large heading error it pushes harder than Ramsete would, because it does not
know the error is large — it assumed it was small. There is also a startup cost
(a few milliseconds of Riccati solve, done in `runPreAutonomous()` where nothing
is timing you) and one more thing that can fail: if the table will not build,
`follow()` **falls back to Ramsete and prints why**, rather than driving with no
pose feedback.

### Side by side

| | Ramsete | LTV |
| --- | --- | --- |
| What you tune | 2 gains | 5 tolerances |
| Units of the knobs | `in⁻²` and dimensionless | inches, radians, in/s, rad/s |
| Gains vs. speed | fixed formula | solved per speed, 41-row table |
| Startup cost | none | few ms, at power-on |
| Valid when far off path | yes, by design | degrades — pushes hard |
| Behaviour at large heading error | backs off forward speed | corrects at full strength |
| Automated tuner | grid sweep, ~90 s | **full unattended search, ~4 min** |
| Can fail to initialise | no | yes → falls back to Ramsete |

### The limitation they share

At a dead stop, a tank drive **cannot move sideways**. Lateral error is not
correctable at zero speed — not by LTV, not by Ramsete, not by anything. LTV
makes this explicit (it fades its cross-track gain out below `ltv_table_v_min`,
2 in/s); Ramsete gets the same behaviour for free because its `b*rv*sinc*e_y`
term is proportional to `rv`. Same physics, same consequence.

So the last few inches of a path are the part *both* track worst, and the fix is
the same for both: end the path with speed left and hand the settle to a move
built for settling.

```cpp
path::follow(tr, 6000, false, 12, 3);   // stop 3 in short, still rolling
moveToPoint(0, 12, 1, 1200);            // let a settling move finish it
```

If the robot is missing the *end point* of paths, that is what to fix — not the
follower.

---

## 3. Which one to use

**Default to LTV.** It is the project default for a reason: the knobs are
meaningful, and there is a tuner that will search them for you while you do
something else.

**Reach for Ramsete when:**

- **The robot is likely to be a long way off its path.** Contact, defence, a
  routine whose paths begin from a pose the robot only half-trusts. This is the
  real technical difference, not a preference — Ramsete's derivation covers large
  errors and LTV's does not.
- **`b`/`zeta` are tuned on this robot and the tolerances are not.** A controller
  with good gains beats a better controller with defaults, every time.
- **Something is wrong at a competition and you need it to stop being wrong.**
  Set `path_follower = Follower::Ramsete`, rebuild, and the b/zeta gains are live
  again for the entire project.

**The caveat that catches people:** switching a routine to Ramsete does *not*
give it Ramsete's tuned behaviour unless someone has actually tuned `b`/`zeta` on
this robot. The defaults are reasonable literature values, not measured ones.
Whichever controller a routine names, that controller's own numbers have to have
been earned. Check the tuning history before you trust a switch.

---

## 4. How to choose, at three levels

The choice can be made in three places, and **the most specific one that names a
controller wins**. The rule lives in
[path/follower.h](../custom/include/path/follower.h).

### Level 3 — the whole project

[config/tuning.cpp](../custom/src/config/tuning.cpp):

```cpp
Follower path_follower = Follower::LTV;   // or Follower::Ramsete
```

This is the rollback switch. Everything that does not ask for something else
gets this.

### Level 2 — one routine

The fourth column of the routine table in
[autons.cpp](../custom/src/autons.cpp):

```cpp
const Entry table[] = {
    {Routine::QualRight,    "Qual Right",   qualRight,    Follower::Default},
    {Routine::AWP,          "AWP",          awpAuto,      Follower::Default},
    //                        ^ contested opening, robot gets bumped off the
    //                          line -- Ramsete handles being far off better
    {Routine::Skills,       "Skills",       skills1,      Follower::LTV},
    ...
};
```

`Follower::Default` means "whatever `path_follower` says", and it is what nearly
every row should say. `autons::run()` installs the routine's choice before the
routine starts and removes it when the routine ends — including when it returns
early, and including when the field cuts autonomous off in the middle of it. No
routine can leak its choice into the next one.

**Write the reason on the row.** A routine that names a controller is making a
claim about itself; an unexplained one is worse than none, because the next
person cannot tell whether it was a decision or a leftover.

### Level 1 — one path

The last argument of `follow()` (and of `followWaypoints()`):

```cpp
// This routine is on LTV, but this one path starts from the pose a wall slam
// left behind, and that pose can be off by a lot.
path::follow(tr, 6000, false, 12, 3, Follower::Ramsete);
```

Use this sparingly. If most of a routine's paths want the other controller, the
routine column is the honest place to say so.

### Precedence, all together

```
follow(..., Follower::Ramsete)   ← wins if it names a controller
        ↓ Default
routine table column             ← wins if it names a controller
        ↓ Default
path_follower in tuning.cpp      ← must name a controller
```

`Follower::Default` is not a controller. It means "ask the level above me", which
is why it must never appear in `path_follower` — that is the top level, with
nothing above it to ask. If it does, the robot drives with LTV and says so once
on the console.

---

## 5. Checking which one actually ran

Do not assume. Three ways to know:

**The log line.** With `motion_log = true`, every `follow()` reports it:

```
# follow: follower=LTV  rms_cross=1.84 in  max_cross=3.10 in  ticks=241  reason=path_end
```

**In code.** `path::lastFollow().follower` — the controller that *actually*
drove, already accounting for the fallback below.

**The fallback.** If LTV was chosen but its table will not build, you get this
and Ramsete drives instead:

```
# follow(): LTV table unavailable (a tolerance in config/tuning.cpp is zero, negative or NaN) -- falling back to Ramsete
```

That is a message about a broken config, not a warning you can live with. The
usual cause is a zero or negative `ltv_*` value.

---

## 6. Tuning them

They are tuned **independently**. Tuning one does nothing for the other; they do
not share a single number.

| | Ramsete | LTV |
| --- | --- | --- |
| Full tuner | — | `Routine::TuneAutoLTV`, ~4 min, unattended |
| Quick sweep | `Routine::TuneRamsete` | `Routine::TuneLTV`, ~90 s |
| By hand | `b` then `zeta` | see the symptom table in [ltv-tuning.md](ltv-tuning.md) |

Before either: **`Routine::TuneSysId`**, and a battery at ≥ 12.0 V.

Each tuner forces the controller it is measuring for the duration and puts the
setting back afterwards — including any routine-level override, which would
otherwise outrank it. Sweeping Ramsete's gains while LTV is driving would score
the same number seven times, which is the kind of failure that looks like data.

`Routine::TuneAutoLTV` is worth the four minutes: it measures the robot's own
run-to-run noise floor first and refuses to report any improvement smaller than
it. "NO CHANGE RECOMMENDED" is a real and common result, and it means the
follower is no longer what limits your path accuracy. See
[ltv-tuning.md](ltv-tuning.md) §4.

---

## 7. A/B-ing them honestly

Because everything except layer 3 is shared, a comparison is meaningful — but
only if you run it as a comparison:

1. `Routine::PathTest` drives one S-curve and prints the trajectory (and, on
   LTV, the gain table) as CSV. It deliberately uses whatever `path_follower`
   says, so it shows you the project default rather than a routine's override.
2. Run each controller **at least three times**, alternating, on the same
   battery charge and the same patch of field.
3. Compare `rms_cross` from the log lines, not your impression of it.
4. If the best and worst runs of a single controller are within ~10% of each
   other, you measured odometry noise and not the controller. That gap is the
   noise floor `tuner::autotune()` measures properly.

A difference smaller than the spread of one controller's own repeats is not a
difference.

---

## 8. Quick reference

| Want to | Do |
| --- | --- |
| Switch the whole project | `path_follower` in `tuning.cpp` |
| Switch one routine | fourth column of the table in `autons.cpp` |
| Switch one path | last argument of `path::follow()` |
| Know which one ran | `motion_log`, or `path::lastFollow().follower` |
| Tune LTV properly | `Routine::TuneAutoLTV` — ~4 min, unattended |
| Tune Ramsete | `Routine::TuneRamsete` |
| Measure the drivetrain | `Routine::TuneSysId` — **do this first** |
| See the trajectory and gains | `Routine::PathTest` |
| Panic at a competition | `path_follower = Follower::Ramsete`, rebuild |

**Files:** [path/follower.h](../custom/include/path/follower.h) (the selection
rule) · [path/ramsete.cpp](../custom/src/path/ramsete.cpp) (Ramsete and the
shared loop) · [path/ltv.cpp](../custom/src/path/ltv.cpp) (LTV and its Riccati
solver) · [ltv-tuning.md](ltv-tuning.md) (tuning LTV in depth) ·
[waypoints.md](waypoints.md) (writing the paths they follow)
