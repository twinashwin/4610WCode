# `curveCircle` — driving arcs

`curveCircle` drives a **constant-radius circular arc** and finishes on a field
heading you name. Both sides of the drive run the whole way at a fixed ratio, so
the robot sweeps a circle instead of stopping to turn.

```cpp
curveCircle(result_angle_deg, center_radius, dir, time_limit_msec,
            exit = true, max_output = 12);
```

Declared in [include/motor-control.h](../include/motor-control.h), implemented in
[src/motor-control.cpp](../src/motor-control.cpp).

---

## 1. When to reach for it

| Use | When |
| --- | --- |
| `turnToAngle` then `driveTo` | You want a crisp heading before committing. Costs the settle time between the two. |
| `swing` | Pivoting about one stationary side. The radius is not yours to pick — it is fixed at half the track width. |
| **`curveCircle`** | **The *shape of the path* is what matters** and the endpoint follows from it: rounding a corner without stopping, sweeping past a stack, keeping an intake facing a line of blocks. |
| `boomerang` | **The *endpoint* is what matters** — arrive at this coordinate on this heading, path whatever it needs to be. |

The short version: `curveCircle` arrives at a **heading**, wherever the geometry
puts the robot. `boomerang` arrives at a **point**. If you find yourself
computing what radius lands you on a coordinate, you wanted `boomerang`.

---

## 2. The coordinate frame

Same as everywhere else in [autons.cpp](../custom/src/autons.cpp): inches from
the center of the field, **+Y toward the far side, +X to the right**. Headings
are degrees with **0 = facing +Y and increasing clockwise**. So 90 faces +X, 180
faces −Y, −90 (or 270) faces −X.

---

## 3. The two sign rules

This is the part that gets people. There are two signs and they are *not* the
same sign.

**`center_radius` is signed by which SIDE the circle's center is on**, not by
which way the robot turns:

- `+` — center is off the robot's **right**
- `−` — center is off the robot's **left**

**`dir` is which way the robot travels around that circle**: `1` forward, `-1`
backward.

Multiply them together to get the turn:

| `center_radius` | `dir` | Robot turns | Outer (faster) wheel |
| --- | --- | --- | --- |
| `+` — center right | `1` — forward | **right** | left |
| `+` — center right | `-1` — reverse | **left** | left |
| `−` — center left | `1` — forward | **left** | right |
| `−` — center left | `-1` — reverse | **right** | right |

Read row 2 again: **backing around a right-hand circle turns the robot left.**
That is real, not a bug — put a finger on the table as the circle's center and
push a toy car backwards around it.

Note the outer wheel depends only on the radius sign. The robot is on the same
circle either way; `dir` only says which way it walks around it.

`result_angle_deg` is **not** wrapped to ±180. The arc sweeps in the direction
the table above gives, so `curveCircle(270, 12, 1, …)` from a heading of 0 is a
three-quarter circle to the right, not a quarter circle to the left. Pass a delta
over 360 to ask for more than one full lap.

The one exception: asking for the heading you are **already on** (within 0.5°) is
a no-op that returns immediately, not a full lap. If you actually want a complete
circle, say so — `curveCircle(360, 12, 1, …)` from a heading of 0.

---

## 4. A worked example

From `setPos(0, 0, 0)` — field center, facing +Y:

```cpp
curveCircle(90, 24, 1, 2500);
```

`center_radius` is `+24`, so the circle's center is 24 in off the robot's right,
at **(24, 0)**. `dir` is forward and the radius is positive, so the robot turns
right, sweeping from heading 0 to heading 90 — a **+90° sweep**.

```
        +Y
         |          . - - - .
         |       ,'         `.        start: (0,0) facing +Y
     (0,0)*----- +           `        center: (24,0)
         |  .    |(24,0)      \       end:   (24,24) facing +X
         |       |             *---> (24,24), facing +X
   ------+-------+--------------------- +X
         |     24 in
```

The end pose is the start point carried around the center by the sweep:

```
center = pos + center_radius * (cos h, -sin h)          // h = start heading
end    = center + rotate_clockwise(pos - center, sweep)

rotate_clockwise((vx, vy), s) = ( vx·cos s + vy·sin s,
                                 -vx·sin s + vy·cos s )
```

Checking it: `center = (0,0) + 24·(cos 0, −sin 0) = (24, 0)`.
`pos − center = (−24, 0)`. Rotated clockwise by 90°:
`(−24·0 + 0·1, −(−24)·1 + 0·0) = (0, 24)`. So `end = (24, 0) + (0, 24) = (24, 24)`,
facing 90 — pointing +X. That matches the sketch.

Three more, all from `setPos(0, 0, 0)`:

| Call | Ends at | Facing |
| --- | --- | --- |
| `curveCircle(90, 24, 1, 2500)` | (24, 24) | 90 (+X) |
| `curveCircle(-90, -24, 1, 2500)` | (−24, 24) | −90 (−X) |
| `curveCircle(-90, 24, -1, 2500)` | (24, −24) | −90 (−X) |
| `curveCircle(180, 12, 1, 3000)` | (24, 0) | 180 (−Y) |

The third is the reverse case: right-hand circle, backing round it, so the
heading runs *left* from 0 to −90 while the robot travels backwards to (24, −24).

---

## 5. Choosing the radius

The radius is fixed for the whole call — this is a circle, not a spline. Pick it
from the chord you want to cover:

```
radius = chord_length / (2 · sin(sweep / 2))
```

For a 90° sweep that is `chord / 1.414`; for 180° it is just `chord / 2`, which
is why the half-circle row above lands 24 in sideways on a 12 in radius.

**Below half a track width the inner wheel counter-rotates.**
`distance_between_wheels` is 11.25 in ([tuning.cpp](../custom/src/config/tuning.cpp)),
so anything under about **5.6 in** of radius has the inside of the drive running
backwards. This is legal and handled, but it is slow and it scrubs the wheels
across the tiles — at that point a `turnToAngle` and a `driveTo` are usually
faster. A radius of exactly 0 degenerates into a point turn.

There is no upper limit; a very large radius is a nearly straight drive that
drifts a few degrees.

---

## 6. Chaining

`exit = false` chains into the next movement without settling, exactly as in
`driveTo` — the `dir_change_start` / `dir_change_end` flags in
[tuning.cpp](../custom/src/config/tuning.cpp) pick the slew profile and the
`min_output` floor the same way, and `prev_left_output` / `prev_right_output`
carry across so the next move does not slam.

One difference worth knowing: **a chained arc ends on outer-wheel distance, not
on PID arrival.** It hands over the moment the outer wheel has covered the arc
length, without waiting for the tolerance-and-settle test a `exit = true` arc
uses. That is what makes the handover seamless, and it is why a chained arc can
finish a degree or two off while a settling one will not.

The `min_output` floor is skipped when the radius is inside half a track width —
with the inner wheel counter-rotating, scaling one side up off the other's sign
would flip the outer wheel around.

---

## 7. Reading the motion log

Set `motion_log = true` in [tuning.cpp](../custom/src/config/tuning.cpp). A
`curveCircle` capture is labelled `curveCircle` and its columns mean:

| Column | For an arc |
| --- | --- |
| `err` | Inches of **outer-wheel arc length** still to cover. Falls to ~0. |
| `out` | What the arc PID asked the outer side for, pre-clamp. |
| `head_target` | Where the robot *should* be pointing at this point along the arc. **Sweeps smoothly from the start heading to the end heading.** |
| `hout` | The heading correction holding the robot on the circle. Should stay small. |
| `left_v` / `right_v` | Volts actually commanded. Their ratio is the arc geometry. |

The target the summary line measures against is the computed arc endpoint from
§4, so `along` and `lat` read the same way they do for a point move.

**If `head_target` jumps rather than sweeps, stop and look at that first** — it
means the sweep unwrap or the progress fraction is wrong, and everything else in
the capture is downstream of it.

---

## 8. When it goes wrong

| Symptom | Cause |
| --- | --- |
| **Returns instantly, no motion** | The heading delta was under the 0.5° guard — you asked it to drive to the heading it is already on. For a full circle pass `start + 360`. |
| **Arcs the wrong way** | The `center_radius` sign, or the reverse rule in §3. Check the table — backing round a right-hand circle turns left. |
| **Goes the long way round** | Correct behavior. `result_angle_deg` is not wrapped to ±180; the sweep direction comes from the radius sign and `dir`, so if you want the other way you want the other radius sign. |
| **Ends on the right heading but in the wrong place** | Almost always a geometry constant, not a gain. The wheel-speed ratio here is pure geometry — measure `wheel_distance_in` and `distance_between_wheels` before touching any PID. |
| **Wanders off the circle, heading lags the arc** | `heading_correction_kp` too low, or `heading_correction_kd` too high. |
| **Overshoots the arc length** | `distance_kd` too low — same knob and same feel as an overshooting `driveTo`. |
| **Log ends `stalled`** | The stall watchdog fired: volts commanded, pose not moving, for `stall_timeout_msec` (350 ms). Usually a wall, sometimes a radius too tight to actually drive. |
| **Log ends `timeout`** | The time limit ran out first. Either it is genuinely too short for the arc length, or the drive is under-commanded — check `out` in the capture. |

Gains are shared with the straight-line moves: the arc length runs on
`distance_kp/ki/kd` and staying on the circle runs on
`heading_correction_kp/ki/kd`. There are no arc-specific gains, and there should
not be — see [pid-tuning.md](pid-tuning.md).
