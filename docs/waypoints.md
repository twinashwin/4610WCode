# Writing good waypoints

A waypoint list is the *input* to path following: `path::build()` turns it into a
cubic Hermite spline, resamples it at even arc length, caps the speed by
curvature, runs a trapezoidal profile over it and hands the result to
[`path::follow()`](path-followers.md). Everything about how a path drives — how
smooth it is, how fast it gets there, whether it builds at all — is decided by
these four numbers per point.

This is the authoring guide. For which controller tracks the result, see
[path-followers.md](path-followers.md); for tuning that controller, see
[ltv-tuning.md](ltv-tuning.md). The builder itself is
[path/trajectory.cpp](../custom/src/path/trajectory.cpp).

---

## 1. The four numbers

```cpp
struct Waypoint {
  double x, y;          // in, field coordinates
  double heading_deg;   // project compass convention
  double tangent_len;   // in; 0 = choose automatically
};
```

**`x, y`** — field inches, the same frame as `x_pos` / `y_pos` and every
`setPos()` in [autons.cpp](../custom/src/autons.cpp). Centre of the field is
`(0, 0)`, `+Y` is the far side, `+X` is to the right.

**`heading_deg`** — the project's compass convention: degrees, `0` = `+Y`,
**clockwise positive**. The same numbers you already write in `setPos()` and
`turnToAngle()`. The conversion into the math frame the spline works in happens
inside `build()`; you never do it yourself.

**`tangent_len`** — how hard the spline is pulled along `heading_deg` at this
point, in inches. `0` means "choose for me", and that is the right answer until
you have looked at a plot and know it isn't.

### The one thing to get right: heading is a *direction of travel*, not a glance

This is the mistake that produces loops, and it is worth being blunt about.

`heading_deg` is **the direction the path goes through this point** — the tangent
to the curve. It is *not* "where I want the robot looking when it gets here".

For a forward path those are the same thing, which is why the distinction is easy
to miss. For a **reverse path they are opposite**: `dir = -1` drives the same
geometry backwards, so `build()` adds 180° to every sample's heading at the end
([trajectory.cpp:332-336](../custom/src/path/trajectory.cpp#L332-L336)) and the
robot faces the other way down the same curve.

> **Reverse rule:** author the headings along the direction of *motion along the
> curve*, always. If the robot backs from `(0, -60)` up to `(0, 12)`, the
> waypoint headings are `0` (the path goes toward `+Y`) and `dir = -1` — even
> though the robot is facing `180` the whole time.

---

## 2. Rule: use as few waypoints as will do the job

Every waypoint is a hard constraint on both position *and* direction, and the
spline already curves on its own. The usual failure is adding intermediate points
to "shape" a curve, which fights the interpolation rather than guiding it — you
get a wobble between over-constrained points instead of the smooth arc you drew
on paper.

Add a waypoint when:

- the path **must** pass through a specific place (a gap, a game element), or
- the path **must** be pointing a specific way at a specific place.

Otherwise leave it out and let the spline connect the ends. Two or three
waypoints covers most real autonomous paths. The demo S-curve in
[autons.cpp:83](../custom/src/autons.cpp#L83) is three points for a full
half-field traverse with both signs of curvature.

---

## 3. Rule: no cusps — the builder will reject them

If two consecutive waypoints' headings differ by **more than 150°**, `build()`
fails with `"cusp -- split into two trajectories"`
([trajectory.cpp:137-141](../custom/src/path/trajectory.cpp#L137-L141)).

This is not a limitation to work around, it is the geometry being honest: a cusp
means the robot's speed passes through zero and changes sign, and one trajectory
carries one signed direction. Author two trajectories and chain them:

```cpp
path::follow(tr_out, 3000, false, 12, 3);   // exit = false, hands off rolling
path::follow(tr_back, 3000, true,  12, 0);  // second trajectory, other dir
```

Well short of 150° there is a softer version of the same problem: a large heading
change over a short distance means enormous curvature, and §5 is what that costs.

---

## 4. Rule: tangent length is only about *bends*

`tangent_len` scales the tangent vector at a waypoint. Left at `0`, `build()`
picks `1.2 ×` the distance to the **nearer** neighbour, clamped to `[6, 60]`
inches ([trajectory.cpp:101-110](../custom/src/path/trajectory.cpp#L101-L110)).

What it does:

- **Too short** — the curve overshoots to the *outside* of a corner, swinging
  round to meet the heading you asked for.
- **Too long** — the curve bulges past the waypoint before coming back.

What it does **not** do, and this is worth knowing before you start fiddling: on a
segment where both headings already point along the chord between the two points,
the spline is a straight line **for any tangent length**. The curve only changes
shape where the path actually has to bend. So if a straight leg looks wrong, the
problem is a heading, not a tangent length.

### When the automatic choice is wrong

The auto rule uses the **nearer** neighbour, which is the right call for corners
and the wrong call for lopsided spacing. A middle waypoint with a neighbour 6 in
on one side and 60 in on the other gets a 7.2 in tangent on *both* sides — far
too weak a pull for the long leg, which then leaves the waypoint limply and does
its bending late.

That asymmetry is the main reason to override. Set the long side by hand, in the
same units as everything else:

```cpp
{ 24, -24, 90, 30 },   // pull 30 in along heading 90 -- the auto choice would
                       // have used 7 in, from the short neighbour on the left
```

Start at `0`, plot, and only then override.

---

## 5. Rule: curvature costs speed, and you can compute how much

`build()` applies two independent speed caps at every sample
([trajectory.cpp:260-281](../custom/src/path/trajectory.cpp#L260-L281)):

| Cap | Formula | Why |
| --- | --- | --- |
| Wheel feasibility | `v ≤ max_vel / (1 + \|k\|·W/2)` | on a curve the outside wheel runs faster than the chassis; this holds *it* at `max_vel` |
| Lateral slip | `v ≤ sqrt(max_lat_accel / \|k\|)` | holding radius `1/\|k\|` at speed `v` needs `v²·\|k\|` of centripetal acceleration |

With today's numbers — `path_max_vel = 40`, `distance_between_wheels = 11.25`
— here is what a corner actually costs you:

| Corner radius | Top speed through it |
| --- | --- |
| 60 in | 36.6 in/s |
| 36 in | 34.6 in/s |
| 24 in | 32.4 in/s |
| 18 in | 30.5 in/s |
| 12 in | 27.2 in/s |
| 6 in | 20.6 in/s |

A tight corner is not free, and a path that spends its length in one never gets
near `path_max_vel`. If a path is slower than you expected, look at the `k`
column before you touch any limit.

> **Worth knowing:** with the current `path_max_vel = 40` and
> `path_max_lat_accel = 90`, the **wheel-feasibility cap binds at every radius** —
> the slip cap never fires. (`sqrt(90R)` exceeds `40R/(R + 5.625)` for all
> `R > 0`; the quadratic has no real crossing.) So lowering `path_max_lat_accel`
> a little will do nothing at all. It would have to come below roughly **62** to
> start biting on 12-inch-radius corners, or below **44** to bite on 24-inch
> ones. If paths drift wide on corners, that is the knob — but it needs a real
> cut, not a nudge.

---

## 6. Rule: start the path where the robot actually is

`defaultLimits()` seeds `v_start` from the robot's measured speed
([trajectory.cpp:45-49](../custom/src/path/trajectory.cpp#L45-L49)), so a path
entered straight out of an `exit = false` move profiles from the speed it really
carries. Good.

Position is *not* seeded for you. If you author `wp[0]` at a nominal pose and the
robot is actually 3 inches off, the follower opens the path with 3 inches of
cross-track error and spends the first stretch correcting it — on top of whatever
the path was for.

Two ways to handle it, and they are both fine:

```cpp
// Honest: start from wherever odometry says we are.
path::Waypoint route[] = {
  { x_pos, y_pos, getInertialHeading(), 0 },
  { 0,     12,    0,                    0 },
};
```

```cpp
// Deliberate: re-anchor first, then use a fixed opening point.
resetPositionBack();
// ...now the nominal pose is true, and a hard-coded wp[0] is honest again.
```

The second is better when the path must be repeatable run to run — a fixed
waypoint list that always follows a wall snap is more predictable than one that
inherits whatever drift the previous move left.

---

## 7. Rule: end with speed left, and hand off the settle

`path_v_end = 4.0` in/s, deliberately not zero. Both followers lose their
authority as the reference speed goes to zero — on a tank drive, cross-track
error is not correctable at a standstill by *anything* — so the last few inches
of a path are the part they track worst.

Do not try to fix that with waypoints. Finish the path short, still rolling, and
give the last bit to a move built for settling:

```cpp
path::follow(tr, 6000, false, 12, 3);   // stop 3 in short, still moving
moveToPoint(0, 12, 1, 1200);            // settle properly
```

If the robot misses the *end point* of paths, this is the fix — not a tighter
`ltv_q_y` and not an extra waypoint at the end.

---

## 8. Length and sample limits

The trajectory buffer holds **512 samples** and there is exactly one of it
([trajectory.h:117](../custom/include/path/trajectory.h#L117)), so:

- **Longest path = 512 × `path_resolution_in`.** At the default 1.0 in that is
  ~512 inches, far more than any field path needs. Drop the resolution to 0.25 in
  and the ceiling falls to 128 inches, which a long path *will* hit.
- **Building a second trajectory overwrites the first.** You cannot hold two.
  Chained paths must be built and followed one at a time.

Build cost is well under 1 ms for a normal path, so building live at the point of
use is fine and intended. With `motion_log` on, `build()` prints its own cost and
warns above 20 ms — which essentially only happens when the resolution has been
set far too fine.

---

## 9. When a build fails

`build()` never throws and never drives; it sets `tr.ok = false` and `tr.err`.
**Always check `.ok`** — `followWaypoints()` does it for you and prints, but a
hand-rolled `build()` + `follow()` pair is yours to check.

| `tr.err` | What happened | Fix |
| --- | --- | --- |
| `need >= 2 waypoints` | fewer than two points | — |
| `cusp -- split into two trajectories` | consecutive headings differ by > 150° | two trajectories, chained with `exit = false` |
| `too many samples` | path longer than 512 × resolution | coarser `path_resolution_in`, or split the path |
| `path too short` | fewer than 2 samples survived | the waypoints are essentially the same point |
| `resolution too small` | `resolution <= 0.01` | fix `path_resolution_in` |
| `coincident waypoints` | two points on top of each other | **warning only** — `ok` stays `true` |

That last row is the one to read carefully: `"coincident waypoints"` is recorded
as a warning and the path is still followable
([trajectory.cpp:339-341](../custom/src/path/trajectory.cpp#L339-L341)). It shows
up in the `motion_log` build line as `WARN:`. It means one sample carried no
curvature information — usually a duplicated point in the list.

---

## 10. Always plot before you drive

`path::print(tr)` dumps the whole trajectory as CSV. Every generation bug is
obvious in a spreadsheet and invisible on the field, where it just looks like the
robot drove somewhere strange.

```cpp
path::Trajectory& tr = path::build(route, 3, lim, 1);
path::print(tr);          // <- before follow(), every time you change the list
if (!tr.ok) return;
```

Three plots, three questions:

| Plot | What you are checking |
| --- | --- |
| `x` vs `y` | Does it go where you drew it? Any loop, bulge, or overshoot at a waypoint? |
| `v` vs `t` | Is it a clean trapezoid? A sawtooth crawling along means curvature is eating your speed (§5). |
| `k` vs `s` | Spikes are the tight spots. Compare them against the `v` dips — they should line up. |

`theta` is printed in **both** frames — math for checking the builder's
arithmetic, compass for checking it against a heading you can read off the brain
screen.

---

## 11. A worked example

The demo path in [autons.cpp:83](../custom/src/autons.cpp#L83), which is also the
one both LTV tuners score against:

```cpp
const path::Waypoint route[] = {
  { 0,  -60, 0, 0 },
  { 24, -24, 0, 0 },
  { 0,   12, 0, 0 },
};
```

Why it is a good list:

- **Three points, 72 inches of travel.** No more constraints than the shape needs.
- **All three headings are `0`.** The path enters, crosses and leaves heading
  toward `+Y`. The bend comes entirely from the middle point being 24 inches off
  to the right — which is what makes it an S rather than a C, and gives it **both
  signs of curvature**. That matters for a test path: a single arc looks correct
  even with the steering feedforward inverted, and an S does not.
- **Even spacing.** Both legs are `hypot(24, 36) = 43.3` in, so the automatic
  tangent length is `1.2 × 43.3 = 51.9` in at every point — comfortably inside
  the `[6, 60]` clamp, and symmetric, so neither leg is pulled harder than the
  other. This is the case where leaving `tangent_len = 0` is exactly right.
- **It ends rolling.** `follow(tr, 6000, false, 12, 3)` stops 3 inches short and
  a `moveToPoint()` settles it.

---

## 12. Checklist

Before you drive a new waypoint list:

- [ ] Headings are **directions of travel**, not where the robot should look
- [ ] Reverse path? Headings still along the motion, `dir = -1`
- [ ] No two consecutive headings more than 150° apart
- [ ] `tangent_len` left at `0` unless a plot said otherwise
- [ ] No waypoint added that the shape did not require
- [ ] First waypoint matches where the robot will genuinely be
- [ ] Path ends short and rolling, with a settling move after it
- [ ] `path::print()` run, and `x`/`y`, `v`/`t`, `k`/`s` all look sane
- [ ] `.ok` checked

**Related:** [path-followers.md](path-followers.md) (which controller tracks it)
· [ltv-tuning.md](ltv-tuning.md) (tuning that controller) ·
[curve-circle.md](curve-circle.md) (fixed-radius arcs, the non-spline option) ·
[trajectory.h](../custom/include/path/trajectory.h) (the types and the angle
conventions block)
