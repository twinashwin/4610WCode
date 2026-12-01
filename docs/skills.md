# Skills route

The code is `skills()` in `custom/src/autons.cpp`. The helpers it calls (`driveThroughGrab`, `moveLiftDelayed`, `swingDownTo`, `squareUp`, `loaderReset`, `zeroLiftInBackground`) are in `custom/include/auton-helpers.h`. The routine body has only one marker comment per delivery; the notes for tuning it are on this page.

## Field frame (seen from the driver's spot)

- **+x** is away from you; **−x** is toward you (the "near wall").
- **+y** is to your left; **−y** is to your right (the "right wall").
- **Heading** 0 = left (+y), 90 = away (+x), 180 = right (−y), 270 = toward you (−x).
- Walls are at ±70. The robot starts at (−68, −6), heading 90, against the near wall; `resetPositionBack()` fixes x.

| Landmark | Where |
|---|---|
| Goal A | (−48, −24) |
| Goal B | (−24, −48) |
| Loader | near wall, about (−65, −59) |
| Cups | (−24, −24) and (−48, −48); the cup row on the near wall, about (−64, −26); the right-wall cup, about (−26, −64) |
| Center goal | approached at (0, −10) |

## Deliveries

| # | Piece | Goal | Lift carry → drop (in) |
|---|---|---|---|
| 1 | preload | A | 10 → 0 |
| 2 | cup (−24, −24) | A | 20 → 10 |
| 3 | cup (−48, −48) | A | 25 → 15 |
| 4 | loader | A | 35 → 30 |
| 5 | near-wall cup row | A | 45 → 35 |
| 6 | loader | B, stack 1 | 13 → 0 |
| 7 | right-wall cup | B, stack 2 | 20 → 10 |
| 8 | loader | B, stack 3 | 35 → 15 |
| 9 | loader | B, stack 4 | 40 → 30 |
| 10 | loader | B, stack 5 | 45 → 35 |
| 11 | loader | B, stack 6 | 50 → 45 |
| 12 | loader | right toggle, then the center goal | 20 → 10 |

## Reading the calls

- Every time in a call is a **limit**: the move ends as soon as it arrives.
- `false` after the time **chains**: the move hands straight off to the next one without stopping.
- Every goal approach point is the touching spot + 1 in.
- `cascade::moveTo(h, ms)` starts the lift and returns at once; `cascade::moveTo(h, ms, volts, true)` waits until it gets there.
- `claw::score(min, max)` opens the claw and waits for it to open (at least `min` ms, at most `max`; default 350 / 700) before the move off the goal. Goal B uses 250 / 700.

## Tuning notes

**Drive-through grabs (deliveries 2 and 3).** The call is `driveThroughGrab(aim x, aim y, inches past, max volts, time limit, close-early inches, exit)`. The robot drives *through* the cup instead of stopping on it, intakes once it is within the close-early distance, and starts lifting to 8 in once the claw reports shut. For delivery 3: if the robot passes **left** of the cup, make the aim y more negative; if it passes **right**, make it less negative.

The last argument, `exit`, defaults to `true`: the robot stops, then waits for the claw to report shut. With `false`, as in deliveries 2 and 3, the grab **chains**: the drive doesn't brake, the turn to the goal starts at once, and the lift to 8 in happens in the background once the claw is shut. If the routine commands the lift first, the routine's lift move wins.

**Delivery 2:** the robot swings back to 180 on the right side, then backs up 8 in. From there every step chains into the next without stopping: the back-up into `turnToAngle(110)`, the turn into the drive-through grab, and the grab into the turn to goal A. Meanwhile `zeroLiftInBackground` re-zeroes the lift on its bottom stop. The 110 is estimated from the path geometry, not read off a log.

**Delivery 3:** the 10 in back-up off goal A chains into the turn to the cup, the turn into the drive-through grab, and the grab into the turn to goal A.

**Delivery 3** drives into goal A at 7 V so it doesn't bounce off.

**Loader visits (deliveries 4 and 6).** The robot drives into the loader, then `squareUp(270, 400)` swings forward onto 270, so it keeps pushing into the loader. Every loader visit (4, 6, 8–12) ends with `loaderReset()`: the left sensor reads the right wall to fix y, then the front sensor reads the near wall to fix x, padded to at least 100 ms while the load goes in.

**Delivery 5 (near-wall cup).** The robot drives in at 6 V so it doesn't knock the pin over, swings square to the wall, and eases forward 6 in onto the cup. On the way out, if it clips goal A, raise the `turnToAngle(330, ...)` toward 360.

**Delivery 7 (right-wall cup)** is delivery 5 mirrored across the field's diagonal: x and y swap, headings become 90 − h (270 → 180, 330 → 120), and the swings use the other side. If it clips goal B on the way out, lower the 120 toward 90.

**Goal B swings (deliveries 6 and 8–12).** The last `swing()` number is `reverse_ratio`: the other side spins backward at that fraction of the driven side.

- Smaller means a wider swing with more sideways shift. If the robot ends short of the line, lower it; if it ends past the line, raise it.
- Sideways shift over 180° ≈ track width × (1 − r) / (1 + r).
- `swingDownTo(h)` keeps every swing turning the same way.

**Backing off goal B.** `moveLiftDelayed(0, 500, 1500)` lowers the lift 0.5 s into the back-up. The lift clears the stack first, and the robot doesn't drive far with the lift up (it's tippy).

**Loader time limits.** Logged arrival at the loader:

| Delivery | Hits the loader at |
|---|---|
| 6, 9, 10 | ~550 ms |
| 12 | ~600 ms |
| 11 | ~650 ms |

Delivery 8 drives about 26 in to the loader; tune its 1000 ms limit from the motion log.
