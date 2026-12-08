# SAWP route

The code is `sawp()` in `custom/src/autons.cpp`. It uses the same helpers and the same field frame as skills (`docs/skills.md`): +x is away from the driver, −y is the right wall, heading 270 faces the near wall.

**Status (2026-12-04): second route, written from the skills logs, never run.** Deliveries 1 and 2 and the (−48, −48) grab are skills' own lines, and the way out from the wall cup to the last goal is the one tuned on the first route. The goal B score and the wall-cup grab from the goal B side are new. The first route (wall cups to the opposite goals, toggle, center goal) is saved in `logs/sawp-v1-2026-12-04/`.

## The route

Start as skills does: (−68, −6), heading 90, back on the near wall.

| # | Piece | Goes on | Lift carry → drop (in) | Expected clock |
|---|---|---|---|---|
| 1 | preload | goal A | 13 → 0 | 1.3 s (measured in skills) |
| 2 | line cup (−24, −24) | goal A | 20 → 10 | 4.9 s (measured in skills) |
| 3 | cup (−48, −48) | goal B | 13 → 0 | about 8.9 s |
| 4 | wall cup by goal A | the neutral goal at (−48, 24) | 13 → 0 | about 15.1 s |

The times for 3 and 4 are sums of what the same kind of move took in the skills logs, so they are estimates, good to about a second. **As written the last score lands right at 15 s, so it can go either way.** The wall cup should be in the claw at about 11.8 s; the trip from there to the goal is about 3.3 s. Run it from the selector without field control so it finishes, and save the log with `python3 tools/runlog.py`: its rows replace this column.

## Where each step comes from

- **Delivery 1** is the old `sawp()` opening, unchanged.
- **Delivery 2** is skills delivery 2, line for line.
- **Delivery 3, the grab** is skills delivery 3 up to `cascade::moveTo(2, 500, 12)`. The robot ends about (−51.5, −51.5) facing 240. Then it turns about 160° to goal B, lifts to 13 in and drives on with `driveOntoGoalCenter(-27, -48.5, 10, 6, 1500)`.
- **Delivery 4, to the wall cup.** A chained 8 in back-off from goal B and a chained turn (the way skills leaves goal A for a cup), then a drive that stops at the point skills delivery 5 starts its grab from. From there the turn, the 7 V drive in and the swing are skills delivery 5's current lines.
- **Delivery 4, to the goal at (−48, 24).** The three calls after the grab are the ones tuned on the first route for the same trip: `swing(200, left, -1, 750, false, 12, 0.2)` backs the robot round until its back points north-north-east, `driveTo(-8, 1000)` backs it clear of goal A, and `turnToPoint` turns it about 170° to face the goal. Then the lift goes to 13 in and `driveOntoGoalCenter(-51.5, 22.5, 10, 6, 1500)` drives on until the robot has stopped against the goal. On the first route the grab came from the other side of the cup, so the robot starts this swing at heading 278–286 instead of about 260.

## The numbers that are estimates

SAWP never visits the loader, so it never gets skills' first wall reads. In 19 skills logs those reads moved the pose by +3.2 to +6.3 in in x (typically +3.9) and +0.4 to +4.7 in in y (typically +1.5), about 10 s into the run. Skills' later points are tuned after that correction. So every SAWP point taken from skills delivery 5 or later is shifted by about (−3.5, −1.5) to put it in the frame the robot is actually in:

| Place | Skills number | In `sawp()` |
|---|---|---|
| Goal B center | (−24, −47.3) | (−27, −48.5) |
| Where the wall-cup grab starts | about (−49, −35) | (−52.5, −36.5) |
| Wall cup point | (−64, −24.5) | (−67.5, −26) |
| Goal (−48, 24) center | (−48.5, 24), the mirror of goal A | (−51.5, 22.5) |

The y part of that shift varied by 4 in from run to run, so expect the first runs to need these moved.

## Tuning

- **The cup lands beside goal B.** Move the center in both calls (`turnToPoint` and `driveOntoGoalCenter`) toward where the cup should have gone. Only left and right matter; the drive ends on contact.
- **The wall cup is missed.** Look at the log line of the 7 V drive in. In skills the cup is picked up when that drive ends 1–3 in short of its point at heading 295–304 and the swing ends at 278–286. If the robot arrives beside the cup, move the y of the cup point (both calls). If it arrives at the wrong angle, move the point it stops at before the grab, (−52.5, −36.5).
- **The robot clips goal A on the way out from the wall.** Lengthen `driveTo(-8, 1000)`, or lower the 200 in the swing toward 190 so the back-up goes more nearly north.
- **The cup lands beside the goal at (−48, 24).** The robot comes at it from the south, so move the x of (−51.5, 22.5) in both calls: more negative if the cup lands on the field side of the goal, less negative if it lands on the near-wall side. The first route used (−48.5, 24) for this goal about 5 s into the run; here it is about 13 s in, with more drift.

## Finding time

In the order I would try them. All of it together is about 0.9 s.

| Change | Saves | Risk |
|---|---|---|
| `claw::score(250, 700)` on deliveries 1 and 2 (3 and 4 have it) | 0.15 s | none seen: the claw has reported open by 270 ms on every score since the motor change |
| Chain the turn to goal B (`false` on `turnToPoint(-27, -48.5, ...)`) | 0.2 s | the drive starts while the robot is still turning |
| Skip the stop before the wall-cup grab (`false` on `moveToPoint(-52.5, -36.5, ...)`, drop `waitUntilStill()`) | 0.35 s | skills missed this cup when the turn before it slid 2.7 in or more |
| Chain the turn to the last goal (`false` on `turnToPoint(-51.5, 22.5, ...)`) | 0.2 s | the drive starts while the robot is still turning |
