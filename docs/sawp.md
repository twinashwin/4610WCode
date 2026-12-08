# SAWP route

The code is `sawp()` in `custom/src/autons.cpp`. It uses the same helpers and the same field frame as skills (`docs/skills.md`): +x is away from the driver, −y is the right wall, heading 270 faces the near wall.

**Status (2026-12-05): third route, never run.** It is built from lines that have run in skills or in the earlier SAWP routes (the +x wall cup and goal are skills delivery 7 moved 48 in and have never been driven), but the points were all tuned before the tracking-wheel offsets were corrected on 2026-12-05, so expect every one of them to need moving by an inch or two. The earlier routes are saved in `logs/sawp-v1-2026-12-04/` and `logs/sawp-v2-2026-12-05/`.

## The route

Start as skills does: (−68, −6), heading 90, back on the near wall.

| # | Step | Lift carry → drop (in) | Expected clock |
|---|---|---|---|
| 1 | preload → goal A (−48, −24) | 13 → 0 | 1.8 s |
| 2 | close wall cup → goal A | 20 → 10 | 6.1 s |
| 3 | line cup (−48, −48) → goal A | 25 → 20 | about 10.1 s |
| 4 | line cup (−24, −24) → the neutral goal at (24, −48) | 13 → 0 | about 13.8 s |
| 5 | right toggle, wall at x = 0, then drive back | lift down | hits the wall at about 15.8 s |

Estimates from logged skills move times, good to about a second. The routine prints `# sawp: done T+…` at the end. Earlier versions of this route are in `logs/sawp-v3-first-2026-12-05/` and `logs/sawp-v3-fast-2026-12-05/`.

## Where each step comes from

- **Delivery 1** is skills delivery 1 as it is now.
- **Delivery 2** (wall cup): stop, turn to the cup, drive in at 7 V until the robot has stopped against the wall, swing square 300 ms, wait 100 ms; then skills delivery 5's way out with every move stopping (turn to 330, back 15 in, turn to the goal), and `driveOntoGoalCenter(-48.5, -24, 8, 6, 900)`. The stops are on purpose: chained, the back-up and the turn slid a different amount every run and the robot hit the goal at a different point (user, 2026-12-05). The robot ends on goal A's south-west side.
- **Delivery 3** (new code): backs 10 in off goal A and stops, turns to the (−48, −48) cup heading about 135 (south-east), and takes it with skills delivery 3's stopping grab. Skills comes at this cup from the north-east instead, so the grab point is untested from this side. From there it is skills delivery 3's delivery to goal A from the south.
- **Delivery 4**: backs 10 in off goal A (chained), turns to the (−24, −24) cup, drives through it and closes about 8 in before it, then goes through (−2, −38), 14 in south of the (0, −24) cup, and onto the (24, −48) goal with `driveOntoGoalCenter`. The lift goes to 13 in 0.4 s after the grab.
- **Delivery 5**: backs off the goal, backs to (0, −57), turns to face away from the right wall, rams it backward at full speed, drives 8 in forward.

## Resetting on goal A

Deliveries 2 and 3 end with `resetOnGoal(-48.5, -24)` before the release. With the robot stopped against goal A and the goal's base in its front opening, the robot's center is 4.8 in behind the goal's center along its heading, whatever odometry has drifted to; the reset moves x and y there and leaves the heading alone. So the trip to the next cup always starts from where the robot really is on goal A, not from where the wall-cup grab happened to leave odometry.

For that to hold, both drives onto goal A are `driveOntoGoalCenter(-48.5, -24, ...)`: they aim through the goal's center and end on contact, so the base goes into the front opening from whatever angle the robot arrives at. (Until 2026-12-05 they were `driveOntoGoal` to points 1–5 in off the center, which were compensating for drift.)

Each reset logs `# goal reset: (x, y) -> (x, y), moved N in`. It is skipped, and says so, if it would move the robot more than 6 in. If it moves the robot about the same way on every run, the 4.8 is off by that much (`goal_seat_in` in `auton-helpers.cpp`).

## The close wall cup: swing starts before the robot stops (2026-12-05)

Same line in as before (turn to the cup, drive at it, so it goes round goal A the way that worked), but the drive in hands over to the swing while the robot is still moving: `moveToPoint(-66, -24, 1, 1200, false, 12, false, 5, 10, 7)` slows to 7 V inside 10 in and ends 5 in short of its point without stopping, and `swing(270, left, 1, 400, false, 9)` starts there. Then `driveTo(4, 400, true, 7)` pushes in until the robot stops against the wall.

- **Swing still starts too late:** raise the 5 (the 8th number) to start it earlier.
- **Swing starts too early (claw comes round before the cup, or the robot ends off the cup):** lower the 5.
- **The robot ends short of the wall:** raise the 4 in the push.

(An arc from where the robot backs off the preload, `curveCircle`, was tried in the code and taken out before it ran: its path goes through goal A.)

## Tuning

Save every run with `python3 tools/runlog.py` and run without field control so it finishes.

- **Check y first.** Delivery 1's and delivery 2's goal drives should end with `lat` under an inch and no twist. If both goals are off to the same side, the start position does not match `setPos(-68, -6, 90)`.
- **A wall cup is missed.** Look at the log line of the drive in. The robot should end against the wall 25–45° off square, and the swing should bring it within about 15° of square. If it arrives beside the cup, move the cup point (both calls). If it arrives at the wrong angle, move the point it stops at before the grab.
- **A cup lands beside a goal.** Move that goal's point in both calls, toward where the cup should have gone.
- **The wall-cup drive in runs to its time limit.** Its log line should end `stop_when`. If it says `timeout`, the robot was still creeping or turning against the wall; look at where it ended and move the cup point so it meets the wall squarer.
- **The robot clips goal B or the line cup on delivery 3.** Move the y of (−24, −36): less negative clears goal B, more negative clears the line cup.
- **The ram misses the toggle.** Move the x of (0, −57).

## Finding time

| Change | Saves | Risk |
|---|---|---|
| Preload as it was before 2026-12-04 (750 ms limit, no 1 in back-off) | 0.45 s | whatever the back-off was added to fix |
| Delivery 3: chain the back-off and the turn (`false` on `driveTo(-10, 430)` and `turnToPoint(-48, -48, ...)`) | 0.4 s | the grab starts from a place that varies with speed |
| Delivery 3: chain the grab (`false` as the last argument of `driveThroughGrab`) | 0.3 s | skills found it drifted 1–3 in through the turn after it |
| `wait(100, msec)` after the wall-cup swing down to 0 | 0.1 s | cup not seated |
| Chain the turn at the toggle (`false` on `turnToAngle(0, 450)`) | 0.15 s | the ram lands off the toggle |

## Elims 1 (2026-12-06)

`elims1()` is sawp's deliveries 1–3 line for line, plus sawp's grab of the (−24, −24) line cup. That cup goes on goal A as the fourth stack (lift 30 → 25 in), with no goal reset (user, 2026-12-06). Then the robot backs 10 in off goal A, turns to (−64, 24) and takes the wall cup there with the same grab as sawp's wall cup. The swing is `right`, because the robot comes in facing about 330° and turns counter-clockwise to 270°, as in skills delivery 5. If you change sawp's first three deliveries, copy the change into elims1 too.
