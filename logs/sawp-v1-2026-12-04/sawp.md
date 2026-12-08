# SAWP route

The code is `sawp()` in `custom/src/autons.cpp`. It uses the same helpers and the same field frame as skills (`docs/skills.md`): +x is away from the driver, −y is the right wall, heading 270 faces the near wall.

**Status (2026-12-03): written from the skills logs, never run.** Every number on the +y half and the far half of the field is a mirror of a skills number, not a measurement.

## The route

Start as skills does: (−68, −6), heading 90, back on the near wall. Partner in the opposite corner.

| # | Piece | Goes on | Lift carry → drop (in) | Expected time | Clock |
|---|---|---|---|---|---|
| 1 | preload | goal A (−48, −24) | 13 → 0 | 1.35 s (measured in skills) | 1.4 |
| 2 | close wall cup, about (−64, −24) | goal (−48, 24) | 13 → 0 | 5.4 s | 6.8 |
| 3 | far wall cup, about (−64, 24) | goal A | 20 → 10 | 5.5 s | 12.3 |
| 4 | line cup (−24, −24) | goal (24, −48) | 13 → 0 | 3.3 s | 15.6 |
| 5 | right toggle, then line cup (0, −24) | center goal | 20 → 10 | 1.8 s + 2.7 s | 20 |

The times are sums of what the same kind of move took in the 2026-12-02 skills logs, so they are estimates, good to about a second in total. **As written the routine is about 5 s over 15 s.** Run it from the selector without field control so it finishes, and save the log with `python3 tools/runlog.py`: it prints one row per delivery, and those rows replace this column.

Each wall cup goes to the goal on the other side because that is the shorter job. The goal next to a wall cup is directly behind the robot when it has the cup, 12 in away, so scoring there takes a turn, a back-up, another turn and a slow drive (2.8 s in skills delivery 5). Turning once and driving 50 in across takes about 2.2 s, and the robot ends next to the other wall cup.

## Where each step comes from

- **Delivery 1** is the old `sawp()` opening, unchanged.
- **Delivery 2, getting the cup.** The first two moves are skills delivery 2's way off the preload, with the back-up lengthened to 8 in and stopped, so the robot is 12 in from goal A before it turns (the distance skills delivery 5 turns at). The drive in, swing and push are skills delivery 5 mirrored for coming from the other side: point (−64, −23.5) instead of (−64, −24.5), and the swing drives the left side.
- **Delivery 3, getting the cup** is skills delivery 5 moved 48 in toward +y: same side of the cup, same swing side, point (−64, 23.5).
- **Both wall cups** press for less time than skills delivery 5 (swing 400 ms, push 450 ms, against 500 and 600). Skills delivery 7 picks its wall cup up with 300 and 550.
- **Onto the goals** it uses `driveOntoGoalCenter()`: straight at the goal's center, ending on contact. An empty goal gets 6 V for the last few inches; goal A, with the preload on it, gets 5 V from 14 in out.
- **Delivery 4** leaves goal A the way skills delivery 3 does (chained back-up, chained turn), then makes the same `driveThroughGrab(-30.4, -22.2, ...)` call as skills delivery 2 from nearly the same place, and carries straight on to the goal at (24, −48) without stopping. The lift goes up 0.4 s after the grab, once the claw has shut.
- **Toggle.** Back off the goal and swing backward onto heading 0, as skills leaves goal B for the loader, then ram the right wall as skills delivery 12 does. In three skills runs the ram landed at x = −1.3, 2.0 and 3.1.
- **Delivery 5** drives from the wall through the cup the way skills delivery 3 takes the (−48, −48) cup (stops, waits for the claw), then scores on the center goal with skills delivery 12's last three calls.

## Tuning

- **A wall cup is missed.** Look at the three moves before the turn to the goal. In skills the cup is picked up when the drive in ends 1–3 in short of its point at about 25–40° off square (heading 230–245 for the close cup, 295–310 for the far one) and the push ends within about 10° of 270. If the robot arrives beside the cup, move the y of that point (both calls) toward the cup. If it arrives too flat to the wall, shorten the back-up before it by an inch or two.
- **A cup lands beside a goal.** Move that goal's center, in the turn and in the drive, toward where the cup should have gone. The +y goal and the far goal have never been measured.
- **The robot hits a goal too hard**, or `rocking` on the `claw: score` line is high: lower the volts in that `driveOntoGoalCenter` call or raise the number before them.
- **The ram misses the toggle.** The swing carries the robot about 11 in toward −x. If the ram lands too far toward +x, lengthen the `driveTo(-13.5, ...)` before the swing; too far toward −x, shorten it. An inch there moves the ram by about 1.5 in.
- **The last cup is missed.** It is taken on the line x = 0, wherever the ram left the robot; the claw closes when the robot is 10.5 in before its stopping point (0, −21).

## Finding time

In the order I would try them, with what each should save. All of it together is about 3.5 s, which leaves the routine at 16–17 s.

| Change | Saves | Risk |
|---|---|---|
| `claw::score(250, 700)` on all five | 0.5 s | claw not fully open when the robot backs off |
| Wall cups: drive in at 9 V, swing 300 ms, push 350 ms | 0.7 s | cup not in the claw yet |
| Chain the turn into each wall-cup drive and each crossing (`false` on those four `turnToPoint` calls) | 0.6 s | the drive starts while the robot is still turning |
| Last cup: 12 V from the wall to 12 in before the cup, chained grab | 0.4 s | lift not up by the center goal |
| Leave each goal for its wall cup with one backward swing instead of back-up, stop, turn | 1.2 s | the claw sweeps the piece it just released |
| Shorter press on the toggle (`driveTo(-28, 850, ...)` limit) | 0.1 s | toggle not flipped |

Getting from there to 15 s needs the wall cups to cost about a second less each. From release at one goal to release at the other is 5.4 s, of which 2.6 s is getting the cup off the wall.
