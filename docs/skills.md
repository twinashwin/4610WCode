# Skills route

The code is `skills()` in `custom/src/autons.cpp`. From delivery 6's loader visit on, the calls are in `skillsPartB()` right below it, so the goal B half can be run on its own. The helpers they call (`driveThroughGrab`, `driveOntoGoalCenter`, `lowerLiftPushing`, `driveIntoLoader`, `swingDown`, `swingDownBrake`, `waitUntilSteady`, `loaderReset`, `goalBReset`, `moveLiftDelayed`, `squareUp`, ...) are in `custom/include/auton-helpers.h`. The routine body has only one marker comment per delivery; the notes for tuning it are on this page.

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
| 1 | preload | A | 13 → 0 |
| 2 | cup (−24, −24) | A | 20 → 10 |
| 3 | cup (−48, −48) | A | 25 → 20 |
| 4 | loader | A | 33 → 29 |
| 5 | near-wall cup row | A | 43 → 39 |
| 6 | loader | B, stack 1 | 13 → 0 |
| 7 | right-wall cup | B, stack 2 | 20 → 10 |
| 8 | loader | B, stack 3 | 25 → 15 |
| 9 | loader | B, stack 4 | 35 → 30 |
| 10 | loader | B, stack 5 | 45 → 35 |
| 11 | loader | B, stack 6 | 50 → 40 |
| 12 | loader | right toggle, then the center goal | 20 → 10 |

## Reading the calls

- Every time in a call is a **limit**: the move ends as soon as it arrives.
- `false` after the time **chains**: the move hands straight off to the next one without stopping.
- `driveOntoGoalCenter(cx, cy, slow_in, slow_volts, ms)` drives straight at a goal's center from wherever the robot is, at most `slow_volts` inside `slow_in` inches of the center, and ends once the robot has stopped against the goal. `driveIntoLoader(y, ms)` does the same into the loader. See "Driving into the loader and onto a goal" below.
- The other goal approach points (deliveries 1–4 and 7) are the touching spot + 1 in.
- `cascade::moveTo(h, ms)` starts the lift and returns at once; `cascade::moveTo(h, ms, volts, true)` waits until it gets there.
- `claw::score(min, max)` opens the claw and waits for it to open (at least `min` ms, at most `max`; default 350 / 700) before the move off the goal. Goal B uses 250 / 700.

## Tuning notes

**Drive-through grabs (deliveries 2 and 3).** The call is `driveThroughGrab(aim x, aim y, inches past, max volts, time limit, close-early inches, exit)`. The robot drives *through* the cup instead of stopping on it, intakes once it is within the close-early distance, and starts lifting to 8 in once the claw reports shut. For delivery 3: if the robot passes **left** of the cup, make the aim y more negative; if it passes **right**, make it less negative.

The last argument, `exit`, defaults to `true`: the robot stops, then waits for the claw to report shut. With `false`, as in deliveries 2 and 3, the grab **chains**: the drive doesn't brake, the turn to the goal starts at once, and the lift to 8 in happens in the background once the claw is shut. If the routine commands the lift first, the routine's lift move wins.

**Delivery 2:** the robot swings back to 180 on the right side, then backs up 8 in. From there every step chains into the next without stopping: the back-up into `turnToAngle(110)`, the turn into the drive-through grab, and the grab into the turn to goal A. Meanwhile `zeroLiftInBackground` re-zeroes the lift on its bottom stop. The 110 is estimated from the path geometry, not read off a log.

**Delivery 3:** the 10 in back-up off goal A chains into the turn to the cup, the turn into the drive-through grab, and the grab into the turn to goal A.

**Delivery 3** drives onto goal A with `driveOntoGoal(-51, -29, 14, 4, 1500)` (2026-12-03): 12 V until 14 in from the point, then at most 4 V, ending when the robot has stopped against the goal. The first number is where it starts slowing, and it has to be long: a 4 V cap does not brake the robot, it only stops pushing it, so the robot needs 10 in or more to lose its speed. With 4 in it hit the goal at about full speed (seen on the robot; the drive model says 30 in/s). The model's numbers for this drive, untested: 8 in about 26 in/s, 10 in about 20, 12 in about 17, 14 in about 13-17, 16 in about 11-14, each 2 in costing about 0.1 s. Lower the volts only after that: 3 V at 14 in is about 8 in/s and 0.15 s slower. The point (-51, -29) is where the robot touches the goal (it stopped at y = -29.2 on 2026-12-02), so the push fades out there; if the cup starts landing short of the goal, move y back toward -27 and add 2 in to the slow distance. Until 2026-12-03 this was `moveToPoint(-51, -27, 1, 1000, true, 7)`, 7 V the whole way (about 27 in/s at the goal by the same model).

**Delivery 3's grab stops before the turn to goal A** (`driveThroughGrab(..., true)`). Chained, the robot skids about 7.5 in through that turn at 40 in/s, and odometry x drifts by an amount that changes from run to run: the first loader's x correction was +5.21, +4.26 and +5.94 in on three chained runs (2026-12-02), against +3.25 and +3.35 with the stop (2026-12-01). Delivery 3 is scored before that correction, so the drift goes straight into where the cup lands: the four chained runs clipped the goal, hit, scored by luck and missed right. The stop costs about 0.3 s. With it, the point (−50, −28) put the robot on the goal both times it was measured.

**Status, 2026-12-03 (written away from the robot): nothing in this section and the ones after it marked "new" has run yet.** The code before these changes is saved in `logs/before-rework-2026-12-03/`. The reasons are in "What the 2026-12-02 logs and videos showed" below.

**Driving into the loader and onto a goal: aim well past it, stop on contact (new).** Three calls end a drive against something:

| Call | Used on | Aims at | Capped at |
|---|---|---|---|
| `driveOntoGoalCenter(cx, cy, slow_in, volts, ms)` | goal A on delivery 5; goal B on 6 and 8–11 | 9 in past the goal's center, on the line from the robot through the center | `volts` inside `slow_in` inches of the center |
| `driveIntoLoader(y, ms)` | loader on 8–12 | x = −69.5, about 9 in past where the robot stops | 5 V from x = −55 |
| `driveOntoGoal(x, y, ...)` (old) | goal A on delivery 4 only | the point itself | as before |

All three end once the robot has been still for 80–150 ms (`stop_when` in the log). The log's `miss` on the first two is 9–13 in every time: that is the distance to the aim point, not an error.

- If the robot hits a goal too hard (the `rocking` number on the `claw: score` line goes well above 15, or the stack moves), lower `volts` or raise `slow_in`. Delivery 5 ran this way on the afternoon of 2026-12-02 (4 V all the way, target past the goal) and released at 1–4 deg/s, three for three.
- If a goal B approach takes longer than about 1.2 s, lower `slow_in`.
- The goal centers in the calls are goal A (−48.5, −24) and goal B (−24, −47), (−24, −47.3) on delivery 6. They were fitted to where the robot stood on the deliveries that scored. If a piece lands left or right of the stack every time, move the center that way; x and y along the approach do not matter.

**Loader visits.**

- Delivery 4: unchanged (6 V in, `squareUp`, `loaderReset`).
- Delivery 6: the drive in now ends on contact (`endNextMoveOnContact(80)` before it) instead of sitting until its 800 ms limit, about 0.25 s.
- Delivery 8 (new): `resetLeftWhenStill()` after the turn toward the loader, then `driveIntoLoader(-58.4)`. Nothing read y between delivery 6's loader visit and this one; the robot arrived 0.4–1.9 in off (seven runs) and jammed short on four of them. Deliveries 4 and 6 have always read the wall here.
- Deliveries 9–12 (2026-12-03, no swing): straight back off goal B to the staging point with `moveToPoint(-49, -58, -1, 900)` and stop, `turnToAngle(270, 850)` in place, `resetLeftWhenStill()`, `driveIntoLoader(-58.4)`. From the turn on this is delivery 8's sequence, which arrived 2° off with the left read at 7.5 in on 2026-12-03. The y is −58.4 on all of them now because it has just been read off the right wall; the old −56.5 allowed for a trip's worth of drift. Delivery 12 backs off at 6 V (1300 ms limit), as its old back-off did, because the stack is finished.
- `loaderReset()` takes no read when the robot is more than 12° off 270, and prints one line per visit: `# loader: left 7.3 front 9.2 in, +2 deg | in`, or `| NOT fully in` (front read over 10.5 in, left read outside 6–9.5 in, or more than 10° off). That line is a hint for reading the log; it changes nothing. It does not square up first any more (2026-12-03): the one time that fired, on delivery 9's visit, the robot was 11° off and wedged, the swing turned it 0° and the visit took 260 ms longer. Delivery 4 keeps its own `squareUp(270, 250, 8, 6)`: in seven logs the robot arrived there 8–22° off and that swing took off 1–17° (5° typically), and that visit's reads are the first x and y fix of the run.
- **How long a visit waits (2026-12-03 log):** after the drive in ends the robot leaves 100–140 ms later, which is the two wall reads. The visits that waited 350–360 ms were the ones that squared up (260 ms). The drive in itself takes 0.7–0.86 s. Two of them spend part of that standing in the loader: delivery 4's (6 V, runs its whole 700 ms) and delivery 6's (its point is 2 in past where the robot stops, so the push fades and it creeps for about 0.3 s until the 800 ms limit).

**What a loader visit looks like in the log.** The log cannot see the claw, but the readings show how far in the robot got. On 2026-12-02:

- Loads picked up (deliveries 8–11, builds 18:56 and 19:03): heading 263–271, left read 7.1–9.2 in, front read 8.7–9.2 in. One loaded at left 9.8, front 10.9.
- Loads missed (deliveries 8–12 on build 21:46; 8 and 11 on 23:33): 13–34° off 270, or front read 10.8–12.6 with the left read above 9 (robot too far toward the middle of the field) or under 5 (too far toward the right wall).

**Goal B (deliveries 6 and 8–11).**

- Out of the loader (deliveries 8–11): `moveToPoint(-49, -58, -1, 750)` straight back to the staging point and stop. Delivery 6 still uses `moveToPoint(-50, -58.5, -1, 560, false)` into its swing.
- **No swings between the loader and goal B on deliveries 8–12 (2026-12-03, user: the swings were too inconsistent).** Both ways go through one staging point, S = (−49, −58), 11.5 in in front of the loader: loader → back straight to S, stop → `turnToPoint(-24, -47, 1, 850)` in place → `driveOntoGoalCenter(...)`; and goal B → back straight to S, stop → `turnToAngle(270, 850)` → left read → `driveIntoLoader(-58.4)`. Nothing is chained. The robot now reaches goal B along the line from S, heading about 66° instead of about 90°, and stands about (−28.4, −49) on it; backing off along the same line takes it straight to S without turning, so the open claw does not sweep the stack. Each turn is about 156°. If the back-off ends well off S, move the point in that call; if the robot is not square in the loader, it is the `turnToAngle(270, ...)` time limit or the left read to look at. The goal drives have 200 ms more time limit (1500, 1700 on delivery 11) because that leg is about 22 in now instead of 15–18.
- **What it costs:** by my estimate from logged move times, about 0.2 s more per trip to the goal and 0.5–0.8 s more per trip to the loader, about 3 s over deliveries 8–12 (not measured). Delivery 12 scored at 59.0–59.3 s on the best 2026-12-02 runs, so it probably no longer fits in 60 s.
- **Delivery 6 keeps its swing** (`swingDownBrake(90, left, -1, 1250, 12, 0.25)`): delivery 7's wall-cup pickup starts from where delivery 6 leaves the robot on goal B (heading 76–84°, backing 9 in to about (−34.5, −48.3)). From the staging-point line it would start 3–4 in nearer the right wall and reach the cup about 8° shallower. Delivery 8's trip to the loader also keeps its chained `driveTo(-9, 700, false)` into the turn.
- The lift starts up 0.5 s after the turn toward the goal starts: `moveLiftDelayed(height, 500, 2000)` right before that turn on deliveries 8–11, and before the swing on delivery 6 (2026-12-03). The middle number is the delay in ms. On three motors the lift reached 43 in in 870 ms and 35 in in 670 ms (2026-12-03 log), so it is up about 1.4–1.5 s after the turn starts, and the turn plus the drive take about 1.8 s. If the robot reaches the goal first, the log shows that raise ending `superseded` instead of `arrived`; lower the delay on that delivery.
- The approach: `driveOntoGoalCenter(-24, -47, 13, 4, 1300)`; 15 in at 3.5 V on delivery 11; 9 in at 5 V on delivery 6, where the lift is low.
- Then the lift comes down with `lowerLiftPushing(height, time limit, lift volts, push volts)` (2026-12-03, deliveries 6–11, delivery 7 included, and goal A's deliveries 2–5): the same lift move as before, with both sides of the drive at 4 V forward until the lift is there, then hold. It keeps the robot against the goal while the piece comes down. The push lasts as long as the lift move, which took 0.16–0.25 s in the 2026-12-02 log. Each one logs `# lower pushing: ... robot moved +N in`: about 0 means the robot was already on the goal, an inch or more means the approach stopped short or bounced back. The last number in the call is the push volts. To take the push out of one delivery, put back `cascade::moveTo(height, time limit, lift volts, true)`. Delivery 1 (the preload) does not have it: its drive ends on its time limit with the robot still 4–7 in short of the goal and moving at 38–47 in/s (2026-12-02 logs), and the hold while the lift comes down is what stops it on the goal. A 4 V push there would take the place of that braking.
- After that `waitUntilSteady()` waits for the rocking to drop under 12 deg/s (250 ms at most, 300 on delivery 11 in place of its fixed 300 ms wait), and the claw opens.
- No wall read on goal B on deliveries 8–11 any more (`goalBReset()`, the back sensor for x). Nothing after it uses that x now that the drives at both ends stop on contact, the back and front sensors disagree by 1–2.6 in, and it cost 50 ms a visit. With x left alone, the goal drive's logged end x says how far onto the goal the robot got: about −25 to −27 is all the way on. Delivery 6 keeps its back read, because delivery 7's points were tuned with it.
- Delivery 7 keeps its own approach (point (−26.5, −48) at 8 V, ending on contact). Its `goalBReset()` is gone: at 47–69° it was rejected on six runs of seven.

**The swing cap.** Only delivery 6's swing uses this now. `swingDown()` is one swing up to 185° and two chained halves from 185° to 240°, each with the whole time limit. It prints `# swingDown: N deg, in two halves` when it splits.

**Delivery 5 (near-wall cup).**

- The back-off before the turn to the cup has 750 ms and `waitUntilStill()` after it, so the turn starts from rest. When that turn slid 2.7 in or more the cup was missed (builds 21:11 first run, 22:43, 22:58, 23:07); at 1.6–2.1 in it was picked up (five runs, including both with the wait).
- The robot drives in at 7 V, swings square to the wall and pushes 10 in onto the cup. On the way out, if it clips goal A, raise the `turnToAngle(330, ...)` toward 360.
- Onto goal A (new): `turnToPoint(-48.5, -24, ...)`, then `driveOntoGoalCenter(-48.5, -24, 20, 4, 1000)`, which is 4 V all the way. On build 23:33 the old drive stopped 2 in short of its point, aimed 14° instead of 19–26°, and the cup came down on the edge of the stack and fell off (video, 0:21). On the seven deliveries that scored, the robot's line passed within 1.2 in of (−48.5, −24).
- The lift to 43 in takes 0.85–1.1 s and starts 450 ms into the back-up from the wall. It has to be up before the robot reaches the goal: the log prints the `cascade: moveTo 43` line before the goal drive's line when it is.
- Leaving goal A: `driveTo(-6, 400, false, 8)` straight back first, so the open claw clears the top cup before `moveToPoint` starts turning the robot (2026-12-01 video: without it the claw swept the tower over).

**Delivery 7 (right-wall cup)** is delivery 5 mirrored across the field's diagonal: x and y swap, headings become 90 − h (270 → 180, 330 → 120), and the swings use the other side. If it clips goal B on the way out, lower the 120 toward 90.

**Swing ratios.** The last `swing()` number is `reverse_ratio`: the other side spins backward at that fraction of the driven side. Smaller means a wider swing with more sideways shift, about track width × (1 − r) / (1 + r) over 180°. A swing that stops (or brakes) shifts 8–10 in sideways at 0.2; a chained one hands over about 3° early and shifts 5–7.5 in.

**Backing off goal B.** `moveLiftDelayed(0, 500, 1500)` lowers the lift 0.5 s into the back-up. The lift clears the stack first. On deliveries 9–12 the back-up is now the 22 in drive to the staging point, so the robot is about 10–12 in away, still moving, when the lift starts down; lower the 500 if it looks tippy with the lift high.

## What the 2026-12-02 logs and videos showed

Nineteen logged runs and two videos (`videos/IMG_2961.MOV`, build 23:12; `videos/IMG_2963.MOV`, build 23:33).

**1. The back and front wall sensors disagree by 1–2.6 in, and the old points did not allow for it.** At goal B the back read moved x by −0.8 to −2.6 in on every delivery of the runs that went well; at the loader the front read moved it back by up to +1.0 (more, both ways, on the bad runs). The front and back sensor offsets have never been measured. The old goal B point was 2.5 in inside the goal and the loader point 1–1.5 in past the stop, and `moveToPoint` asks for 1.1 V per inch left. So on a trip with 2.4 in of x error the robot ran out of push before the goal:

| Build, delivery | x error on that trip | Stopped by odometry | By the back read | Result |
|---|---|---|---|---|
| 18:56, 9–11 | −1.9, −2.6, −1.3 | −26.5, −27.1, −26.2 after creeping to the 1.3–1.5 s limit | −28.3, −29.2, −27.4 | scored |
| 23:12, 8 | −1.0 | −27.1 | −28.1 | scored (video 0:38) |
| 23:12, 9 | −2.4 | −29.0, still, 0.85 s | −31.5 | released 3.4 in short, fell (video 0:44) |

The same thing at the loader: the drive ended as odometry x passed −61.5 with the robot 2–4 in short of the loader (front read 11–12.6 in instead of about 9).

**2. The goal's base has to go into the robot's front opening.** Video 0:38 on build 23:12 shows it: the base sits between the two front rails when the robot is on the goal. A robot that is off to one side catches the base on a rail, stops 3–8 in short and turns (101–116° on goal B instead of 78–94°).

**3. One miss takes the rest with it, three ways.**

- A piece released short lies on the floor in the robot's path to goal B (video, build 23:12, 0:45 on), and the next arrival stops on it.
- The lift heights are fixed per delivery. On build 23:33 delivery 8 came back empty, so delivery 9 let go well above a stack that was one piece short (video 0:42.6).
- A robot crooked on goal B swings back short (the cap, fixed 2026-12-02), goes into the loader crooked, and takes wall reads at 13–36°, several of which moved the pose 2–7 in the wrong way.

So the work is on not missing the first one. Delivery 8's loader visit started four of the five bad goal B runs (builds 21:11, 21:46, 22:02, 23:33) and delivery 9's goal approach the fifth (23:12).

**4. Delivery 5's cup on build 23:33** was in the claw and came down on the stack's edge (video 0:20.9–0:21.4): see "Delivery 5" above. It was not pulled off by the back-off, which is what these notes said before.

**5. The lift stalled twice** (delivery 9 on build 22:02, 15.7 of 35 in in 2 s; delivery 2 on the first 23:12 run, no movement). Code does not explain either.

## Time

Best full runs (2026-12-02, builds 18:56 and 19:03, all swings chained): delivery 11 scored at 52.7–52.9 s and delivery 12 at 59.0–59.3 s. With every goal B and loader swing set to stop (`exit = true`), delivery 11 scored at 55.0 s (build 23:12), which puts delivery 12 past 61 s.

Expected with this code, adding up the logged times of each kind of move: delivery 8 at about 36.4 s, 9 at 41.6, 10 at 46.8, 11 at 52.4, 12 at 58.5–59 s. Not measured. That is about as fast as the two chained runs and 2 s faster than the runs with every swing stopping. The log's score time is when the claw has finished opening, 0.15–0.2 s after the piece is let go.

If delivery 12 comes in after 59 s, in this order:

1. Chain the swing back to the loader on deliveries 9–11 (`swingDown(270, left, -1, 1300, false, 12, 0.2)`): about 0.1 s each. The lift is on its way down during that swing.
2. Lower `slow_in` on deliveries 8 and 9 (13 → 10): about 0.1 s each. Watch `rocking`.
3. Chain the swing onto goal B on delivery 9: about 0.1 s.

## Testing the goal B half alone: "Skills B"

The selector's ninth slot (`elims3()`) runs skills from delivery 6's loader visit to the end. Start with the robot's back against the near wall, facing the far wall, the loader on its right and its center about 12 in from the loader's (y about −46; change the `setPos` if that spot is taken). Goal B empty, the right-wall cup in place, loads ready. It reads x off the near wall, drives to where delivery 6 turns to face the loader, reads y, and carries on as skills does. A run takes about 35 s. In `tools/runlog.py` output its deliveries count from 1, so delivery 6 is row 1.

## Tried on 2026-12-02 and dropped

- **Wall reads on goal A, and the right-sensor read on goal B** (build 22:43): the goal A reads moved y by +2.4 and +2.0 in and the next two pickups missed by a lot. The motion gates went back to 3 in/s and 20 deg/s.
- **No wall reads at all** (~23:00): put back at once.
- **`slow_in` 6 on goal B** (builds 21:11–23:33): 0.8–1.1 s per approach and rocking 17–50 deg/s at release. The short stops blamed on it at the time were finding 1 above.
- **Every swing stopping (`exit = true`)**: square arrivals, but 0.3 s per swing, 2.3 s over the run.
- **Loader fallback x** (set x to −60.5 when the front read fails): removed at the user's call.
