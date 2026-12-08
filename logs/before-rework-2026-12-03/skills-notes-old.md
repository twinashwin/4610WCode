**Loader visits (deliveries 4 and 6).** The robot drives into the loader, then `squareUp(270, 400)` swings forward onto 270, so it keeps pushing into the loader. Every loader visit (4, 6, 8–12) ends with `loaderReset()`: the left sensor reads the right wall to fix y, then the front sensor reads the near wall to fix x, padded to at least 100 ms while the load goes in. A rejected left read is taken once more after the front read (logged as `# loader reset: left read again`; up to about 0.2 s more, only on the visits where it happens). A read that is still rejected changes nothing: that axis stays on odometry. The retry was added on 2026-12-02 (build 21:11, second run): delivery 11's left read was rejected for "turning, 28 deg/s", so y ran on odometry from delivery 10's loader visit to delivery 12's, about 16 s and two trips to goal B. Delivery 12 then reached the loader 5.65 in nearer the right wall than odometry said, angled 16°, and the load for the center goal missed. On these trips the y correction at the loader was 0.3–2.3 in on the nine other visits where it was applied (deliveries 9–12 on three full runs), eight of them toward the right wall, so a skipped read roughly doubles the error at the next visit. Until 2026-12-02 a rejected front read was tried again after 100 ms (it read the wall 0 times out of 7 in the 2026-12-01 logs), and the first visit then set x to −60.5 if it failed too. On the first visit odometry x is still about 3 in off (the logged correction there was +3.25 in), so if that read is rejected, goal A's delivery 4 runs about 3 in off in x.

**Where the loader is, and what a miss looks like in the log.** The log cannot see whether the claw got a load, but the two loader reads show how far in the robot got and at what angle. Compared with what the user reported for each run on 2026-12-02:

- Loaded (deliveries 8–11 on builds 18:56 and 19:03, where the user reported only the near-wall cup missing): heading 263–271, front read 8.7–9.2 in, and once 10.9 in (1.8 in short, heading 270).
- Missed (deliveries 8–12 on build 21:46): four went in 13–33° crooked (237–283); the fifth (delivery 11) went in square but 4.7 in too far toward the right wall, front read 11.5.

Deliveries 4 and 6 turn to 270 and read the right wall before driving in. Deliveries 8–12 drive straight at a point from wherever the swing back from goal B ended, so they inherit any upset at goal B.

**How one bad visit spreads (build 21:46).** Each step carries the last one's error into the next:

1. The robot sits off the usual spot in the loader (crooked or short).
2. It backs out on the y it is at (`moveToPoint(-49, y_pos, ...)`), so the swing to goal B ends nearer the centre of the field than usual (y −45.8 to −46.5 on deliveries 8 and 9, against −47.2 to −51.8 on the runs that loaded).
3. From there it meets goal B on the other side and pivots clockwise as it stops: 112°, 107° and 101° on goal B (deliveries 8, 9 and 11), against 78–94° on the runs that loaded.
4. Past 90°, the swing back to the loader is more than 180°. `swingDownTo()` caps it at 179.5° so it keeps turning the same way, so the swing ends 11–22° short of 270 (281–292).
5. The drive into the loader aims straight at its point from there and arrives crooked (237–253), which is step 1 again.

On that run it started at delivery 7: the robot pushed 3.6–5.7 in further into the right wall than on the three runs before, its drive onto goal B timed out 5.8 in short of its point at 47° (55–69° before), and the back read was rejected at that angle. Delivery 8's loader approach turned from there and went in at 283°, 3 in short.

**Fix (2026-12-02, 22:02 build, not yet run):** deliveries 8–11 back out of the loader to a fixed y, `moveToPoint(-49, -58, -1, 750, false)`, instead of `y_pos`, so the swing to goal B starts from the same place every visit and a bad loader visit no longer carries over. −58 is where the robot sat in the loader on the two runs where every load went in (−56.1 to −58.7). If the robot is out of line in the loader it now turns while backing out (about 10° for 2 in off). Delivery 8's loader point is back to (−61.5, −58), where it went fully in on both full runs (at −56.5 it stopped 1.7 in short). Check: the robot's heading on goal B for deliveries 8–11 stays under about 95°.

**First run of that fix (build 22:02).** Delivery 8's loader visit went in 9° crooked and 1.4 in off in y. Backing out to y −58 then turned the robot 21° (to 282°), and the swing to goal B, capped at 179.5°, ended at 105° instead of 90. The robot reached goal B at 68°, 6.2 in short of its point. So the fixed back-out alone feeds the same cap from the other side.

**Second fix (build 22:10, not yet run):** every goal B / loader swing in `skills()` is now `swingDown(target, ...)`. Up to 185° it is the same single swing as before. Between 185° and 240° it is two chained half swings, so the robot ends on its target heading. Every swing logged on runs that worked was 168–184°, so those runs are unchanged. It prints `# swingDown: N deg, in two halves` when it splits.

**Delivery 6 (build 22:10+, not yet run).** On goal B delivery 6 scored at headings 79–88° (four runs) and missed at 74–80° (three), the misses toward the right wall (user, 2026-12-02). The heading is set by where the swing ends: it backed out of the loader on `y_pos`, and the swing ended 3–4 in nearer the right wall than the point, so the robot drove up at a slant. It now backs out to y −58.5 (where it sat on the four runs that scored: −58.5 to −59.2), which raises the swing end and squares the approach without moving the point.

**The wall read before the loader (deliveries 4 and 6).** After the turn to 270 the left sensor reads the right wall to fix y, and the drive into the loader uses that y. Odometry y is 2–3.6 in off by delivery 4 (the logged corrections there), so if the read is rejected the robot misses the loader to the right: on 2026-12-02 it was rejected for "turning, 23 deg/s" and the robot went in 2.7 in right. `resetLeftWhenStill()` keeps trying for up to 300 ms more.

**Delivery 5's back-off before the turn to the cup** has 750 ms (was 550; 2026-12-02, ~23:05). At 550 it ran out every run with the robot still reversing at about 15 in/s, so the turn to the cup started mid-slide. When the turn slid 3 in or more (and overshot 4.5–10.7°) the cup was missed: builds 21:11 (first run), 22:43 and 22:58. When it slid 1.8–2.1 in (overshoot 1.3–2.9°) the cup was picked up: 21:11 (second run), 21:46 and 22:02. Check in the log: the `turnToPoint` to (−64, −24.5) should show `slid` under about 1 in.

The 750 ms alone did not stop it (build 23:07): the back-off now reaches its point and ends on `crossed_line` while still reversing at 22 in/s, and the turn slid 2.7 in. `waitUntilStill()` after the back-off (under 2 in/s and 10 deg/s, 300 ms at most) makes the turn start from rest.

**Delivery 5 (near-wall cup).** The robot drives in at 6 V so it doesn't knock the pin over, swings square to the wall, and eases forward 6 in onto the cup. On the way out, if it clips goal A, raise the `turnToAngle(330, ...)` toward 360.

**Delivery 5's drive onto goal A** is `driveOntoGoal(-49, -25, 6, 4, 900)`: full volts at first, then at most 4 V inside 6 in of the point, ending once the robot has stopped. (The first try, 8 in and 3.5 V, left no full-volts stretch: the drive starts only 11–12 in from the point and the cap starts coming down 3 in outside the zone. It ran the whole way at 3.5 V and took its full 900 ms.) It was 4 V all the way, 910 ms for 9 in. The robot stops about 3 in short of that point (logged 2.1–3.2 in), so the slow zone starts about 5 in before it stops. The drive's speed trails its voltage by about 0.4 s, so full volts until 2–3 in out would arrive at about 25 in/s; this setting is modelled at about 0.5 s and 17 in/s, against about 13 in/s before. For a gentler arrival raise the 8 or lower the 3.5; for a faster one lower the 8. The check is delivery 5's `rocking` number (1–4 deg/s at 4 V).

The lift to 43 in takes 0.9–1.0 s, so with the faster drive it now starts 450 ms into the back-up from the wall (`moveLiftDelayed(43, 450, 2000)` before `driveTo(-15, 650)`), 0.2 s earlier than before. If the cup arrives over the tower before the lift is up, raise that head start by lowering the 450.

**Backing off goal A after delivery 5.** The robot arrives about 19° off the line back to the loader. `driveTo(-8, 450, false, 6)` backs it straight out first, so the open claw clears the top cup before `moveToPoint` starts steering. Without it the robot pivots as it reverses and the claw sweeps sideways across the tower (video, 2026-12-01: the whole goal A tower came down 0.3 s into the back-off).

**Delivery 7 (right-wall cup)** is delivery 5 mirrored across the field's diagonal: x and y swap, headings become 90 − h (270 → 180, 330 → 120), and the swings use the other side. If it clips goal B on the way out, lower the 120 toward 90.

**Goal B swings (deliveries 6 and 8–12).** The last `swing()` number is `reverse_ratio`: the other side spins backward at that fraction of the driven side.

- Smaller means a wider swing with more sideways shift. If the robot ends short of the line, lower it; if it ends past the line, raise it.
- Sideways shift over 180° ≈ track width × (1 − r) / (1 + r).
- `swingDownTo(h)` keeps every swing turning the same way.

**Changes at ~23:50, 2026-12-02 (user: fix delivery 8, goal B misses after it, and the near-wall cup falling off goal A).**

- Delivery 5 → 6: `driveTo(-6, 400, false, 8)` straight back off goal A before the move to the loader. On build 23:33 the video showed the near-wall cup sitting on the goal A stack at about 0:21 and gone by 0:22; the move to the loader turns the robot 24° while reversing, and the claw swept the cup off.
- Delivery 8's loader point is (−61.5, −59), was −58. The right-wall read in the loader on delivery 8 moved y by +0.87 in on average (−0.81 to +1.90, seven runs): the robot arrives about an inch nearer the centre of the field than odometry says, because nothing reads y between delivery 6's loader visit and delivery 8's. On build 23:33 it was +1.35 and the robot stopped 1.5–2 in short of fully in (front read 11.2).
- Goal B `slow_in` back to 12 (deliveries 8–10) and 14 (delivery 11). Deliveries 10 and 11 ended short of goal B (x −31.9 to −36.7 by the back read) on all three runs at `slow_in` 6 since 21:46, and on the goal (−27.4 to −29.2) on both runs at 12/14 (18:56, 19:03).

**Arriving at goal B with the lift up (deliveries 8–11).** At 12 V the robot reaches goal B at 23–30 in/s (logged). The hit makes it nose-dive 10–15° and rock about once a second (video, 2026-12-01). It is still rocking when the lift drops, so the piece comes down beside the stack and the next forward rock shoves the tower over. Waiting doesn't fix it: the rock takes several seconds to die out.

These four therefore use `driveOntoGoal(-26, -47, slow_in, slow_volts, ms)`: full volts first, then a low cap for the last `slow_in` inches. The drive's speed trails its voltage by about 0.4 s, so the cap has to drop early; a short slow zone does almost nothing.

**Current setting (2026-12-02, evening): `slow_in` 6 on all four**, at 4 V on deliveries 8–10 and 3.5 V on delivery 11. The user's choice, to get time back. Run once (build 21:11, second run):

| Delivery | Drive time | Rocking at release |
|---|---|---|
| 8, 9, 10 | 0.8, 1.05, 0.95 s | 32, 17, 50 deg/s |
| 11 | 1.1 s | 29 deg/s |

Deliveries 8–11 together took 21.0 s, against 21.5 and 22.4 s on the two full runs before. The user reported most of part B working on that run and named only delivery 12's loader visit as a miss. After the 50 deg/s release on delivery 10 the back-off covered 3.1 in in 0.32 s, where the others cover 6–7 in: the wheels spun.

What was measured with the setting before it (`slow_in` 12 at 4 V on deliveries 8–10, 14 at 3.5 V on delivery 11), on the two full runs of 2026-12-02 (builds 18:56 and 19:03):

| Delivery | Drive time | Rocking at release |
|---|---|---|
| 8, 9, 10 | 1.1–1.3 s | 2–10 deg/s |
| 11 | 1.5 s (its time limit) | 12–16 deg/s |

All eight scored. The drive model fitted to the 2026-12-01 log gave 0.7 s and 0.9 s for those settings, so the model runs well ahead of the robot; don't use it for times.

The risk at 6: delivery 5 used 6 in at 4 V onto goal A and released at 39 deg/s, and the one time it carried a cup the stack on goal A fell (2026-12-02, build 19:07). The check is the `rocking` number on the `claw: score` log lines for deliveries 8–11. If it goes well above the 2–16 measured before, or a tower falls, raise `slow_in` back toward 12 (not under 3 V: the robot may stop short).

The move ends once the robot has been still against the goal for 150 ms (under 2 in/s and under 10 deg/s of turning), logged as `stop_when`. Before, a drive that touched the goal before its point sat there until the 350 ms stall timeout: 1050–1200 ms for a drive that takes about 650.

To go back to the old approach on one delivery, replace its line with `moveToPoint(-27.5, -47, 1, 1200);`.

**Delivery 7's drive onto goal B** keeps its point and its 8 V, with `endNextMoveOnContact()` in front: the move ends once the robot has been still for 150 ms. Logged before: 910 ms for a 9 in drive, about 0.4 s of it standing still 0.7 in short of the point.

**Delivery 8's back-off from goal B** chains into the turn to the loader: `driveTo(-9, 700, false)`. It was `driveTo(-12, 700)`, which stopped first (logged: 710 ms). The robot now rolls on through the start of the turn, so 9 in commanded ends about where 12 in with a stop did: chained back-ups slid 6–7 in into the next turn in the 2026-12-01 log. If the robot clips the right wall while turning, shorten the 9. Deliveries 9–12 already chain both ways (back-off into the swing, loader back-out into the swing).

**Delivery 6's drive onto goal B has no contact exit.** It starts 5–6 in off the goal's line (the swing ends at y ≈ −52, the point is at y = −46), touches the goal still off to the right, and pivots onto the line while it stands there. On 2026-12-02 a contact exit that ignored turning ended it at first touch, 780 ms in, and it scored from 2 in right of where the two runs before it did. Left on its 1100 ms limit, it lands within 0.3 in.

**Swing hand-off.** A chained swing hands over once it is within `swing_chain_tolerance_deg` (3, in `custom/src/config/tuning.cpp`) of its target. At 0 it had to reach the target, and 4 of 14 logged swings stopped 1–2° short and sat until the 1300 ms limit, about 0.4 s lost each. Set it back to 0 for the old behaviour.

**Wall reads at the goals: tried and taken out (2026-12-02, build 22:43).** Back reads on goal A (deliveries 3–5), the right read on goal B and looser motion gates (6 in/s, 40 deg/s) made the run much worse (user): the delivery 4 load and the near-wall cup both missed by a lot. The goal A back reads moved y by +2.42 and +1.97 in (at 11° and 20°); the near-wall cup approach then stopped 4.5 in further from the wall than on other runs. All of it is back out and the gates are back at 3 in/s and 20 deg/s.

**No-reset test (2026-12-02, ~23:00 build), then undone.** `skills()` briefly took no wall reads at all (start position `setPos(-64.3, -6, 90)`, `wait(100, msec)` in place of `loaderReset()`). At the user's call it was put back to the resets as they were before the extra goal reads: start read, `resetLeftWhenStill()` before the loader on deliveries 4 and 6, `loaderReset()` at all seven loader visits, the back read on goal B (delivery 6 and `goalBReset()` on 7–11). Motion gates 3 in/s and 20 deg/s. `wall_resets_enabled` in `custom/src/config/tuning.cpp` still exists as a switch that skips every `resetPosition*()` call; nothing sets it.

**Backing off goal B.** `moveLiftDelayed(0, 500, 1500)` lowers the lift 0.5 s into the back-up. The lift clears the stack first, and the robot doesn't drive far with the lift up (it's tippy).

**Loader time limits.** Logged arrival at the loader:

| Delivery | Hits the loader at |
|---|---|
| 6, 9, 10 | ~550 ms |
| 12 | ~600 ms |
| 11 | ~650 ms |

Delivery 8 drives about 26 in to the loader; tune its 1000 ms limit from the motion log.
