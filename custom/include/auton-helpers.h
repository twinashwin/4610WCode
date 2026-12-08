/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  auton-helpers.h                                                           */
/*                                                                            */
/*  Building blocks the routines in autons.cpp share: a drive that grabs a    */
/*  cup on the way past, lift moves that run in the background, and the       */
/*  loader square-up and wall reset. Written for skills; docs/skills.md says  */
/*  where skills uses each one.                                               */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __AUTON_HELPERS_H__
#define __AUTON_HELPERS_H__

#include <cmath>
#include "vex.h"

namespace autons {

// ===== Drive + claw =====

// Drive THROUGH the cup at (cup_x, cup_y) at up to max_volts instead of
// stopping on it (a hard stop knocks the cup over). Opens the claw, aims
// past_in inches beyond the cup so the drive is still at speed when it gets
// there, intake()s once the robot is within early_in of the cup, and starts
// the lift to 8 in once the claw reports shut. Returns once the claw reports
// shut (800 ms cap) with the lift moving, so the next turn has a held cup.
// Uses stopNextMoveWhen() as a per-tick hook; it never ends the move early.
//
// exit = false CHAINS, like moveToPoint(): the drive doesn't brake at the end
// and this returns at once, so the next move (the turn to the goal) starts
// while the claw may still be shutting. The wait for "shut" and the lift to
// 8 in then run on their own thread, and step aside if the routine commands
// the lift in the meantime.
void driveThroughGrab(double cup_x, double cup_y, double past_in,
                      double max_volts, double time_limit_msec,
                      double early_in = 3.0, bool exit = true);

// ===== Driving onto something =====

// Arms the NEXT drive (moveToPoint, driveTo) to end once the robot has
// stopped against something: it must first get above 5 in/s forward, then
// stay under 2 in/s and under 10 deg/s of turning for still_ms. Logged as
// "stop_when". Without it a drive that touches before its point sits there
// for the 350 ms stall timeout, or until its time limit.
void endNextMoveOnContact(double still_ms = 150);

// Wait until the robot is still (under 2 in/s and 10 deg/s), max_ms at most.
// For a move that ends while still moving (a timeout, or crossed_line, which
// ends as the robot passes its point) when the next move must start from rest.
void waitUntilStill(double max_ms = 300);

// Drive onto a goal with the lift up, without slamming it. Full volts until
// slow_in inches from (x, y), then at most slow_volts; ends on contact.
// Put (x, y) about 2.5 in INSIDE the goal: the robot then always reaches the
// goal before the point, whatever odometry has drifted to. slow_in counts
// from that point.
//   driveOntoGoal(-26, -47, 14, 3.5, 1400)
// Bigger slow_in or fewer volts = gentler and slower. From 17 in out, the
// drive model fitted to the 2026-12-01 log gives (untested on the robot):
//   12 V all the way (no slow zone)   0.6 s, touches at ~31 in/s
//   slow_in 12, 4 V                   0.7 s, ~21 in/s
//   slow_in 14, 3.5 V                 0.9 s, ~15 in/s
//   5 V all the way                   1.2 s, ~14 in/s
void driveOntoGoal(double x, double y, double slow_in, double slow_volts,
                   double time_limit_msec);

// Drive straight at the goal whose CENTER is (cx, cy), from wherever the
// robot is, until it has stopped against it. At most slow_volts inside
// slow_in inches of the center. This is the one to use for scoring:
//   driveOntoGoalCenter(-24, -47, 13, 4, 1300)
//
// Why not driveOntoGoal(): its point sits 2.5 in inside the goal, and the
// drive's voltage falls with the distance left to that point (1.1 V per inch).
// The x the robot arrives with is 1-2.6 in off on every trip from the loader
// (the back and front wall sensors disagree by about that much), so the point
// is often no longer inside the goal at all. The robot then creeps for
// 1.3-1.5 s, or stops 3 in short and the piece comes down beside the stack
// (2026-12-02: delivery 9 on builds 19:03 and 23:12; the delivery 5 cup on
// 23:33). This one aims 9 in past the center, on the line from the robot
// through the center, so the push never fades before the goal and the
// goal's base goes into the middle of the robot's front opening from any
// direction. The log line's "miss" is about 13 in on these moves: that is the
// aim point, not an error.
void driveOntoGoalCenter(double cx, double cy, double slow_in,
                         double slow_volts, double time_limit_msec);

// Drive into the loader along y (heading about 270) until the robot has
// stopped in it. Aims 9 in past where the robot stops, so it gets all the way
// in whatever x has drifted to, at 5 V for the last 6 in.
// (Before: moveToPoint(-61.5, y, ...), which ends as odometry x passes -61.5.
// On 2026-12-02 that was 2-5 in short of the loader on the visits that
// missed their load, front read 11-12.6 in instead of about 9.)
void driveIntoLoader(double y, double time_limit_msec = 900);

// Wait for the robot to stop rocking before a release: pitch and roll rate
// both under max_rate_deg_s for 40 ms, max_ms at most. Costs nothing when the
// robot is already steady (the "rocking" number on the claw: score log line
// is the same measurement).
void waitUntilSteady(double max_ms = 250, double max_rate_deg_s = 12);

// Lower the lift onto a goal while the drive keeps pushing forward, so the
// robot stays against the goal as the piece comes down. The lift move is
// cascade::moveTo(height_in, time_limit_msec, lift_volts); both sides of the
// drive run at push_volts until it ends, then hold. Returns when the lift is
// there. Use it in place of the blocking cascade::moveTo() before a score:
//   lowerLiftPushing(15, 850, 12, 4)
// It logs how far the robot moved forward while pushing: about 0 means it was
// already against the goal, an inch or more means the approach stopped short
// or bounced back.
void lowerLiftPushing(double height_in, double time_limit_msec,
                      double lift_volts = 12, double push_volts = 4);

// Reset x and y from the goal the robot is pressed against. With the robot
// stopped on a goal whose CENTER is (cx, cy) and the goal's base in its front
// opening, the robot's center is goal_seat_in behind that center along its
// heading -- wherever odometry thinks it is. Heading is not touched. Call it
// right after the drive onto the goal has ended on contact (and after
// lowerLiftPushing(), which keeps it pressed on), before claw::score().
// Skipped, and logged, if the correction would be more than max_in: the robot
// is then probably not seated on the goal. Logs one line:
//   "# goal reset: (x, y) -> (x, y), moved N in"
bool resetOnGoal(double cx, double cy, double max_in = 6);

// Point odometry at the tracker offsets a routine was tuned on: true = the
// skills_* ones in config/tuning.cpp (the pre-2026-12-05 offsets), false =
// the measured ones tuning.cpp starts with. Called by autons::run() before
// every routine; logs one line.
void useTrackerOffsets(bool skills_tuned);

// ===== Lift in the background =====

// Thread body: cascade::zeroAtBottom() with its defaults. Start it as
// `thread t(zeroLiftInBackground);` so the drive doesn't wait for the re-zero
// (~0.3-0.4 s). It takes the lift motors from any move while it runs.
void zeroLiftInBackground();

// cascade::moveTo(height, timeout_ms) after wait_ms, from its own thread.
// Returns at once, so the next drive starts now. Calls can overlap.
//   moveLiftDelayed(0, 500, 1500) = in 0.5 s, lower to 0 in (1.5 s max)
void moveLiftDelayed(double height, double wait_ms, double timeout_ms);

// ===== Headings and squaring up =====

// The heading to give swing() so it ends on `target` while always turning
// with the heading going DOWN. swing() takes the short way round, so the
// turn is capped at 179.5 deg to keep the direction.
double swingDownTo(double target);

// swing(swingDownTo(target), ...), except when the turn down to target is
// 185-240 deg: then two chained swings of half each, so the robot ends ON
// target instead of 179.5 deg round (5-60 deg short). Up to 185 it is exactly
// the one swing, so a robot that is where it should be swings as before.
// (2026-12-02: crooked arrivals at goal B or the loader left the next swing
// 11-22 deg short, and the following drive went in crooked.)
void swingDown(double target, vex::turnType side, double dir,
               double time_limit_msec, bool exit = true,
               double max_volts = 12, double reverse_ratio = 0);

// swingDown() that ends the way a chained swing does (within 3 deg of
// target), then brakes and waits until the robot is still (200 ms at most).
// The next move starts from rest, as after exit = true, without the 0.25-0.4 s
// that exit = true spends settling inside 1 deg: 1.1-1.3 s per swing with
// exit = true on 2026-12-02, against 0.75-1.0 s chained.
void swingDownBrake(double target, vex::turnType side, double dir,
                    double time_limit_msec, double max_volts = 12,
                    double reverse_ratio = 0);

// swing() forward onto `heading`, driving whichever side turns it the short
// way, so the robot keeps pushing into what it faces (the loader).
// Does nothing when the robot is already within min_error_deg of `heading`.
void squareUp(double heading, double time_limit_msec,
              double min_error_deg = 0, double max_volts = 12);

// ===== Wall resets =====

// resetPositionLeft(), tried again every 60 ms for up to max_ms while it is
// rejected (robot still turning, readings spread). For the read taken right
// after the turn to face the loader: if that one is rejected, the robot
// drives in on a y that is 2-3.6 in off and can miss the loader
// (2026-12-02: "turning, 23 deg/s", missed by 2.7 in). True if it applied.
bool resetLeftWhenStill(double max_ms = 300);

// In the loader: resetPositionLeft() (right wall -> y), then
// resetPositionFront() (near wall -> x), padded to at least min_ms in total.
// A rejected left read is taken once more after the front read (up to
// ~0.2 s more, only on the visits where it happens). A read that is still
// rejected changes nothing: that axis stays on odometry.
// More than 12 deg off 270 it takes no read at all. (It no longer squares up
// first: the one time that fired, 2026-12-03, the robot was wedged against
// the loader 11 deg off, turned 0 deg, and the visit took 260 ms longer.)
// Prints one line per visit: "# loader: left L front F in, +D deg | in" or
// "| NOT fully in" (not fully in = that load was probably not picked up).
// (Until 2026-12-02 a rejected front read was tried again after 100 ms, and
// the first visit then SET x to -60.5 if it failed too. In the 2026-12-01
// logs the second try read the wall 0 times out of 7.)
void loaderReset(double min_ms = 100);

// On goal B, facing away from the driver: resetPositionBack() (near wall ->
// x). About 50 ms when the robot is still. Skipped when the robot is more
// than 12 deg off 90. (The right read for y was tried again on 2026-12-02
// evening along with reads on goal A, and taken out again with them: that
// run was much worse.)
// Nothing after it needs this x now that the loader and goal drives end on
// contact; it stays for the log, where it shows how far onto the goal the
// robot got (x about -28 = all the way on).
void goalBReset();

}  // namespace autons

#endif // __AUTON_HELPERS_H__
