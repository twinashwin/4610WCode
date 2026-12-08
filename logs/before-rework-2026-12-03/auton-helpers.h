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
// stay under 2 in/s and under 10 deg/s of turning for 150 ms. Logged as
// "stop_when". Without it a drive that touches before its point sits there
// for the 350 ms stall timeout, or until its time limit.
void endNextMoveOnContact();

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
// (Until 2026-12-02 a rejected front read was tried again after 100 ms, and
// the first visit then SET x to -60.5 if it failed too. In the 2026-12-01
// logs the second try read the wall 0 times out of 7.)
void loaderReset(double min_ms = 100);

// On goal B, facing away from the driver: resetPositionBack() (near wall ->
// x). About 50 ms when the robot is still. (The right read for y was tried
// again on 2026-12-02 evening along with reads on goal A, and taken out
// again with them: that run was much worse.)
void goalBReset();

}  // namespace autons

#endif // __AUTON_HELPERS_H__
