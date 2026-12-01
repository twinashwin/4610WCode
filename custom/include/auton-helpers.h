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

// swing() forward onto `heading`, driving whichever side turns it the short
// way, so the robot keeps pushing into what it faces (the loader).
void squareUp(double heading, double time_limit_msec);

// ===== Wall resets =====

// In the loader: resetPositionLeft() (right wall -> y), then
// resetPositionFront() (near wall -> x), padded to at least min_ms in total.
void loaderReset(double min_ms = 100);

}  // namespace autons

#endif // __AUTON_HELPERS_H__
