/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/claw.h                                                         */
/*                                                                            */
/*  The ratchet claw. Owns claw_motor, ONE 5.5 W motor, and claw_sensor, the   */
/*  claw lidar.                                                               */
/*                                                                            */
/*  ONE MOTOR DOES IT ALL. Forward opens the claw. Reverse closes it, and once */
/*  it is shut, more reverse runs the rollers. Nothing measures "shut", so it  */
/*  is a TIME: claw_close_msec of reverse from open. close() stops there;      */
/*  intake() keeps going, and that is the rollers.                             */
/*                                                                            */
/*  A PIECE STOPS IT CLOSING. While closing or intaking, the claw lidar seeing */
/*  a piece closer than claw_stop_in (1 in) stops the motor; it starts again   */
/*  if the piece goes.                                                        */
/*                                                                            */
/*  A STALL STOPS IT OPENING. While opening, the motor's torque staying above  */
/*  claw_open_stop_torque_nm -- the claw all the way open and pushing -- stops */
/*  it until the next command. Opening never looks at the lidar, so a press to */
/*  open always opens, piece or no piece.                                      */
/*                                                                            */
/*  EVERY STOP HOLDS. Nothing in the claw coasts.                              */
/*                                                                            */
/*  A WORKER THREAD OWNS THE MOTOR. The commands only say what to do; the      */
/*  worker applies it every tick, so autons get the same behavior as the      */
/*  driver. Nothing blocks. The newest call wins.                              */
/*                                                                            */
/*  (The forward/reverse claw this replaced, and the two-motor and pneumatic   */
/*  ones before it, are in git history and under archive/.)                   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __CLAW_H__
#define __CLAW_H__

namespace claw {

// Spawn the worker. Idempotent; every command calls it too.
void start();

// ===== Commands =====

// Open: spin forward at 12 V until the next claw command -- or until the
// torque stop: once the claw is all the way open and pushing, the torque
// climbs past claw_open_stop_torque_nm and it stops and holds. Never blocked
// by the lidar.
void open();

// Close, WITHOUT intaking: reverse at 12 V until the claw has had
// claw_close_msec to shut, then stop and hold. Already shut (after an intake()
// or a finished close()), it holds at once, which also stops the rollers.
void close();

// Close if it is not already shut, then run the rollers: reverse at 12 V,
// stopping (hold) while a piece is inside claw_stop_in. run_ms < 0 (the default) runs until the next claw
// command; run_ms >= 0 stops the rollers that many ms after this call and
// holds the claw shut -- intake(1000). Repeating an untimed intake() while one
// runs changes nothing.
//
// close_on_cup = true: once the claw is shut and the rollers are running, the
// moment the claw lidar sees a cup inside (claw_cup_min_in..claw_cup_max_in,
// for claw_cup_confirm_msec), wait claw_cup_close_delay_msec (0.5 s) more,
// then switch to closed: rollers stop, motor set to COAST (the ratchet keeps
// the claw shut), claw
// held shut, state() reports Closed. Stays closed until the next claw command.
// false (the default) = the old behavior, rollers keep running.
void intake(double run_ms = -1, bool close_on_cup = false);

// Stop, and hold.
void stop();

// Run `fn` once, the moment an intake(.., true) sees a pin inside -- right
// away, NOT after the claw_cup_close_delay_msec wait (the rollers keep
// spinning through that wait, then stop and coast). Runs on the claw's thread, so fn must
// not block (start moves, don't wait on them). nullptr (the default) = nothing.
// Driver control sets this; the auton clears it.
void onCupClosed(void (*fn)());

// Score: open() now, and close() when the NEXT driving move -- the driveTo /
// moveToPoint (or boomerang / path::follow) that backs off the goal -- ends.
// Turns in between do not count. Call it, then the move off:
//   claw::score();
//   driveTo(-10, 1000);   // claw open the whole way, closes when this ends
// Any other claw command before that move ends cancels the close (the newest
// call wins), and so does driver control taking over.
//
// WAITS for the claw to open before returning, so the move off the goal
// doesn't drag the cup: at least min_ms, then until the claw reports fully
// open, max_ms at most. The minimum matters -- if the claw snags on the cup
// its torque stop can report "open" while it is still shut.
// score(0, 0) = don't wait at all.
void score(double min_ms = 350, double max_ms = 700);

// ===== Reading it =====

// What the motor is doing:
//   Open      spinning forward
//   Opened    an open stopped by the torque stop: all the way open, holding
//   Closing   reverse, inside claw_close_msec -- the claw is still shutting
//   Closed    shut and holding: a finished close(), or a timed intake() done
//   Intaking  reverse past claw_close_msec -- the rollers are turning
//   Holding   a close or intake stopped on a piece (the lidar, claw_stop_in)
//   Stopped   stop(), or nothing commanded yet
enum class State { Stopped, Open, Opened, Closing, Closed, Intaking, Holding };
State state();

// The claw lidar's range in inches, or -1 when it sees nothing.
double sensorIn();

// A piece is inside claw_stop_in -- what stops a close or intake.
bool hasPiece();

// ===== Auto-grab (autons) =====

// open() the claw NOW, and arm the NEXT driving move (driveTo, moveToPoint,
// boomerang, path::follow; see stopNextMoveWhen() in motor-control.h). The
// claw stays open through the approach; the first tick the claw lidar sees a
// piece within within_in (-1 = claw_piece_in), close() -- and with end_move,
// grabOnSight(true), end the move where the robot is, so the robot stops at
// the piece rather than driving its center onto the piece's coordinates.
//
// Call it on the line BEFORE the move: the move blocks, so a call after it is
// too late. Turns and swings before that move do not use it up, and the claw
// is open through them too. If the move ends without seeing anything, it
// drives to its target as usual, the claw STAYS OPEN, and the grab is gone.
// Any other claw command before the sighting wins: the sighting then leaves
// the claw alone.
void grabOnSight(bool end_move = false, double within_in = -1);

// ===== Driver control =====

// THREAD. Each R2 PRESS (rising edge, not hold) alternates between the two
// states: OPEN (open(): constantly opening, until the torque stop) and CLOSED
// (intake(): constantly closing and intaking, until the lidar stop). It goes
// by what was last COMMANDED, not by whether a stop has fired: a press after
// the lidar stop always opens, and a press after the torque stop always
// closes.
void manualControl();

}  // namespace claw

#endif // __CLAW_H__
