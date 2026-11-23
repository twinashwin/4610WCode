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
/*  A PIECE STOPS THE ROLLERS. While intaking, the claw lidar seeing a piece   */
/*  closer than claw_piece_in stops the motor (hold); it starts again if the   */
/*  piece goes. Not during the first claw_close_msec, while the claw is still  */
/*  shutting -- a piece just let go of is usually still in the beam.           */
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

// Open: spin forward at 12 V until the next claw command.
void open();

// Close, WITHOUT intaking: reverse at 12 V until the claw has had
// claw_close_msec to shut, then stop and hold. Already shut (after an intake()
// or a finished close()), it holds at once, which also stops the rollers.
void close();

// Close if it is not already shut, then run the rollers: reverse at 12 V,
// stopping while a piece is inside claw_piece_in (once the claw has had
// claw_close_msec to shut). run_ms < 0 (the default) runs until the next claw
// command; run_ms >= 0 stops the rollers that many ms after this call and
// holds the claw shut -- intake(1000). Repeating an untimed intake() while one
// runs changes nothing.
void intake(double run_ms = -1);

// Stop, and hold.
void stop();

// Score: open() now, and close() when the NEXT driving move -- the driveTo /
// moveToPoint (or boomerang / path::follow) that backs off the goal -- ends.
// Turns in between do not count. Non-blocking: call it, then the move off:
//   claw::score();
//   driveTo(-10, 1000);   // claw open the whole way, closes when this ends
// Any other claw command before that move ends cancels the close (the newest
// call wins), and so does driver control taking over.
void score();

// ===== Reading it =====

// What the motor is doing:
//   Open      spinning forward
//   Closing   reverse, inside claw_close_msec -- the claw is still shutting
//   Closed    shut and holding: a finished close(), or a timed intake() done
//   Intaking  reverse past claw_close_msec -- the rollers are turning
//   Holding   an intake() stopped on a piece
//   Stopped   stop(), or nothing commanded yet
enum class State { Stopped, Open, Closing, Closed, Intaking, Holding };
State state();

// The claw lidar's range in inches, or -1 when it sees nothing.
double sensorIn();

// A piece is inside claw_piece_in.
bool hasPiece();

// ===== Auto-grab (autons) =====

// Arm the NEXT driving move (driveTo, moveToPoint, boomerang, path::follow;
// see stopNextMoveWhen() in motor-control.h). The first tick the claw lidar
// sees a piece within within_in (-1 = claw_piece_in), close() if the claw is
// open or stopped, and with end_move -- grabOnSight(true) -- end the move
// where the robot is, so a back claw can drive AT the piece's coordinates
// with dir = -1 and stop when the claw reaches it, not the robot's center.
//
// Call it on the line BEFORE the move: the move blocks, so a call after it is
// too late. Arming does not touch the motor. If the move ends without seeing
// anything, it drives to its target as usual and the grab is gone.
void grabOnSight(bool end_move = false, double within_in = -1);

// ===== Driver control =====

// THREAD. Each R2 PRESS (rising edge, not hold) alternates: from open to
// intake(), from anything else to open(). Nothing happens between presses, so
// the claw keeps spinning whichever way it was last sent. It goes by state(),
// so the first press does the right thing whatever the auton left it doing.
void manualControl();

}  // namespace claw

#endif // __CLAW_H__
