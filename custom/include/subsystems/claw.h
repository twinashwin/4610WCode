/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/claw.h                                                         */
/*                                                                            */
/*  The ratchet claw. Owns claw_motor, ONE 5.5 W motor. No sensor.            */
/*                                                                            */
/*  ONE MOTOR DOES IT ALL. Forward opens the claw. Reverse closes it, and once */
/*  it is shut, more reverse runs the rollers. Nothing measures "shut", so it  */
/*  is a TIME: claw_close_msec of reverse from open. close() stops there;      */
/*  intake() keeps going, and that is the rollers.                             */
/*                                                                            */
/*  A STALL STOPS IT OPENING. While opening, the motor's torque staying above  */
/*  claw_open_stop_torque_nm -- the claw all the way open and pushing -- stops */
/*  it until the next command.                                                */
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
// climbs past claw_open_stop_torque_nm and it stops and holds.
void open();

// Close, WITHOUT intaking: reverse at 12 V until the claw has had
// claw_close_msec to shut, then stop and hold. Already shut (after an intake()
// or a finished close()), it holds at once, which also stops the rollers.
void close();

// Close if it is not already shut, then run the rollers: reverse at 12 V.
// run_ms < 0 (the default) runs until the next claw command; run_ms >= 0
// stops the rollers that many ms after this call and holds the claw shut --
// intake(1000). Repeating an untimed intake() while one runs changes nothing.
void intake(double run_ms = -1);

// Stop, and hold.
void stop();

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
//   Stopped   stop(), or nothing commanded yet
enum class State { Stopped, Open, Opened, Closing, Closed, Intaking };
State state();

// ===== Driver control =====

// THREAD. Each R2 PRESS (rising edge, not hold) alternates between the two
// states: OPEN (open(): constantly opening, until the torque stop) and INTAKE
// (intake(): closing, then running the rollers until the next press). It goes
// by what was last COMMANDED, not by whether a stop has fired: a press after
// the torque stop always intakes.
void manualControl();

}  // namespace claw

#endif // __CLAW_H__
