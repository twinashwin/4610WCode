/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/intake.h                                                       */
/*                                                                            */
/*  The intake roller. Owns intake_motor and nothing else.                    */
/*                                                                            */
/*  This used to be part of the cascade subsystem, because the intake was     */
/*  mechanically ratcheted to the lift and the two could only ever be         */
/*  commanded together. That ratchet is gone -- the intake now runs           */
/*  independently of lift height, so it is its own subsystem with its own     */
/*  motor and its own buttons.                                                */
/*                                                                            */
/*  It does not decide its own speed. The speed comes from                    */
/*  colorsort::intakePower(), so the color sorter can slow, stop and reverse  */
/*  the roller mid-flip without fighting the driver for the motor. What the   */
/*  driver's buttons choose is which color to KEEP, not how fast to run.      */
/*                                                                            */
/*  Autons do not press buttons, so they get loadUntilPiece(): run the roller  */
/*  forward until post_flip_sensor sees the piece, then stop. It runs on its   */
/*  own thread so the routine can keep driving while the piece feeds in.       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __INTAKE_H__
#define __INTAKE_H__

namespace intake {

// THREAD. The driver's intake loop:
//   R1   -> intake, sorting for our alliance color
//   Down -> reverse the roller at full power, no sorting
//   none -> stop
// R1 always means "our color", so it is correct on either alliance without the
// driver thinking about it.
//
// THE DRIVER HAS NO NEUTRAL-PIN BUTTON. Y was it -- the same roller, the sorter
// set to yellow instead -- and Y is the cascade's 2.5" macro now. It was the
// only caller of colorsort::setExpected(Yellow) anywhere, so what the driver
// gives up is the ability to KEEP a yellow pin: R1 intakes it and the sorter
// flips it straight back out. Right and Up are still unbound if this wants a
// button again.
//
// Down wins over R1, and does not go through colorsort::intakePower() at all.
// It is the eject/unjam command: the driver is overriding the sorter, so the
// sorter does not get a say in the speed.
void manualControl();

// True while the driver is commanding the roller, in either direction. Says
// nothing about which way it is turning.
bool isRunning();

// ===== Auto-load (autons) =====
//
// Spin the roller forward until post_flip_sensor sees a piece, then stop it.
//
// NON-BLOCKING: it hands the job to a worker thread and returns immediately, so
// the routine that called it keeps driving, turning and lifting while the piece
// feeds in. That is the whole point -- a blocking version would idle the robot
// for however long the piece takes to arrive.
//
//   intake::loadUntilPiece();          // starts feeding
//   moveToPoint(46, 21, -1, 1500);     // robot drives while it loads
//   intake::waitForLoad();             // only if the next move needs the piece in
//
// timeout_ms bounds the attempt so a piece that never arrives cannot leave the
// roller spinning for the rest of the auton; 0 means no timeout. Stopping on
// timeout is deliberate -- a stalled roller with a jammed piece is worse than
// an empty intake. Ask sawPiece() which of the two happened.
//
// Only one load runs at a time: calling this again restarts it with the new
// power and timeout. A driver intake button (isRunning()) cancels a load in
// progress, so the two never fight over the motor during driver control.
void loadUntilPiece(double power_pct = 100, int timeout_ms = 3000);

// True from the moment loadUntilPiece() is called until the roller stops,
// whether it stopped on the sensor, on the timeout, or on a cancel.
bool isLoading();

// True if the last load ended because post_flip_sensor saw the piece; false if
// it timed out or was cancelled. Meaningless while isLoading().
bool sawPiece();

// Give up on the load in progress and stop the roller. Safe to call when no
// load is running.
void cancelLoad();

// Block until the load in progress finishes. Returns sawPiece(). Returns at
// once if no load is running.
bool waitForLoad();

}  // namespace intake

#endif // __INTAKE_H__
