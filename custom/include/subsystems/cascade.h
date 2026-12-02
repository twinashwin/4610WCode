/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.h                                                      */
/*                                                                            */
/*  The cascade lift. Owns left_cascade, mid_cascade, right_cascade and       */
/*  half_cascade, whose own encoders are the height -- there is no winch       */
/*  sensor any more.                                                          */
/*                                                                            */
/*  HEIGHT CONVENTION: height() is 0 in with the lift resting on the floor     */
/*  and grows as it rises: each motor's degrees turned into inches by its own  */
/*  calibration reading (config/tuning.cpp), and the median of the motors     */
/*  that are plugged in. heightDeg() is the same height in LIFT DEGREES, a     */
/*  blue cascade motor's degrees, the unit the toggle macro and the two end    */
/*  stops are set in. Raising the lift means spin(reverse, ...) on all four.   */
/*                                                                            */
/*  ZEROED at power-on with the lift DOWN (pre-auton), and again only by       */
/*  zeroHere() / zeroAtBottom(), which skills calls. A re-zero with the lift   */
/*  up moves the floor up with it and lets the lift drive past the real one.   */
/*  If the robot was powered on raised, power-cycle it down.                   */
/*                                                                            */
/*  12 V UNLESS A MOVE ASKS FOR LESS. Every move takes a `volts` argument,     */
/*  default 12, for when a slower lift is worth more than a fast one. The      */
/*  driver's L2 (up) is 12 V and L1 (down) 8 V. Too few volts going up and the */
/*  lift stalls against gravity and the move ends on its time limit.           */
/*                                                                            */
/*  THE BOTTOM IS THE ANTI-BACKDRIVE. The lift hangs on a string wound on a    */
/*  winch. Once the lift is resting on the floor, further winch rotation pays  */
/*  string out with no load on it: it goes slack, catches, and re-wraps the    */
/*  OTHER way round the spool. From then on "down" hauls the lift back UP and  */
/*  the height reads ever more negative. So driveLift() -- the one path to the */
/*  motors -- refuses every down command at or below cascade_bottom_deg, for   */
/*  moves and the driver's L1 alike, and holds there instead. The ONE          */
/*  exception is a moveToDeg() with belowFloor set: the toggle macro's stroke, */
/*  which spins the winch past the floor on purpose, to its own target and     */
/*  back (macros.h). (Written for the string winch. Since 2026-11-26 the lift  */
/*  is a CHAIN with a bottom hard stop, and cascade_bottom_deg is -INFINITY.)  */
/*                                                                            */
/*  THE TOP IS THE SAME RULE THE OTHER WAY: every up command at or above       */
/*  cascade_top_deg is refused and the lift holds, so nothing drives it into   */
/*  its hard stop.                                                             */
/*                                                                            */
/*  WHO OWNS THE MOTORS: exactly one of the move worker and manualControl().   */
/*  A move owns them from the call until it ends; the driver's bumpers cancel  */
/*  the move and take over. The loser abandons WITHOUT a final motor command,  */
/*  because the winner is already commanding them on the same tick.            */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __CASCADE_H__
#define __CASCADE_H__

namespace cascade {

// ===== Startup =====

// Spawn the move worker. Idempotent -- pre-auton, autonomous and driver
// control all call it, and so does every move, so a blocking move can never
// wait on a worker that was never started.
void start();

// ===== Reading the lift =====

// Lift degrees: height() over the blue motors' inches per degree. 0 = the
// lift on the floor, negative = the winch past it.
double heightDeg();

// Inches: the median of the plugged-in motors' own estimates. Only as good as
// the calibration readings in config/tuning.cpp.
double height();

// The lift is at or below cascade_bottom_deg: every down command is refused,
// except a below-floor moveToDeg(). Live, no latch -- driving up clears it.
bool atBottom();

// The lift is at or above cascade_top_deg: every up command is refused. Live,
// no latch -- driving down clears it.
bool atTop();

// ===== Commanding a move =====
//
// `volts` is the magnitude the move drives at, 0..12 (the sign comes from the
// direction, so pass it positive either way). All NON-BLOCKING unless
// `blocking` is true, in which case the call returns when THIS move ends --
// arrived, timed out, landed, cancelled or superseded by a newer command.
// Every move that runs to its own end finishes with stop(hold). A newer move
// supersedes an older one immediately.
//
// volts COMES BEFORE blocking: moveTo(20, 1000, true) compiles, and runs at
// 1 V. A blocking move at full speed is moveTo(20, 1000, 12, true).

// Drive to an absolute height, in inches, clamped to 0 below and
// cascade_top_deg above. Bang-bang on height(): it ends when the
// error is inside cascade_move_tolerance_in, when the error changes sign (one
// tick at speed can be wider than the band), on the time limit, or at the
// bottom or top it is driving into.
// moveTo(0) is "go to the floor" and ends on atBottom().
void moveTo(double heightIn, double timeLimitMsec = 3000, double volts = 12,
            bool blocking = false);

// moveTo() relative to where the lift is now.
void moveBy(double deltaIn, double timeLimitMsec = 3000, double volts = 12,
            bool blocking = false);

// A timed move: sign is the direction (+ up, - down), magnitude is
// milliseconds. A descent ends early at the bottom and a raise at the top, so
// give descents a generous duration -- they end on the floor, not on the
// clock. A duration is not a position: what a raise reaches depends on the
// load AND the volts, so prefer to end a cycle at an end of travel where the
// next move can start from something known.
void moveFor(double msec, double volts = 12, bool blocking = false);

// moveTo() in lift degrees with its own arrival band, for the toggle macro
// (macros.h). Ends inside `toleranceDeg` of `deg`, or the tick it crosses it
// (0 = drive until it gets there), on the time limit, or at the end of travel
// it is driving into. Clamped to cascade_top_deg above, and to 0 below unless
// `belowFloor`.
//
// belowFloor LIFTS THE BOTTOM REFUSAL FOR THIS MOVE ONLY: it may drive down
// past cascade_bottom_deg to a negative target, the lift staying on the floor
// while the winch pays out string. The toggle macro's stroke asks for it, and
// nothing else should; the next move and the driver's L1 are back behind the
// floor.
void moveToDeg(double deg, double toleranceDeg, double timeLimitMsec,
               double volts, bool belowFloor, bool blocking = false);

// Drive the lift DOWN onto its bottom hard stop at `volts` until the motors
// stall (or timeLimitMsec), then zero the encoders there. BLOCKING. Only safe
// because the cascade is now a CHAIN with a hard stop (2026-11-26); on the old
// string winch this would have unwound the string. skills() runs it in a
// background thread right after delivery 1.
void zeroAtBottom(double volts = 4, double timeLimitMsec = 800);

// Reset the lift's zero where it is now, WITHOUT moving it. Use only when the
// lift is known to be at the bottom (e.g. the start of an auton).
void zeroHere();

// Two-stage drop for scoring on a stack. BLOCKING.
//   1. Down at speed1 volts until the lift is at height inches.
//   2. Then down at speed2 volts the rest of the way.
// Ends the moment the motors stop moving (it landed on a pin or the floor) --
// it holds there -- or when timeLimitMsec runs out, whichever comes first.
// Example: cascade::dropUntilStopped(10, 12, 6, 1000);
//          full 12 V down to 10 in, then 6 V until it lands, 1 s at most.
void dropUntilStopped(double height, double speed1, double speed2,
                      double timeLimitMsec);

// Abandon the current move WITHOUT touching the motors. The caller owns them
// now and must command them itself.
void cancelMove();

// A move owns the motors right now.
bool isMoving();

// Goes up by one with every move command (moveTo, moveToDeg, moveBy,
// moveFor). Read it, and later compare, to ask "has anyone commanded the lift
// since?" -- driveThroughGrab()'s background lift uses it to step aside.
int commandCount();

// The last move was cancelled by cancelMove() -- a driver bumper, normally --
// rather than ending on its own. Stays true until the next move is commanded,
// so a caller polling isMoving() can tell "my move finished" from "the driver
// took the lift".
bool wasCancelled();

// ===== Driver control =====

// THREAD. L2 = up at 12 V, refused at the top. L1 = down at 12 V, refused at
// the bottom. Either bumper cancels a running move. Neither pressed =
// stop(hold), unless a move owns the motors.
void manualControl();

// ===== Telemetry =====

// Inches the active height move aims for; -1 for a timed move. Test
// isTimedMove() rather than the sign: a below-floor moveToDeg() aims below 0.
double targetHeight();

// The latest move is (or was) a timed one, so targetHeight() is no height.
bool isTimedMove();

// Volts of the most recent command: + up, - down, 0 when stopped.
double lastOutput();

}  // namespace cascade

#endif // __CASCADE_H__
