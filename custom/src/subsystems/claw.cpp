/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/claw.cpp                                                       */
/*                                                                            */
/*  The ratchet claw: one 5.5 W motor that opens forward and, in reverse,      */
/*  closes and then runs the rollers, and a lidar that stops the rollers on a  */
/*  piece. See subsystems/claw.h.                                             */
/*                                                                            */
/*  Callers write `mode` (and its times); the worker is the ONLY thing that    */
/*  commands the motor, once a tick, so every rule runs the same whoever       */
/*  asked.                                                                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "subsystems/claw.h"
#include "telemetry.h"

namespace claw {

static const double CLAW_VOLTS = 12;

// What was asked for. volatile: the driver thread, an auton, a move's stop
// condition and a move's end callback all write these, and the worker reads
// them.
//
// close_t0 is when the claw last started shutting -- the claw counts as shut
// claw_close_msec after it. A close() or intake() that finds the claw already
// shut or shutting keeps it, so switching between the two never re-runs the
// close. intake_end is when a timed intake() stops the rollers; -1 = never.
enum class Mode { Stop, Open, Close, Intake };
static volatile Mode mode = Mode::Stop;
static volatile double close_t0 = 0;
static volatile double intake_end = -1;

// What the worker last did, for state().
static volatile State shown = State::Stopped;

// ============================================================================
// Reading it
// ============================================================================

double sensorIn() {
  if (!claw_sensor.isObjectDetected()) return -1;
  return claw_sensor.objectDistance(inches);
}

bool hasPiece() {
  double d = sensorIn();
  return d >= 0 && d < claw_piece_in;
}

State state() { return shown; }

// ============================================================================
// The worker
// ============================================================================

/*
 * clawTask
 * THREAD. Applies `mode` every tick. "Shut" = claw_close_msec since close_t0.
 *   Open   -> forward, 12 V.
 *   Close  -> reverse until shut, then stop(hold). A timed intake() past its
 *             end is treated as this: rollers off, claw held shut.
 *   Intake -> reverse -- except, once shut, stop(hold) while a piece is
 *             inside claw_piece_in. No latch: if the piece goes, the rollers
 *             start again.
 *   Stop   -> stop(hold).
 * A pincup inside claw_stop_in (1 in) stops the motor (hold) whenever it would
 * spin closed -- close, intake, or still shutting, shut or not. Opening is
 * never stopped by it, so a piece can always be let go of.
 * Re-commanding a spin or a stop every tick is idempotent on the motor. The
 * worker never writes `mode`, so it cannot race a command.
 */
static void clawTask() {
  while (true) {
    Mode m = mode;
    double now = Brain.timer(msec);
    bool shut = now - close_t0 >= claw_close_msec;
    bool timed_out = m == Mode::Intake && intake_end >= 0 && now >= intake_end;
    double d = sensorIn();
    bool touching = d >= 0 && d < claw_stop_in;

    if (m == Mode::Open) {
      claw_motor.spin(fwd, CLAW_VOLTS, volt);
      shown = State::Open;
    } else if (touching && (m == Mode::Close || m == Mode::Intake)) {
      claw_motor.stop(hold);
      shown = State::Holding;
    } else if (m == Mode::Close || timed_out) {
      if (shut) {
        claw_motor.stop(hold);
        shown = State::Closed;
      } else {
        claw_motor.spin(vex::directionType::rev, CLAW_VOLTS, volt);
        shown = State::Closing;
      }
    } else if (m == Mode::Intake) {
      if (shut && hasPiece()) {
        claw_motor.stop(hold);
        shown = State::Holding;
      } else {
        claw_motor.spin(vex::directionType::rev, CLAW_VOLTS, volt);
        shown = shut ? State::Intaking : State::Closing;
      }
    } else {
      claw_motor.stop(hold);
      shown = State::Stopped;
    }
    wait(motion_tick_msec, msec);
  }
}

void start() {
  static thread worker = thread(clawTask);  // `static` = exactly once
}

// ============================================================================
// Commands
// ============================================================================

// A score() is waiting for its move off the goal to end. Every public command
// clears it, so a newer command always beats the pending close.
static volatile bool score_pending = false;

// The claw is shut or shutting: a close() or intake() is in force, so its
// close_t0 still describes the claw.
static bool shutOrShutting() {
  return mode == Mode::Close || mode == Mode::Intake;
}

// Start the shutting clock -- unless the claw already is shut or shutting.
// Always BEFORE the mode is written, so the worker never sees a close with an
// old start time.
static void beginShut() {
  if (!shutOrShutting()) close_t0 = Brain.timer(msec);
}

static void setOpen() {
  start();
  mode = Mode::Open;
}

static void setClose() {
  start();
  if (mode == Mode::Close) return;
  beginShut();
  mode = Mode::Close;
}

static void setIntake(double run_ms) {
  start();
  if (mode == Mode::Intake && run_ms < 0 && intake_end < 0) return;  // repeat
  beginShut();
  intake_end = run_ms < 0 ? -1 : Brain.timer(msec) + run_ms;
  mode = Mode::Intake;
}

void open() {
  score_pending = false;
  setOpen();
}

void close() {
  score_pending = false;
  setClose();
}

void intake(double run_ms) {
  score_pending = false;
  setIntake(run_ms);
}

void stop() {
  score_pending = false;
  start();
  mode = Mode::Stop;
}

// afterNextMove()'s callback, on the move's thread: the move off the goal is
// over. Does nothing if another claw command came in since the score().
static void closeAfterScore() {
  if (!score_pending) return;
  score_pending = false;
  setClose();
}

void score() {
  setOpen();
  score_pending = true;
  afterNextMove(closeAfterScore);
}

// ============================================================================
// Auto-grab
//
// The check runs on the MOVE's thread, as the condition it hands
// stopNextMoveWhen(), so the tick the piece is seen is the tick the move ends.
// ============================================================================

// What the last grabOnSight() armed: the range in inches, whether the grab
// ends the move, and whether it has fired yet.
static volatile double grab_within_in = 0;
static volatile bool grab_ends_move = false;
static volatile bool grabbed = false;

/*
 * grabIfSeen
 * The stop condition: close() the first tick a piece is in range -- if the
 * claw is open or stopped; shut or intaking, it is left alone -- and return
 * grab_ends_move. One reading is enough: every tick spent confirming it is
 * more ground covered past the piece. Fires once: when the move keeps going,
 * the rest of it is false.
 */
static bool grabIfSeen() {
  if (grabbed) return false;
  double d = sensorIn();
  if (d < 0 || d > grab_within_in) return false;
  grabbed = true;
  if (!shutOrShutting()) close();
  telemetry::clawGrab(d, grab_within_in, grab_ends_move);
  return grab_ends_move;
}

void grabOnSight(bool end_move, double within_in) {
  grab_within_in = within_in < 0 ? claw_piece_in : within_in;
  grab_ends_move = end_move;
  grabbed = false;
  if (!claw_sensor.installed()) {
    printf("# claw::grabOnSight: claw_sensor not plugged in -- the next move drives to its target\n");
  }
  stopNextMoveWhen(grabIfSeen);
}

// ============================================================================
// Driver control
// ============================================================================

/*
 * manualControl
 * THREAD. Each R2 PRESS (rising edge) alternates: from open to intake(), from
 * anything else to open(). It goes by what the claw is doing rather than a
 * toggle kept here, so the first press does the right thing whatever the auton
 * left it in -- and, with nothing commanded yet, the first press opens.
 */
void manualControl() {
  bool r2_was_down = false;
  while (true) {
    bool r2 = controller_1.ButtonR2.pressing();
    if (r2 && !r2_was_down) {
      if (state() == State::Open) {
        intake();
      } else {
        open();
      }
    }
    r2_was_down = r2;
    wait(button_poll_msec, msec);
  }
}

}  // namespace claw
