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

// intake(run_ms, true): close once the lidar sees a cup inside.
// cup_closed is set ONLY by the worker (the cup was seen) and cleared by every
// new intake, so the worker never has to write `mode` itself.
static volatile bool close_on_cup = false;
static volatile bool cup_closed = false;
static volatile double cup_seen_at = -1;  // when the cup was confirmed; -1 = not yet
static void (*volatile cup_closed_fn)() = nullptr;  // see onCupClosed()

// The open's torque stop. open_t0 is when the current open began (the first
// claw_torque_ignore_msec of it are not judged); open_stalled latches once it
// fires and is cleared only by the next new open.
static volatile double open_t0 = 0;
static volatile bool open_stalled = false;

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
  return d >= 0 && d < claw_stop_in;
}

State state() { return shown; }

static const char* stateName(State st) {
  switch (st) {
    case State::Open:     return "OPEN";
    case State::Opened:   return "OPENED";
    case State::Closing:  return "CLOSING";
    case State::Closed:   return "SHUT";
    case State::Intaking: return "INTAKE";
    case State::Holding:  return "HOLD";
    default:              return "STOPPED";
  }
}

// ============================================================================
// The worker
// ============================================================================

/*
 * clawTask
 * THREAD. Applies `mode` every tick. "Shut" = claw_close_msec since close_t0.
 *   Open   -> forward, 12 V -- until the torque stop: past the first
 *             claw_torque_ignore_msec, the torque at or above
 *             claw_open_stop_torque_nm for claw_torque_confirm_msec straight
 *             stops it (hold), latched until the next new open. The lidar is
 *             never read here, so an open always opens.
 *   Close  -> reverse until shut, then stop(hold). A timed intake() past its
 *             end is treated as this: rollers off, claw held shut.
 *   Intake -> reverse, closing and then running the rollers.
 *   Stop   -> stop(hold).
 * Close and Intake both stop (hold) while a piece is inside claw_stop_in, from
 * the first tick, shut or not. No latch: if the piece goes, they start again.
 * Every stop holds; nothing here coasts.
 * Re-commanding a spin or a stop every tick is idempotent on the motor. The
 * worker never writes `mode`, so it cannot race a command.
 */
static void clawTask() {
  double over_since = -1;  // when the open's torque went over the line; -1 = not over
  double cup_since = -1;   // when the lidar first saw a cup inside; -1 = not seeing one
  while (true) {
    Mode m = mode;
    double now = Brain.timer(msec);
    bool shut = now - close_t0 >= claw_close_msec;
    bool timed_out = m == Mode::Intake && intake_end >= 0 && now >= intake_end;
    bool touching = hasPiece();

    // intake(.., true): once shut, a cup inside the lidar window for
    // claw_cup_confirm_msec latches cup_closed, which turns this intake into
    // a close (rollers off, claw held shut).
    if (m == Mode::Intake && close_on_cup && !cup_closed && cup_seen_at >= 0) {
      // Cup already seen: keep intaking until the delay is up, then close.
      if (now - cup_seen_at >= claw_cup_close_delay_msec) {
        cup_closed = true;
        printf("claw: %.0f ms after the cup -> intake switches to close\n",
               claw_cup_close_delay_msec);
      }
    } else if (m == Mode::Intake && close_on_cup && !cup_closed && shut) {
      double d = sensorIn();
      if (d >= claw_cup_min_in && d <= claw_cup_max_in) {
        if (cup_since < 0) cup_since = now;
        if (now - cup_since >= claw_cup_confirm_msec) {
          cup_seen_at = now;
          printf("claw: cup inside (lidar %.2f in), closing in %.0f ms\n", d,
                 claw_cup_close_delay_msec);
          void (*fn)() = cup_closed_fn;  // onCupClosed(): right away, not after the delay
          if (fn) fn();
        }
      } else {
        cup_since = -1;
      }
    } else {
      cup_since = -1;
    }

    if (m == Mode::Open) {
      // The torque has to stay over the line for claw_torque_confirm_msec, so
      // one spike does not stop it part-open.
      if (!open_stalled && now - open_t0 >= claw_torque_ignore_msec &&
          claw_motor.torque(Nm) >= claw_open_stop_torque_nm) {
        if (over_since < 0) over_since = now;
        if (now - over_since >= claw_torque_confirm_msec) open_stalled = true;
      } else {
        over_since = -1;
      }
      if (open_stalled) {
        claw_motor.stop(hold);
        shown = State::Opened;
      } else {
        claw_motor.spin(fwd, CLAW_VOLTS, volt);
        shown = State::Open;
      }
    } else if (m == Mode::Intake && cup_closed) {
      // intake(.., true) after the pin is inside: rollers off, motor COAST
      // (the ratchet keeps the claw shut). The one place the claw coasts.
      claw_motor.stop(coast);
      shown = State::Closed;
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
      claw_motor.spin(vex::directionType::rev, CLAW_VOLTS, volt);
      shown = shut ? State::Intaking : State::Closing;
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
  if (mode == Mode::Open) return;  // already opening: keep its torque stop
  open_t0 = Brain.timer(msec);     // BEFORE the mode, as beginShut()
  open_stalled = false;
  mode = Mode::Open;
}

static void setClose() {
  start();
  if (mode == Mode::Close) return;
  beginShut();
  mode = Mode::Close;
}

static void setIntake(double run_ms, bool close_cup) {
  start();
  if (mode == Mode::Intake && run_ms < 0 && intake_end < 0 &&
      close_on_cup == close_cup) return;  // repeat
  cup_closed = false;
  cup_seen_at = -1;
  close_on_cup = close_cup;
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

void intake(double run_ms, bool close_cup) {
  score_pending = false;
  setIntake(run_ms, close_cup);
}

void onCupClosed(void (*fn)()) { cup_closed_fn = fn; }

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

void score(double min_ms, double max_ms) {
  setOpen();
  score_pending = true;
  afterNextMove(closeAfterScore);

  // Wait for the claw to open: at least min_ms, then until it reports fully
  // open, max_ms at most.
  double t0 = Brain.timer(msec);
  while (Brain.timer(msec) - t0 < max_ms &&
         (Brain.timer(msec) - t0 < min_ms || state() != State::Opened)) {
    wait(10, msec);
  }
  if (max_ms > 0) {
    printf("claw: score | %s after %.0f ms, torque %.2f Nm\n",
           state() == State::Opened ? "OPENED" : "NOT open (timed out)",
           Brain.timer(msec) - t0, claw_motor.torque(Nm));
  }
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
 * claw is still open from the grabOnSight(); if something since commanded it
 * otherwise, that command wins and the claw is left alone -- and return
 * grab_ends_move. One reading is enough: every tick spent confirming it is
 * more ground covered past the piece. Fires once: when the move keeps going,
 * the rest of it is false.
 */
static bool grabIfSeen() {
  if (grabbed) return false;
  double d = sensorIn();
  if (d < 0 || d > grab_within_in) return false;
  grabbed = true;
  if (mode == Mode::Open) close();
  telemetry::clawGrab(d, grab_within_in, grab_ends_move);
  return grab_ends_move;
}

void grabOnSight(bool end_move, double within_in) {
  grab_within_in = within_in < 0 ? claw_piece_in : within_in;
  grab_ends_move = end_move;
  grabbed = false;
  open();  // open through the approach; the sighting closes it
  if (!claw_sensor.installed()) {
    printf("# claw::grabOnSight: claw_sensor not plugged in -- the next move drives to its target\n");
  }
  stopNextMoveWhen(grabIfSeen);
}

// ============================================================================
// Driver control
// ============================================================================

// Enabled driver control -- or no competition switch at all, which reads the
// same. The same check macros.cpp uses.
static bool driverEnabled() {
  uint32_t comp = vexCompetitionStatus();
  return !(comp & V5_COMP_BIT_EBL) && !(comp & V5_COMP_BIT_MODE);
}

/*
 * manualControl
 * THREAD. Each R2 PRESS (rising edge) alternates: from open to intake(), from
 * anything else to open(). It goes by what the claw is doing rather than a
 * toggle kept here, so the first press does the right thing whatever the auton
 * left it in -- and, with nothing commanded yet, the first press opens.
 *
 * EXACTLY ONE OF THESE MAY RUN. driver.cpp starts it once per program run
 * (`static thread`): two would each see the same press, the second reading
 * the first one's open() a tick later and turning it straight back into an
 * intake() -- the claw would flick open and stay shut. Because it outlives the
 * driver period, it ignores R2 outside enabled driver control.
 */
void manualControl() {
  bool r2_was_down = false;
  while (true) {
    bool r2 = controller_1.ButtonR2.pressing();
    if (r2 && !r2_was_down && driverEnabled()) {
      State was = state();
      bool opening = mode == Mode::Open;  // commanded, stopped or not
      if (opening) {
        intake(-1, true);  // intake, then closed (coast) once a pin is inside
      } else {
        open();
      }
      // One line per press, for checking the toggle on the robot.
      printf("claw: R2 press, was %s -> %s, lidar %.1f in, torque %.2f Nm\n",
             stateName(was), opening ? "intake" : "open", sensorIn(),
             claw_motor.torque(Nm));
    }
    r2_was_down = r2;
    wait(button_poll_msec, msec);
  }
}

}  // namespace claw
