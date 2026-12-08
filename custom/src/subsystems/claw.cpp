/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/claw.cpp                                                       */
/*                                                                            */
/*  The ratchet claw: one 11 W motor that opens forward and, in reverse,       */
/*  closes and then runs the rollers. See subsystems/claw.h.                  */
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

State state() { return shown; }

static const char* stateName(State st) {
  switch (st) {
    case State::Open:     return "OPEN";
    case State::Opened:   return "OPENED";
    case State::Closing:  return "CLOSING";
    case State::Closed:   return "SHUT";
    case State::Intaking: return "INTAKE";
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
 *             stops it (hold), latched until the next new open.
 *   Close  -> reverse until shut, then stop(hold). A timed intake() past its
 *             end is treated as this: rollers off, claw held shut.
 *   Intake -> reverse, closing and then running the rollers.
 *   Stop   -> stop(hold).
 * Every stop holds; nothing here coasts.
 * Re-commanding a spin or a stop every tick is idempotent on the motor. The
 * worker never writes `mode`, so it cannot race a command.
 */
static void clawTask() {
  double over_since = -1;  // when the open's torque went over the line; -1 = not over
  while (true) {
    Mode m = mode;
    double now = Brain.timer(msec);
    bool shut = now - close_t0 >= claw_close_msec;
    bool timed_out = m == Mode::Intake && intake_end >= 0 && now >= intake_end;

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

void score(double min_ms, double max_ms) {
  // The robot's lean at the moment of release, for the log line below. Pitch
  // and roll both, since which one is "forward" depends on how the IMU sits.
  double tilt_pitch = inertial_sensor.pitch();
  double tilt_roll = inertial_sensor.roll();
  double tilt_rate = fmax(fabs(inertial_sensor.gyroRate(xaxis, dps)),
                          fabs(inertial_sensor.gyroRate(yaxis, dps)));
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
    // T+ is when the claw finished opening: the end of the delivery.
    printf("claw: score T+%.2f | %s after %.0f ms, torque %.2f Nm | at release: "
           "pitch %+.1f roll %+.1f deg, rocking %.0f deg/s\n",
           telemetry::runSeconds(),
           state() == State::Opened ? "OPENED" : "NOT open (timed out)",
           Brain.timer(msec) - t0, claw_motor.torque(Nm), tilt_pitch,
           tilt_roll, tilt_rate);
  }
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
        intake();  // close, then rollers until the next press
      } else {
        open();
      }
      // One line per press, for checking the toggle on the robot.
      printf("claw: R2 press, was %s -> %s, torque %.2f Nm\n",
             stateName(was), opening ? "intake" : "open",
             claw_motor.torque(Nm));
    }
    r2_was_down = r2;
    wait(button_poll_msec, msec);
  }
}

}  // namespace claw
