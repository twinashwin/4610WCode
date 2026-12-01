/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.cpp                                                    */
/*                                                                            */
/*  The cascade lift: four motors on a chain (a string winch until            */
/*  2026-11-26), their own encoders for the height, 12 V unless a move asks   */
/*  for less. See subsystems/cascade.h for the conventions and the            */
/*  anti-backdrive rule.                                                      */
/*                                                                            */
/*  WHAT USED TO BE HERE (archive/custom/src/subsystems/cascade.cpp): a lidar  */
/*  that could only see the bottom three inches, a PID for the band it could   */
/*  see, timed moves for everything above it, a Y-button park macro, a raw     */
/*  mode for when the lidar died, and dropToPin(). The winch sensor that       */
/*  replaced it saw the whole travel, so all of that went with the lidar; the  */
/*  motor encoders that replaced the winch sensor (2026-11-08) see it too.     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "subsystems/cascade.h"
#include <algorithm>
#include <cmath>

namespace cascade {

// The most any command drives at: the driver's bumpers always, and a move's
// `volts` is capped to it.
static const double LIFT_VOLTS = 12;
// Driver L1 (manual down) speed. Slower than up so the lift doesn't slam down.
static const double MANUAL_DOWN_VOLTS = 8;

// How long a blocking call keeps waiting past the move's own time limit before
// giving up. The worker enforces the real limit; this is the safety net so a
// stuck worker cannot hang an auton.
static const double BLOCK_GRACE_MSEC = 500;

// targetHeight() while a timed move runs: a duration has no height target.
static const double TIMED_TARGET = -1;

// ============================================================================
// Command handoff
//
// A caller writes the parameters, sets `moving`, then bumps cmd_gen. The worker
// latches the generation it picked up and abandons the moment cmd_gen changes
// under it or `cancelled` goes true. volatile: these cross threads.
// ============================================================================

static volatile double timeout_ms = 3000;
static volatile int cmd_gen = 0;
static volatile bool cancelled = false;
static volatile double target_in = 0;
static volatile double move_tol_in = 0;     // arrival band of this height move
static volatile bool below_floor = false;   // this move may go past the floor
static volatile bool deg_move = false;      // asked in degrees (the log line)
static volatile bool timed_move = false;
static volatile double drive_dir = 1;
static volatile double move_volts = LIFT_VOLTS;
static volatile double last_output = 0;
static volatile bool moving = false;

// ============================================================================
// Reading the lift
// ============================================================================

// Each lift motor and the calibration reading that turns its degrees into
// inches (config/tuning.cpp). This table, liftSpin() and liftStop() are the
// only places in the subsystem that name a motor.
struct LiftEncoder { motor* m; const double* ref_deg; };
static const LiftEncoder lift_encoders[] = {
  {&left_cascade, &cascade_left_ref_deg},
  {&mid_cascade, &cascade_mid_ref_deg},
  {&right_cascade, &cascade_right_ref_deg},
  {&half_cascade, &cascade_half_ref_deg},
};
static const int LIFT_MOTORS = sizeof(lift_encoders) / sizeof(lift_encoders[0]);

// Inches per lift degree: the three BLUE motors' mean, so a lift degree is a
// blue motor's degree. Only for the settings and readouts kept in degrees.
static double inPerDeg() {
  return cascade_ref_in * 3 /
         (cascade_left_ref_deg + cascade_mid_ref_deg + cascade_right_ref_deg);
}

/*
 * height
 * The median of every plugged-in motor's own height estimate, in inches.
 *
 * MEDIAN, NOT MEAN: four motors means one can be wrong -- a gear skipping, or
 * a motor that lost power for a moment and came back counting from 0 -- and a
 * mean would drag the whole height with it. With all four in, the median is
 * the mean of the middle two, so one bad reading at either end is ignored.
 *
 * Every motor counts DOWN going up -- the lift rises on spin(reverse), and
 * the reversed flags make that the same direction of count for all four --
 * hence the minus. No motor plugged in reads 0, but then nothing can move.
 */
double height() {
  double in[LIFT_MOTORS];
  int n = 0;
  for (const LiftEncoder& e : lift_encoders) {
    if (!e.m->installed()) continue;
    in[n++] = -e.m->position(degrees) * cascade_ref_in / *e.ref_deg;
  }
  if (n == 0) return 0;
  std::sort(in, in + n);
  return (n % 2) ? in[n / 2] : (in[n / 2 - 1] + in[n / 2]) / 2;
}

double heightDeg() { return height() / inPerDeg(); }

// <= on purpose: exactly 0 (fresh from pre-auton) and negative (the string has
// gone slack) both count as the bottom.
bool atBottom() { return heightDeg() <= cascade_bottom_deg; }

bool atTop() { //return heightDeg() >= cascade_top_deg; 
  return false;}

// ============================================================================
// The motors
//
// Nothing outside this section may spin the cascade motors. liftSpin(),
// liftStop() and lift_encoders above are the ONLY lines in the subsystem that
// name a motor, so a motor added to or removed from the lift is a change in
// config/devices, config/tuning (its calibration reading) and those three
// places, nowhere else. Every command goes through driveLift(), except
// zeroAtBottom() and dropUntilStopped(), which drive liftSpin() straight
// down, past both refusals.
// ============================================================================

// Positive volts = up = reverse. See the height convention in cascade.h.
static void liftSpin(double volts) {
  left_cascade.spin(reverse, volts, volt);
  mid_cascade.spin(reverse, volts, volt);
  right_cascade.spin(reverse, volts, volt);
  half_cascade.spin(reverse, volts, volt);
}

static void liftStop(brakeType mode) {
  left_cascade.stop(mode);
  mid_cascade.stop(mode);
  right_cascade.stop(mode);
  half_cascade.stop(mode);
}

// Sum of every lift motor's |rpm|, plugged in or not. The stall checks in
// zeroAtBottom() and dropUntilStopped() divide it by the motor count.
static double liftSpeedSum() {
  double v = 0;
  for (const LiftEncoder& e : lift_encoders) v += fabs(e.m->velocity(rpm));
  return v;
}

// Make wherever the lift is now height 0.
static void liftZeroEncoders() {
  for (const LiftEncoder& e : lift_encoders) e.m->resetPosition();
}

/*
 * driveLift
 * THE SOLE PATH TO THE CASCADE MOTORS. Positive raises, negative lowers.
 *
 * TWO REFUSALS, ONE AT EACH END OF TRAVEL. Down at or below cascade_bottom_deg
 * is the anti-backdrive: the motors are zeroed at the floor, so that is exactly
 * "the string is about to go slack and re-wrap". Up at or above
 * cascade_top_deg keeps the lift off its hard stop.
 *
 * stop(hold) rather than a bare return: spin() latches, so a caller that was
 * driving a tick ago is still driving unless something stops it. hold every
 * tick is idempotent, so a driver leaning on a bumper at either end does not
 * strobe the motors, and hold keeps the string taut.
 *
 * `belowFloor` waives the bottom refusal and nothing else. Only the worker
 * passes it, and only for a moveToDeg() that asked for it -- the toggle
 * macro's stroke, bounded by its own target.
 */
static void driveLift(double volts, bool belowFloor = false) {
  if ((volts < 0 && atBottom() && !belowFloor) || (volts > 0 && atTop())) {
    liftStop(hold);
    return;
  }
  liftSpin(volts);
}

// ============================================================================
// Commanding a move
// ============================================================================

// Wait for the move with generation my_gen to end: the worker clears `moving`
// when it finishes, cancelMove() clears it early, and a newer command changes
// cmd_gen. Any of those releases the waiter.
static void waitForMove(int my_gen, double limit_ms) {
  double t0 = Brain.timer(msec);
  while (moving && cmd_gen == my_gen &&
         Brain.timer(msec) - t0 <= limit_ms + BLOCK_GRACE_MSEC) {
    wait(motion_tick_msec, msec);
  }
}

// A move's volts as a magnitude, capped at LIFT_VOLTS. The direction comes
// from the move, so a negative argument means the same as a positive one.
static double moveVolts(double volts) { return fmin(fabs(volts), LIFT_VOLTS); }

// What moveTo() and moveToDeg() share: publish a height move, already clamped
// and in inches, and wait for it if asked.
static void startHeightMove(double heightIn, double tolIn, double timeLimitMsec,
                            double volts, bool belowFloor, bool inDeg,
                            bool blocking) {
  start();  // never wait on a worker that does not exist
  target_in = heightIn;
  move_tol_in = tolIn;
  below_floor = belowFloor;
  deg_move = inDeg;
  timeout_ms = timeLimitMsec;
  move_volts = moveVolts(volts);
  timed_move = false;
  cancelled = false;
  moving = true;  // BEFORE the generation bump, so a poller sees it at once
  cmd_gen = cmd_gen + 1;
  int my_gen = cmd_gen;
  if (blocking) waitForMove(my_gen, timeLimitMsec);
}

void moveTo(double heightIn, double timeLimitMsec, double volts, bool blocking) {
  if (heightIn < 0) heightIn = 0;
  double top_in = cascade_top_deg * inPerDeg();
  if (heightIn > top_in) heightIn = top_in;
  startHeightMove(heightIn, cascade_move_tolerance_in, timeLimitMsec, volts,
                  false, false, blocking);
}

void moveToDeg(double deg, double toleranceDeg, double timeLimitMsec,
               double volts, bool belowFloor, bool blocking) {
  if (deg < 0 && !belowFloor) deg = 0;
  if (deg > cascade_top_deg) deg = cascade_top_deg;
  // heightDeg() is height() / inPerDeg(), so this is the same target the
  // worker compares in inches.
  startHeightMove(deg * inPerDeg(), fabs(toleranceDeg) * inPerDeg(),
                  timeLimitMsec, volts, belowFloor, true, blocking);
}

void moveBy(double deltaIn, double timeLimitMsec, double volts, bool blocking) {
  moveTo(height() + deltaIn, timeLimitMsec, volts, blocking);
}

void moveFor(double msec_run, double volts, bool blocking) {
  start();
  drive_dir = (msec_run >= 0) ? 1 : -1;
  timeout_ms = fabs(msec_run);
  move_volts = moveVolts(volts);
  target_in = TIMED_TARGET;
  below_floor = false;  // a timed descent always stops at the floor
  deg_move = false;
  timed_move = true;
  cancelled = false;
  moving = true;
  cmd_gen = cmd_gen + 1;
  int my_gen = cmd_gen;
  if (blocking) waitForMove(my_gen, fabs(msec_run));
}

void cancelMove() {
  cancelled = true;
  moving = false;
}

// For the CHAIN cascade (2026-11-26), which has a hard stop at the bottom;
// the old string winch had none. Drives down at low volts until the motors
// stall on the hard stop, then zeroes the encoders there. Blocking; see
// cascade.h.
void zeroAtBottom(double volts, double timeLimitMsec) {
  start();
  cancelMove();                 // take the motors from any move
  double t0 = Brain.timer(msec);
  double still_since = -1;
  const char* why = "timeout";
  while (Brain.timer(msec) - t0 <= timeLimitMsec) {
    liftSpin(-fabs(volts));     // straight to the motors: past the floor
                                // refusal, which is what we are resetting
    double v = liftSpeedSum();
    // Give it 150 ms to get moving before a stopped lift counts as stalled.
    if (Brain.timer(msec) - t0 >= 150 && v / 4 < 5) {
      if (still_since < 0) still_since = Brain.timer(msec);
      if (Brain.timer(msec) - still_since >= 80) { why = "stalled"; break; }
    } else {
      still_since = -1;
    }
    wait(motion_tick_msec, msec);
  }
  double before_in = height();
  liftStop(hold);
  liftZeroEncoders();
  printf("cascade: zeroAtBottom @ %g V | read %.2f in at the stop, now 0 | %.0f ms | %s\n",
         volts, before_in, Brain.timer(msec) - t0, why);
}

// Reset the lift's zero right where it is -- no motion. Only correct when the
// lift really is at the bottom.
void zeroHere() {
  start();
  cancelMove();
  liftStop(hold);
  liftZeroEncoders();
  printf("cascade: zeroHere | lift assumed at the bottom, now 0\n");
}

// Two-stage drop for scoring on a stack (see cascade.h). Not used yet:
// speed1 down to height, then speed2 the rest of the way, ending the moment
// the lift stops moving (landed on a pin or the floor) or on the time limit.
void dropUntilStopped(double height_in, double speed1, double speed2,
                      double timeLimitMsec) {
  start();
  cancelMove();                       // take the motors from any move
  const double grace_ms = 150;        // let it start moving before checking
  const double still_rpm = 5;         // average |rpm| below this = not moving
  const double still_ms = 60;         // ...for this long = stopped
  double t0 = Brain.timer(msec);
  double phase_t0 = t0;
  double still_since = -1;
  bool slow = height() <= height_in;
  double start_in = height();
  double slow_at_in = slow ? start_in : 0;
  const char* why = "timeout";
  while (Brain.timer(msec) - t0 <= timeLimitMsec) {
    if (!slow && height() <= height_in) {
      slow = true;                    // stage 2: past the threshold
      slow_at_in = height();
      phase_t0 = Brain.timer(msec);   // fresh grace so the slowdown itself
      still_since = -1;               // isn't mistaken for a stop
    }
    liftSpin(slow ? -fabs(speed2) : -fabs(speed1));
    double v = liftSpeedSum() / 4;
    double now = Brain.timer(msec);
    if (now - phase_t0 >= grace_ms && v < still_rpm) {
      if (still_since < 0) still_since = now;
      if (now - still_since >= still_ms) { why = "stopped"; break; }
    } else {
      still_since = -1;
    }
    wait(motion_tick_msec, msec);
  }
  liftStop(hold);
  printf("cascade: dropUntilStopped | %.2f -> %.2f in, %g V then %g V below %.2f in (slowed at %.2f) | %.0f ms | %s\n",
         start_in, height(), fabs(speed1), fabs(speed2), height_in, slow_at_in,
         Brain.timer(msec) - t0, why);
}

bool isMoving() { return moving; }
int commandCount() { return cmd_gen; }
bool wasCancelled() { return cancelled; }
double targetHeight() { return target_in; }
bool isTimedMove() { return timed_move; }
double lastOutput() { return last_output; }

// ============================================================================
// The worker
// ============================================================================

/*
 * moveTask
 * THREAD. Picks up each new command and drives it to its end.
 *
 * A HEIGHT move is bang-bang at move_volts toward target_in. It ends inside
 * the arrival band, or the moment the error changes sign: at speed one tick of
 * travel can be wider than the band, and without the sign test the lift would
 * step over the target and drive on to its timeout. A TIMED move drives in its
 * direction until the clock runs out. Either kind ends early at the end of
 * travel it is driving into -- driveLift() has already swallowed the command;
 * ending the move as well is what lets every descent be given a generous
 * duration.
 *
 * Cancelled or superseded, the worker says nothing to the motors: whoever took
 * them is commanding them, and a parting stop() would fight that.
 *
 * A moveToDeg() is the same height move with its own arrival band, logged in
 * degrees. A BELOW-FLOOR one also has the floor waived: driveLift() lets it
 * drive down past cascade_bottom_deg and the "bottom" end does not fire, so it
 * ends on its own target or the clock. A timed move never gets that, whatever
 * was last asked.
 *
 * EVERY MOVE PRINTS ONE LINE to the console as it ends: what it was asked, the
 * height it started and ended at, how long it ran, and why it ended --
 *   cascade: moveTo 20 in @ 8 V | 3.02 -> 9.41 in | 500 ms | superseded
 *   cascade: moveToDeg -200 deg below floor @ 12 V | 4 -> -209 deg | 110 ms | crossed
 * "superseded" means the NEXT command took the lift before this one got
 * there: a non-blocking move followed by too short a wait(). "timeout" means
 * the time limit was too short for the distance -- or, going up, too few volts
 * to lift it. Either way the fix is in the auton, not here.
 */
static void moveTask() {
  int run_gen = 0;
  while (true) {
    if (cmd_gen != run_gen && !cancelled) {
      int my_gen = cmd_gen;
      run_gen = my_gen;
      bool timed = timed_move;  // latched for the whole move
      double dir = drive_dir;
      double volts = move_volts;
      double tol = move_tol_in;
      bool past_floor = !timed && below_floor;
      bool in_deg = !timed && deg_move;
      double asked = timed ? dir * timeout_ms : target_in;  // for the log line
      double start_in = height();
      double start_err = timed ? 0 : target_in - start_in;
      const char* why = nullptr;  // set by a break; null = the loop condition

      double t0 = Brain.timer(msec);
      while (Brain.timer(msec) - t0 <= timeout_ms && cmd_gen == my_gen && !cancelled) {
        double out;
        if (timed) {
          out = dir * volts;
        } else {
          double err = target_in - height();
          if (fabs(err) <= tol) { why = "arrived"; break; }
          if (err * start_err < 0) { why = "crossed"; break; }  // stepped past it
          out = (err > 0) ? volts : -volts;
        }
        last_output = out;
        driveLift(out, past_floor);
        if (out < 0 && atBottom() && !past_floor) { why = "bottom"; break; }  // landed
        if (out > 0 && atTop()) { why = "top"; break; }        // topped out
        wait(motion_tick_msec, msec);
      }

      if (!why) {
        why = (cmd_gen != my_gen) ? "superseded" : cancelled ? "cancelled" : "timeout";
      }
      double end_in = height();
      double ran_ms = Brain.timer(msec) - t0;

      if (cmd_gen == my_gen && !cancelled) {
        // Ran to its own end: hold height.
        liftStop(hold);
        moving = false;
        last_output = 0;
      }

      // After the hold, so the log can never be what delays it.
      if (in_deg) {
        printf("cascade: moveToDeg %g deg%s @ %g V | %.0f -> %.0f deg | %.0f ms | %s\n",
               asked / inPerDeg(), past_floor ? " below floor" : "", volts,
               start_in / inPerDeg(), end_in / inPerDeg(), ran_ms, why);
      } else {
        printf("cascade: %s %g %s @ %g V | %.2f -> %.2f in | %.0f ms | %s\n",
               timed ? "moveFor" : "moveTo", asked, timed ? "ms" : "in", volts,
               start_in, end_in, ran_ms, why);
      }
    } else if (cmd_gen != run_gen) {
      run_gen = cmd_gen;  // cancelled before pickup
    }
    wait(motion_tick_msec, msec);
  }
}

void start() {
  static thread worker = thread(moveTask);  // `static` = exactly once
}

// ============================================================================
// Driver control
// ============================================================================

/*
 * manualControl
 * THREAD. L2 = up at 12 V until the top, L1 = down at 8 V until the bottom;
 * at either end driveLift() swallows it and holds. Neither = stop(hold),
 * UNLESS a move owns the motors -- without that guard this 10 ms stop would
 * strobe against the worker's output and the lift would stutter.
 *
 * Manual input beats a move: a bumper cancels it, and the worker abandons
 * without a final command, so the two never fight for the motors.
 *
 * HOLD, NOT COAST, when idle. A winch has no ratchet: coasting lets gravity
 * pay string off the spool, the lift drops to wherever it lands, and a hard
 * landing is exactly the slack the anti-backdrive gate exists to prevent.
 * hold is a position loop that draws current only when displaced, so it costs
 * nothing at the floor and only the holding current mid-travel.
 */
void manualControl() {
  while (true) {
    if (controller_1.ButtonL2.pressing()) {
      if (moving) cancelMove();
      driveLift(LIFT_VOLTS);
    } else if (controller_1.ButtonL1.pressing()) {
      if (moving) cancelMove();
      driveLift(-MANUAL_DOWN_VOLTS);
    } else if (!moving) {
      liftStop(hold);
    }
    wait(motion_tick_msec, msec);
  }
}

}  // namespace cascade
