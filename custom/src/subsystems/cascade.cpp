/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.cpp                                                    */
/*                                                                            */
/*  The cascade lift: height sensing, the non-blocking height PID and its      */
/*  worker thread, the drop-to-pin routine, and the driver's manual L1/L2      */
/*  loop.                                                                     */
/*                                                                            */
/*  Lift motors only. intake_motor belongs to subsystems/intake.cpp now that   */
/*  the ratchet between them is gone.                                         */
/*                                                                            */
/*  See subsystems/cascade.h for the height convention, the ownership rules,   */
/*  and the public API. Gains live in config/tuning.cpp.                       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "pid.h"
#include "subsystems/cascade.h"
#include <cmath>

namespace cascade {

// ============================================================================
// Limits
// ============================================================================

// Physical travel limit as the sensor measures it: at the hard stop the sensor
// reads ~40.7", so clamp just below to keep the PID from stalling the motors at
// full volts against the stop.
static const double MAX_HEIGHT_IN = 40;

// Below this height, an invalid reading means the claw is sitting on top of the
// lidar (closer than its minimum range), i.e. the cascade is at 0 -- not that
// the sensor lost its target.
static const double BOTTOM_BLIND_IN = 3;

// How long the sensor may stay lost, up high, before a PID move gives up
// rather than drive blind on a stale reading.
static const double SENSOR_LOST_LIMIT_MS = 1000;

// ----- Bottom limit -----
//
// The lift hangs from a string on a spool, so driving down after it is already
// on the floor pays out the slack and re-wraps the string the other way, which
// hauls the lift back up. These set when driveLift() refuses to go down.

// How long the lidar may stay blind DURING A DESCENT before we call it the
// bottom. Its only blind spot on the way down is the bottom itself (the claw
// ends up closer than its minimum range), so a sustained dropout while
// descending means we are on the floor. The main tunable: too high and the lift
// over-travels before stopping, too low and one dropped sample latches early.
static const double BOTTOM_CONFIRM_MS = 150;

// A valid reading above this clears the latch -- comfortably above the ~3"
// blind zone, so a marginal reading at the floor cannot unlatch us.
static const double BOTTOM_CLEAR_IN = 4;

// If the height climbs this much above the lowest point of a descent that has
// already reached the bottom region, the string is re-spooling. A backstop for
// the case the blind-time test above somehow misses: it cannot fire until the
// lift has risen clear of the blind zone and readings come back.
static const double REWIND_RISE_IN = 0.75;

// ============================================================================
// Move-command state
//
// The command handoff protocol. A caller writes the target and bumps cmd_gen;
// the worker latches the generation it started on and abandons the move the
// moment cmd_gen changes underneath it or cancelled goes true. `volatile`
// because these cross threads.
// ============================================================================

static volatile double timeout_ms = 3000;
static volatile double max_volts = 12;
static volatile int cmd_gen = 0;          // bumped by each new command
static volatile bool cancelled = false;
static volatile double target_in = 0;
static volatile double last_output = 0;   // telemetry for tuning
static volatile bool pid_active = false;  // true while the PID owns the motors

// ============================================================================
// Reading the lift
// ============================================================================

bool sensorValid() {
  // The V5 distance sensor reports ~9999 mm when it sees no object, which
  // would look like a 390" error and slam the lift at full volts.
  return cascade_height_sensor.isObjectDetected() &&
         cascade_height_sensor.objectDistance(mm) < 9000;
}

double height() {
  static double last_valid_in = 0;
  if (sensorValid()) {
    last_valid_in = cascade_height_sensor.objectDistance(distanceUnits::in);
    return last_valid_in;
  }
  if (last_valid_in <= BOTTOM_BLIND_IN) {
    // No reading and we were last near the bottom: the claw is on top of the
    // lidar, so the cascade is at 0.
    last_valid_in = 0;
    return 0;
  }
  // No reading while up high: genuine dropout. Hold the last good value so one
  // bad sample can't corrupt the PID or a relative moveBy() call.
  return last_valid_in;
}

// ============================================================================
// The bottom limit and the one path to the motors
//
// Nothing outside this section may spin left_cascade / right_cascade. Every
// claimant -- the PID worker, dropToPin(), manualControl() -- commands the lift
// through driveLift(), which refuses to drive down once the lift is latched at
// the bottom. Without that refusal the string pays out its slack and re-wraps
// the other way on the spool, and the lift climbs back up.
// ============================================================================

static volatile bool at_bottom = false;

// A gap this long without a down command ends the current descent. Every owner
// commands on a 10 ms tick, so an uninterrupted descent never trips this, while
// releasing L1 or finishing a move always does -- which is what gives a stale
// latch a chance to be re-evaluated against a fresh reading.
static const double DESCENT_GAP_MS = 50;

// Descent bookkeeping, only ever touched from driveLift().
static double last_down_ms = -DESCENT_GAP_MS;  // last tick a down command came in
static double blind_since_ms = -1;   // when the current dropout began, -1 = none
static double descent_min_in = 0;    // lowest height seen during this descent

bool atBottom() { return at_bottom; }

/*
 * driveLift
 * The sole path to the cascade motors. Positive volts raise the lift, negative
 * lower it -- the caller does not need to know that up is spin(reverse).
 *
 * Also the one place the bottom latch is maintained, because the latch depends
 * on which way we are being asked to go, and every command comes through here.
 */
static void driveLift(double volts) {
  double now = Brain.timer(msec);
  bool valid = sensorValid();
  double h = height();

  if (volts < 0) {
    bool new_descent = (now - last_down_ms > DESCENT_GAP_MS);
    last_down_ms = now;

    if (new_descent) {
      // A fresh down command from a height we can actually see starts clean, so
      // a latch left over from the last trip to the floor cannot block a
      // legitimate move -- including after somebody lifts the cascade by hand.
      descent_min_in = h;
      blind_since_ms = valid ? -1 : now;
      if (valid && h > BOTTOM_CLEAR_IN) at_bottom = false;
    }

    if (h < descent_min_in) descent_min_in = h;
    if (valid) {
      blind_since_ms = -1;
    } else if (blind_since_ms < 0) {
      blind_since_ms = now;
    }

    // Blind for a while on the way down: the claw is on top of the lidar, so we
    // are on the floor. This is the condition that actually fires in practice,
    // and it catches the case height() cannot -- a dropout whose last good
    // sample was above BOTTOM_BLIND_IN, which freezes height() at a stale value
    // the PID then chases straight through the floor.
    if (blind_since_ms >= 0 && now - blind_since_ms >= BOTTOM_CONFIRM_MS) {
      at_bottom = true;
    }
    // Climbing while we command down: the string is already re-spooling.
    // Armed only once this descent has actually reached the bottom region, so
    // a noisy sample partway down cannot abort a normal descent.
    if (valid && descent_min_in <= BOTTOM_CLEAR_IN &&
        h - descent_min_in > REWIND_RISE_IN) {
      at_bottom = true;
    }

    // Deliberately no clear-while-descending: once the floor is found, holding
    // the command down keeps the latch on. Only easing off or driving up
    // releases it.
  } else {
    blind_since_ms = -1;
    if (volts > 0) {
      at_bottom = false;  // driving up always releases the latch
    } else if (valid && h > BOTTOM_CLEAR_IN) {
      at_bottom = false;
    }
  }

  if (at_bottom && volts < 0) {
    // Latched: swallow the down command. stop(hold) every tick is idempotent,
    // so a driver leaning on L1 does not strobe the motors.
    left_cascade.stop(hold);
    right_cascade.stop(hold);
    return;
  }

  // Positive volts = up = reverse. See the height convention in cascade.h.
  left_cascade.spin(reverse, volts, volt);
  right_cascade.spin(reverse, volts, volt);
}

// ============================================================================
// Commanding a move
// ============================================================================

void moveTo(double heightIn, double timeLimitMsec, double maxVolts) {
  if (heightIn < 0) heightIn = 0;
  if (heightIn > MAX_HEIGHT_IN) heightIn = MAX_HEIGHT_IN;
  target_in = heightIn;
  timeout_ms = timeLimitMsec;
  max_volts = fabs(maxVolts);
  cancelled = false;
  pid_active = true;  // set before the gen bump so callers can poll right away
  cmd_gen = cmd_gen + 1;
}

void moveBy(double deltaIn, double timeLimitMsec, double maxVolts) {
  moveTo(height() + deltaIn, timeLimitMsec, maxVolts);
}

void cancelMove() {
  // The worker sees the flag within one 10 ms tick and abandons the move
  // without a final motor command -- the canceller owns the motors now.
  cancelled = true;
  pid_active = false;
}

bool isPidActive() { return pid_active; }
double targetHeight() { return target_in; }
double lastOutput() { return last_output; }

// ============================================================================
// The PID worker
// ============================================================================

/*
 * pidTask
 * One persistent thread. Sleeps until a command generation it has not run yet
 * appears, then runs a fresh PID loop to that target and ends with stop(hold)
 * so the lift holds its height.
 *
 * It gives up the motors silently -- no final command -- if cmd_gen changes or
 * cancelled goes true, because in both of those cases somebody else is about
 * to drive the motors and a parting stop() would fight them.
 */
static void pidTask() {
  int run_gen = 0;
  while (true) {
    if (cmd_gen != run_gen && !cancelled) {
      int my_gen = cmd_gen;
      run_gen = my_gen;

      // Fresh PID per move: PID::arrived latches true once reached and
      // setTarget never clears it.
      PID pid = PID(cascade_kp, cascade_ki, cascade_kd);
      pid.setTarget(target_in);
      // The voltage needed to hold the lift grows with extension (~2.7 V low,
      // ~6+ V near the top), so the integral must be allowed to wind up to
      // ~8 V and to accumulate from ~5" out (the up-move stall zone).
      pid.setIntegralMax(8);
      pid.setIntegralRange(5);
      pid.setSmallBigErrorTolerance(0.25, 0.75);  // inches
      pid.setSmallBigErrorDuration(50, 250);      // msec
      pid.setDerivativeTolerance(0.5);

      double start_time = Brain.timer(msec);
      double sensor_lost_ms = 0;
      while (!pid.targetArrived() &&
             Brain.timer(msec) - start_time <= timeout_ms &&
             cmd_gen == my_gen && !cancelled) {
        if (sensorValid() || height() <= BOTTOM_BLIND_IN) {
          // A blind sensor near the bottom is expected (claw on the lidar,
          // height reads as 0) -- only count dropouts that happen up high.
          sensor_lost_ms = 0;
        } else {
          // height() freezes on the last good value during a dropout; if the
          // sensor stays lost, stop where we are instead of driving blind on a
          // stale reading.
          sensor_lost_ms += 10;
          if (sensor_lost_ms > SENSOR_LOST_LIMIT_MS) break;
        }

        double out = pid.update(height());
        // Gravity feedforward (0 unless tuned in). Parked on the floor there is
        // no load to hold, and pushing up would only lift off the bottom.
        if (!atBottom()) out += cascade_kf;
        if (out > max_volts) out = max_volts;
        if (out < -max_volts) out = -max_volts;
        last_output = out;

        driveLift(out);

        // Bottomed out with nowhere lower to go: the move is finished, however
        // the sensor reads. Without this the PID would push against the latch
        // until the timeout, and if the string had started re-spooling it would
        // read the rise as growing error and drive down harder.
        if (atBottom() && target_in <= height() + 0.5) break;

        wait(10, msec);
      }

      if (cmd_gen == my_gen && !cancelled) {
        // Arrived or timed out (not cancelled/superseded): hold height.
        left_cascade.stop(hold);
        right_cascade.stop(hold);
        pid_active = false;
        last_output = 0;
      }
    } else if (cmd_gen != run_gen) {
      run_gen = cmd_gen;  // command was cancelled before pickup
    }
    wait(10, msec);
  }
}

void start() {
  // `static thread` initializes exactly once, so calling this from both
  // autonomous and driver control is safe.
  static thread worker = thread(pidTask);
}

// ============================================================================
// Drop to pin
// ============================================================================

/*
 * dropToPin
 * Drives the cascade down at a fixed voltage until the height stops changing,
 * i.e. until it lands on the pin, then holds. Blocking. Follows the same
 * ownership protocol as the PID worker: it aborts without a final motor
 * command if a manual input cancels it or a new moveTo supersedes it mid-drop.
 *
 * If the drop misses the pin entirely it lands on the floor instead, where the
 * bottom latch stops it -- the stall window alone would not, because once the
 * string starts re-spooling the height is changing again.
 */
void dropToPin(double timeLimitMsec, double dropVolts) {
  cancelMove();
  wait(20, msec);  // one worker tick, so it abandons before we take the motors
  int my_gen = cmd_gen;
  pid_active = true;  // keeps manualControl()'s idle-stop off the motors

  double start_time = Brain.timer(msec);
  // Stall detection from the height sensor: the height is checked in
  // STALL_WINDOW_MS windows (long enough to average out sensor noise); if it
  // changed less than STALL_MOVE_IN over a window, the cascade has stopped
  // falling -- it's on the pin.
  const double STALL_WINDOW_MS = 100;
  const double STALL_MOVE_IN = 0.15;
  double window_height = height();
  double window_time = start_time;

  while (Brain.timer(msec) - start_time <= timeLimitMsec) {
    if (cmd_gen != my_gen || !pid_active) {
      return;  // cancelled or superseded: the new owner has the motors
    }
    driveLift(-fabs(dropVolts));  // negative = down

    // Missed the pin and reached the floor. driveLift() has already cut the
    // motors; stop waiting on a stall window that will never come, because at
    // the bottom the height either sits at 0 or climbs as the string re-spools.
    if (atBottom()) break;

    double now = Brain.timer(msec);
    // 150 ms grace so the standstill at spin-up doesn't read as the pin
    if (now - start_time > 150 && now - window_time >= STALL_WINDOW_MS) {
      double h = height();
      if (fabs(h - window_height) < STALL_MOVE_IN) break;  // on the pin
      window_height = h;
      window_time = now;
    }
    wait(10, msec);
  }

  left_cascade.stop(hold);
  right_cascade.stop(hold);
  pid_active = false;
}

/*
 * manualControl
 * THREAD. Runs the lift off the L1/L2 bumpers.
 *   L2 = cascade up at a fixed 12 V
 *   L1 = cascade down at a fixed 12 V
 *
 * Manual input beats an active PID move: pressing either bumper cancels it, so
 * the driver can always override an auton-commanded height.
 *
 * L1 goes dead once the lift is latched at the bottom -- holding it there would
 * otherwise re-spool the string and drive the lift back up. L2 releases the
 * latch on the first tick, so the driver never has to do anything special.
 *
 * The idle branch only stops the motors when no PID move owns them. Without
 * that guard this 10 ms stop() would strobe against the PID output and the
 * lift would stutter instead of holding.
 */
void manualControl() {
  while (true) {
    if (controller_1.ButtonL2.pressing()) {
      if (pid_active) cancelMove();
      driveLift(12);  // up
    } else if (controller_1.ButtonL1.pressing()) {
      if (pid_active) cancelMove();
      driveLift(-12);  // down, ignored once the lift is latched at the bottom
    } else if (!pid_active) {
      left_cascade.stop();
      right_cascade.stop();
    }
    wait(10, msec);
  }
}

}  // namespace cascade
