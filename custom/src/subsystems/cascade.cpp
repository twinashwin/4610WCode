/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.cpp                                                    */
/*                                                                            */
/*  The cascade lift + ratcheted intake: height sensing, the non-blocking      */
/*  height PID and its worker thread, the drop-to-pin routine, and the         */
/*  driver's manual R1/R2 loop.                                               */
/*                                                                            */
/*  See subsystems/cascade.h for the height convention, the ownership rules,   */
/*  and the public API. Gains live in config/tuning.cpp.                       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "pid.h"
#include "subsystems/cascade.h"
#include "subsystems/colorsort.h"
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

// True while the driver holds R1. Latched by manualControl(), read by the hood.
static volatile bool intaking = false;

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
bool isIntaking() { return intaking; }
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
        out += cascade_kf;  // gravity feedforward (0 unless tuned in)
        if (out > max_volts) out = max_volts;
        if (out < -max_volts) out = -max_volts;
        last_output = out;

        // Positive error = target above current height -> up = reverse volts.
        // (The intake is ratcheted to the cascade, so it gets the same
        // command.)
        left_cascade.spin(reverse, out, volt);
        right_cascade.spin(reverse, out, volt);
        intake_motor.spin(reverse, out, volt);
        wait(10, msec);
      }

      if (cmd_gen == my_gen && !cancelled) {
        // Arrived or timed out (not cancelled/superseded): hold height.
        left_cascade.stop(hold);
        right_cascade.stop(hold);
        intake_motor.stop(hold);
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
 */
void dropToPin(double timeLimitMsec, double dropVolts) {
  cancelMove();
  wait(20, msec);  // one worker tick, so it abandons before we take the motors
  int my_gen = cmd_gen;
  pid_active = true;  // keeps manualControl()'s idle-stop off the motors

  // fwd = down (reverse is up, see pidTask)
  left_cascade.spin(fwd, dropVolts, volt);
  right_cascade.spin(fwd, dropVolts, volt);
  intake_motor.spin(fwd, dropVolts, volt);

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
  intake_motor.stop(hold);
  pid_active = false;
}

/*
 * raiseTo
 * The mirror image of dropToPin: drive up at a fixed voltage until the height
 * passes targetIn, then hold. Blocking.
 *
 * Claiming pid_active for the duration matters. Without it, manualControl()'s
 * idle branch -- which stops the motors on every 10 ms tick when no bumper is
 * held and no PID move is running -- would strobe against this loop's spin
 * commands and the lift would stutter instead of rising.
 *
 * The time limit is not optional: if the lift is jammed or the sensor never
 * crosses the threshold, this is the only thing that stops the motors from
 * grinding at full volts.
 */
void raiseTo(double targetIn, double timeLimitMsec, double raiseVolts) {
  cancelMove();
  wait(20, msec);  // one worker tick, so it abandons before we take the motors
  int my_gen = cmd_gen;
  pid_active = true;

  // reverse = up (see pidTask)
  left_cascade.spin(reverse, raiseVolts, volt);
  right_cascade.spin(reverse, raiseVolts, volt);
  intake_motor.spin(reverse, raiseVolts, volt);

  double start_time = Brain.timer(msec);
  while (height() < targetIn) {
    if (cmd_gen != my_gen || !pid_active) {
      return;  // cancelled or superseded: the new owner has the motors
    }
    if (Brain.timer(msec) - start_time > timeLimitMsec) break;
    wait(10, msec);
  }

  left_cascade.stop(hold);
  right_cascade.stop(hold);
  intake_motor.stop(hold);
  pid_active = false;
}

// ============================================================================
// Driver control
// ============================================================================

/*
 * manualControl
 * THREAD. Runs the cascade lift + intake together off the R1/R2 bumpers.
 *   R2 = cascade up at a fixed 12 V
 *   R1 = intake / cascade down at colorsort::intakePower(), so the color
 *        sorter can jog and stall the intake mid-flip
 * L1/L2 pick which color the sorter keeps.
 */
void manualControl() {
  while (true) {
    if (controller_1.ButtonR2.pressing()) {
      // cascade up -- manual input overrides an active PID move
      if (pid_active) cancelMove();
      intaking = false;
      left_cascade.spin(reverse, 12, volt);
      right_cascade.spin(reverse, 12, volt);
      intake_motor.spin(reverse, 12, volt);
    } else if (controller_1.ButtonR1.pressing()) {
      // intake / cascade down at the sorter-modulated power
      if (pid_active) cancelMove();
      intaking = true;
      double power = colorsort::intakePower();
      left_cascade.spin(fwd, power, pct);
      right_cascade.spin(fwd, power, pct);
      intake_motor.spin(fwd, power, pct);
    } else if (!pid_active) {
      // idle-stop only when the PID doesn't own the cascade motors, otherwise
      // this 10 ms stop() would strobe against the PID output
      intaking = false;
      left_cascade.stop();
      right_cascade.stop();
      intake_motor.stop();
    }

    // Pick the color the sorter keeps (the other colors get flipped out).
    // Deliberately shares R1 with intaking: holding intake also asserts our
    // alliance color, so R1 is always "sort for my team" and L1 is the
    // temporary switch to yellow.
    if (controller_1.ButtonR1.pressing()) {
      colorsort::useAllianceColor();
    } else if (controller_1.ButtonL1.pressing()) {
      colorsort::setExpected(PieceColor::Yellow);
    }
    wait(10, msec);
  }
}

}  // namespace cascade
