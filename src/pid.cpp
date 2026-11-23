/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  pid.cpp                                                                   */
/*                                                                            */
/*  See include/pid.h for the units, the derivative-on-measurement convention, */
/*  and why arrival is measured on the error rate rather than on the D term.   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "pid.h"
#include "vex.h"
#include "utils.h"

#include <cmath>

// Constructor
PID::PID(double new_kp, double new_ki, double new_kd)
  : target(0),
    arrived(false),
    arrive(true),
    small_error_tolerance(1),
    big_error_tolerance(3),
    small_error_duration(100),
    big_error_duration(500),
    small_check_time(0),
    big_check_time(0),
    first_time(true),
    kp(new_kp),
    ki(new_ki),
    kd(new_kd),
    integral_range(0),
    integral_max(0),
    settle_rate(0),
    current_error(0),
    previous_error(0),
    sum_error(0),
    previous_input(0),
    error_rate(0),
    prev_update_msec(0),
    proportional(0),
    integral(0),
    derivative(0),
    output(0) {
  // Everything is initialised in the list above, in declaration order.
  //
  // That list used to be shorter, and the members it missed -- target, the
  // settle tolerance, output, and every working value -- were whatever the
  // stack happened to hold. Harmless while every caller set every setter, which
  // is not a property you want a control loop to depend on.
  //
  // Note integral_max defaults to 0, which now means NO INTEGRAL. A controller
  // that has not been told what its integral may contribute does not get one.
}

void PID::setCoefficient(double new_kp, double new_ki, double new_kd) {
  kp = new_kp;
  ki = new_ki;
  kd = new_kd;
}

void PID::setTarget(double new_target) {
  target = new_target;
}

void PID::setSmallBigErrorTolerance(double new_small_error_tolerance, double new_big_error_tolerance) {
  small_error_tolerance = new_small_error_tolerance;
  big_error_tolerance = new_big_error_tolerance;
}

void PID::setIntegralMax(double new_integral_max) {
  integral_max = new_integral_max;
}

void PID::setIntegralRange(double new_integral_range) {
  integral_range = new_integral_range;
}

void PID::clearSumError() {
  sum_error = 0;
}

void PID::resetDerivative() {
  // update() re-seeds previous_input from the current one when first_time is
  // set, so the tick that follows contributes no derivative instead of
  // contributing the whole discontinuity.
  first_time = true;
}

void PID::reset() {
  arrived = false;
  sum_error = 0;
  derivative = 0;
  first_time = true;
}

void PID::setSettleRate(double new_settle_rate) {
  settle_rate = new_settle_rate;
}

void PID::setSmallBigErrorDuration(double new_small_error_duration, double new_big_error_duration) {
  small_error_duration = new_small_error_duration;
  big_error_duration = new_big_error_duration;
}

void PID::setArrive(bool new_arrive) {
  arrive = new_arrive;
}

bool PID::targetArrived() {
  return arrived;
}

double PID::getOutput() {
  return output;
}

double PID::getErrorRate() {
  return error_rate;
}

double PID::getProportional() {
  return proportional;
}

double PID::getIntegral() {
  return integral;
}

double PID::getDerivative() {
  return derivative;
}

int PID::sign(double number) {
  if (number > 0) {
    return 1;
  } else if (number < 0) {
    return -1;
  }
  return 0;
}

/*
 * update
 *
 * TIMING. Every rate in here is measured against the wall clock and then
 * normalised to pid_nominal_tick_s, so that one long tick does not read as a
 * fast-moving robot.
 *
 * This matters more than it sounds. The control loops share one core with the
 * odometry thread, the cascade worker and (when it is on) the telemetry
 * printer, so the "10 ms" tick is 10 ms on average and something else in
 * particular. Differencing the error without dividing by the interval turns
 * every one of those hiccups into a spike on the D term -- which is why the
 * turn functions throttle their screen drawing, and why that workaround is no
 * longer load-bearing.
 *
 * dt is clamped into [pid_min_dt_s, pid_max_dt_s]: below the floor the division
 * amplifies encoder quantisation into nonsense, and above the ceiling the robot
 * has been descheduled long enough that the sample says nothing useful about
 * the present.
 */
double PID::update(double input) {
  double now_msec = Brain.timer(msec);
  double dt = (now_msec - prev_update_msec) / 1000.0;

  current_error = target - input;

  if (first_time) {
    first_time = false;

    // No previous sample to difference against, so contribute no derivative
    // and charge this tick the nominal interval.
    previous_error = current_error;
    previous_input = input;
    sum_error = 0;
    derivative = 0;
    dt = pid_nominal_tick_s;
    small_check_time = now_msec;
    big_check_time = now_msec;
  }

  if (dt < pid_min_dt_s) dt = pid_min_dt_s;
  if (dt > pid_max_dt_s) dt = pid_max_dt_s;
  prev_update_msec = now_msec;

  // 1.0 at exactly the nominal tick; > 1 when the loop ran short, < 1 when it
  // ran long. Multiplying the derivative by this and dividing the integral by
  // it is what makes both independent of loop jitter while leaving every gain
  // in the magnitude config/tuning.cpp documents.
  double scale = pid_nominal_tick_s / dt;

  // ---- Proportional -------------------------------------------------------
  proportional = kp * current_error;

  // ---- Derivative, ON THE MEASUREMENT -------------------------------------
  //
  // d(error)/dt = d(target)/dt - d(input)/dt, and with the target still those
  // are the same number up to sign -- so this is identical to differencing the
  // error for a fixed target, and immune to target steps for a moving one.
  double d_raw = -kd * (input - previous_input) * scale;

  // First-order IIR, following the same pattern as vel_filter_alpha in
  // motion/odometry.cpp. At alpha = 1 this is a plain assignment and the filter
  // costs nothing -- which is the default, so it cannot quietly become part of
  // a tune that did not ask for it.
  if (pid_d_filter_alpha >= 1.0) {
    derivative = d_raw;
  } else {
    derivative += pid_d_filter_alpha * (d_raw - derivative);
  }

  // ---- The settle rate ----------------------------------------------------
  //
  // A real rate, in error units per second, and NOT scaled by kd. This is what
  // the arrival tests below measure, so re-tuning kd no longer moves the finish
  // line -- which it did, invisibly, for as long as the check compared the D
  // term itself.
  error_rate = (current_error - previous_error) / dt;

  previous_error = current_error;
  previous_input = input;

  // ---- Integral -----------------------------------------------------------
  if (integral_max <= 0 || ki == 0) {
    // No integral was asked for. See setIntegralMax() in pid.h -- 0 used to
    // mean "accumulate without limit", which is the opposite, and is how
    // turnToAngle() ended up with an unbounded one.
    sum_error = 0;
  } else if (fabs(current_error) >= integral_range && integral_range != 0) {
    // Outside the window where the integral is allowed to act.
    sum_error = 0;
  } else {
    // Divided by scale, i.e. multiplied by (dt / nominal): a tick that lasted
    // twice as long accumulates twice as much.
    sum_error += current_error / scale;
    if (fabs(sum_error) * ki > integral_max) {
      // Limit the integral's contribution to integral_max output units.
      sum_error = sign(sum_error) * integral_max / ki;
    }
  }

  if (sign(sum_error) != sign(current_error)) {
    // Overshoot: the error has crossed zero and the accumulator is still
    // pushing the way it came. Dump it rather than making the robot drive back
    // through its own wind-up.
    //
    // This used to ALSO clear whenever |error| was inside small_error_tolerance,
    // which is the one place the integral is the only term left doing anything:
    // the proportional term has decayed below what it takes to move a stopped
    // robot, and the derivative is near zero because nothing is moving. Deleting
    // it there gave the cascade a limit cycle -- the hold voltage it had built
    // up against gravity was thrown away the moment the lift got within
    // cascade_tolerance_in, the lift sagged out of tolerance, and the integral
    // wound the same volts back up. cascade_kf was covering for it.
    //
    // NOTE IF YOU ARE RE-TUNING: the drive and turn loops now keep up to
    // drive_integral_max_volts / turn_integral_max_volts of authority through
    // their settle window, which they did not before. If either starts creeping
    // past its target instead of stopping on it, that is this change, and the
    // knob is ki -- not this condition.
    sum_error = 0;
  }

  integral = ki * sum_error;

  // ---- Arrival ------------------------------------------------------------
  //
  // Two independent tests, either of which is enough. The small one is a real
  // arrival; the big one is the looser "close enough, stop trying" path that
  // stops a move burning its whole time limit over a fraction of an inch.
  if (arrive && fabs(current_error) <= small_error_tolerance &&
      fabs(error_rate) <= settle_rate) {
    // Exit when staying in tolerated region and
    // maintaining a low enough speed for enough time
    if (now_msec - small_check_time >= small_error_duration) {
      arrived = true;
    }
  } else {
    small_check_time = now_msec;
  }

  if (arrive && fabs(current_error) <= big_error_tolerance &&
      fabs(error_rate) <= settle_rate) {
    if (now_msec - big_check_time >= big_error_duration) {
      arrived = true;
    }
  } else {
    big_check_time = now_msec;
  }

  output = proportional + integral + derivative;

  return output;
}
