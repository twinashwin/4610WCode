/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  pid.h                                                                     */
/*                                                                            */
/*  The PID controller every closed loop on this robot runs through: the two  */
/*  drive PIDs, the heading loop inside every drive, and the cascade lift.     */
/*                                                                            */
/*  UNITS -- READ THIS BEFORE TOUCHING A GAIN.                                 */
/*                                                                            */
/*  kp is in output-units per error-unit, as you would expect. ki and kd are   */
/*  PER NOMINAL TICK, not per second: the loop is normalised to                */
/*  pid_nominal_tick_s (config/tuning.cpp, 10 ms) rather than expressed in SI. */
/*                                                                            */
/*  That is a deliberate choice, not an oversight. Expressing them in seconds  */
/*  would multiply every ki in tuning.cpp by 100 and divide every kd by the    */
/*  same, invalidating the tuning notes written around those numbers and the   */
/*  autotuner's search rails, in exchange for nothing the robot can feel. What */
/*  matters is that the loop is normalised AT ALL -- see the timing note over  */
/*  update() in pid.cpp -- so that a tick that ran long stops inflating the    */
/*  derivative.                                                                */
/*                                                                            */
/*  DERIVATIVE ON MEASUREMENT. The D term differentiates the INPUT, not the    */
/*  error. The two are identical while the target is still, and differ only    */
/*  when it moves -- where differentiating the error treats a target step as   */
/*  an infinite rate. That is not hypothetical here: boomerang() switches its  */
/*  heading target between three sources mid-move, and the logged result was   */
/*  113 V and then 230 V of heading correction in a single tick.               */
/*                                                                            */
/*  ARRIVAL IS ON THE ERROR RATE, in error-units per second, and is therefore  */
/*  independent of kd. It used to compare the gain-scaled D term, which meant  */
/*  changing kd silently changed what "arrived" meant -- and left the distance */
/*  PID's gate demanding 62 in/s from a robot that does 48, i.e. never firing  */
/*  at all.                                                                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __PID__
#define __PID__

class PID {
 public:
  PID(double new_kp, double new_ki, double new_kd);

  // Adjust the kp, ki and kd if needed.
  void setCoefficient(double new_kp, double new_ki, double new_kd);

  // Set the desired target value.
  //
  // Deliberately does NOT clear the arrived flag. moveToPoint() and boomerang()
  // call this every tick with a target that follows the robot, and loop on
  // !targetArrived() -- clearing it here would mean those loops never exit. Use
  // reset() when you genuinely want to start a fresh move, or just build a new
  // PID, which is what the motion functions do.
  void setTarget(double new_target);

  // Ceiling on what the integral may contribute, in OUTPUT units (volts).
  //
  // 0 (or negative) means NO INTEGRAL AT ALL. Note this used to mean the
  // opposite -- "accumulate without limit" -- which left turnToAngle()'s
  // integral unbounded, since it passed 0 while turn_ki was nonzero.
  void setIntegralMax(double new_integral_max);

  // Only accumulate the integral while |error| is inside this range, so a long
  // move cannot wind up an offset it then has to overshoot to burn off. 0
  // disables the gate and integrates everywhere.
  void setIntegralRange(double new_integral_range);

  // Set the two arrival tolerances, in error units.
  void setSmallBigErrorTolerance(double new_small_error_tolerance, double new_big_error_tolerance);

  // How slowly the error must be changing to count as settled, in ERROR UNITS
  // PER SECOND -- inches/sec for a drive, degrees/sec for a turn.
  //
  // Independent of kd, which is the point: this replaced a check against the
  // gain-scaled derivative term, where re-tuning kd moved the finish line.
  void setSettleRate(double new_settle_rate);

  // Reset the sum_error for integral.
  void clearSumError();

  // Make the next update() behave as if it were the first: it re-seeds the
  // previous input instead of differencing against it.
  //
  // Far less load-bearing than it used to be. With the derivative taken on the
  // measurement, a target step contributes nothing to it, so the 113 V and
  // 230 V spikes this existed to suppress cannot form. Kept because re-seeding
  // is still the right thing after a discontinuity in the INPUT -- an odometry
  // snap, say -- and because it costs nothing.
  void resetDerivative();

  // Start over completely: not arrived, no accumulated integral, no derivative
  // history. What you want when reusing one PID across several moves.
  void reset();

  // Set the stable time duration as the exit condition check.
  void setSmallBigErrorDuration(double new_small_error_duration, double new_big_error_duration);

  void setArrive(bool arrive);

  // Whether arrived at the desired target within the tolerance
  // range.
  bool targetArrived();

  // Calculate the output value.
  double update(double input);

  // Get the calculated output value.
  double getOutput();

  // The error's rate of change on the last update(), in error units per second.
  // This is what the arrival test measures; exposed for diagnostics.
  double getErrorRate();

  // The three terms of the last update(), in output units, for the motion log.
  // They sum to getOutput().
  double getProportional();
  double getIntegral();
  double getDerivative();

  // Util function to design sign (-1, 0, 1) of the number.
  int sign(double number);

 protected:
  // Desired target value.
  double target;

  // Exit condition arrived.
  bool arrived, arrive;

  // Minimum time duration to hold a stable state so
  // we can exit the pid loop.
  double small_error_tolerance;
  double big_error_tolerance;
  double small_error_duration;
  double big_error_duration;

  // Time to check the exit the condition, used to make sure
  // the robot stay in tolerated region and
  // maintain a low enough speed for enough time.
  double small_check_time, big_check_time;

  // Wether this is the first time to run PID.
  bool first_time;

  // PID Coefficient.
  double kp, ki, kd;

  // Do not consider integral if the proportional value
  // is out of this range.
  double integral_range;

  // Max integral value allowed, in output units. <= 0 means no integral.
  double integral_max;

  // How slowly the error must change to count as settled, error units / second.
  double settle_rate;

  // Temporary value for calculating proportional,
  // integral, derivative.
  double current_error, previous_error, sum_error;

  // The measurement the derivative differences against -- see the
  // derivative-on-measurement note at the top of this file.
  double previous_input;

  // Rate of change of the error, error units / second. The arrival test's
  // input, and gain-independent by construction.
  double error_rate;

  // When update() last ran, for the loop-period normalisation.
  double prev_update_msec;

  // Calculated proportional, integral, derivative.
  double proportional, integral, derivative;

  // Calculated PID output.
  double output;

};

#endif
