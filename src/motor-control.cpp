#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include "motor-control.h"
#include "telemetry.h"  // drive motion log; no-ops unless motion_log is true
// Devices and tuning constants arrive through vex.h -> config/devices.h.

// ============================================================================
// INTERNAL STATE (DO NOT CHANGE)
// ============================================================================
bool is_turning = false;
double prev_left_output = 0, prev_right_output = 0;
double x_pos = 0, y_pos = 0;
int odom_ticks = 0; // TEMP DIAGNOSTIC: counts trackXYOdomWheel loop iterations
double correct_angle = 0;

// Pose-override request, consumed by whichever track* odom loop is running.
// setPos() posts the target pose here instead of writing x_pos/y_pos/heading
// directly, so the running odom loop can apply the heading change and re-seed
// its own prev_* state in the same iteration. Doing it any other way lets the
// loop see a heading discontinuity and integrate a phantom position shift
// (the tracker offsets from center make a pure rotation look like translation).
bool odom_set_pending = false;
double odom_set_x = 0, odom_set_y = 0, odom_set_theta = 0;
// Field config for distance resets, DO NOT CHANGE
double field_half_size = 70.25;  // Half field size in inches

// ============================================================================
// CHASSIS CONTROL FUNCTIONS
// ============================================================================

/*
 * Sets the voltage output for the left and right chassis motors.
 * - left_power: Voltage for the left side (in volts).
 * - right_power: Voltage for the right side (in volts).
 */
void driveChassis(double left_power, double right_power) {
  // Spin left and right chassis motors with specified voltages
  left_chassis.spin(fwd, left_power, voltageUnits::volt);
  right_chassis.spin(fwd, right_power, voltageUnits::volt);
}

/*
 * Stops both chassis motors with the specified brake type.
 * - type: Brake mode (coast, brake, or hold).
 */
void stopChassis(brakeType type) {
  // Stop left and right chassis motors using the given brake type
  left_chassis.stop(type);
  right_chassis.stop(type);
}

/*
 * Resets the rotation position of both chassis motors to zero.
 */
void resetChassis() {
  // Set both chassis motor encoders to zero
  left_chassis.setPosition(0, degrees);
  right_chassis.setPosition(0, degrees);
}

/*
 * Returns the current rotation of the left chassis motor in degrees.
 */
double getLeftRotationDegree() {
  // Get left chassis motor position in degrees
  return left_chassis.position(degrees);
}

/*
 * Returns the current rotation of the right chassis motor in degrees.
 */
double getRightRotationDegree() {
  // Get right chassis motor position in degrees
  return right_chassis.position(degrees);
}

/*
 * Normalizes an angle to be within +/-180 degrees of the current heading.
 * - angle: The target angle to normalize.
 */
double normalizeTarget(double angle) {
  // Adjust angle to be within +/-180 degrees of the inertial sensor's rotation
  if (angle - getInertialHeading() > 180) {
    while (angle - getInertialHeading() > 180) angle -= 360;
  } else if (angle - getInertialHeading() < -180) {
    while (angle - getInertialHeading() < -180) angle += 360;
  }
  return angle;
}

/*
 * Returns the current inertial sensor heading in degrees.
 * - normalize: If true, normalizes the heading (not used in this implementation).
 */
double getInertialHeading() {
  // Get inertial sensor rotation in degrees
  return inertial_sensor.rotation(degrees);
}

// ============================================================================
// OUTPUT SCALING HELPER FUNCTIONS
// ============================================================================

/*
 * Ensures output values are at least the specified minimum for both sides.
 * - left_output: Reference to left output voltage.
 * - right_output: Reference to right output voltage.
 * - min_output: Minimum allowed output voltage.
 */
void scaleToMin(double& left_output, double& right_output, double min_output) {
  // Scale outputs to ensure minimum voltage is met for both sides
  if (fabs(left_output) <= fabs(right_output) && left_output < min_output && left_output > 0) {
    right_output = right_output / left_output * min_output;
    left_output = min_output;
  } else if (fabs(right_output) < fabs(left_output) && right_output < min_output && right_output > 0) {
    left_output = left_output / right_output * min_output;
    right_output = min_output;
  } else if (fabs(left_output) <= fabs(right_output) && left_output > -min_output && left_output < 0) {
    right_output = right_output / left_output * -min_output;
    left_output = -min_output;
  } else if (fabs(right_output) < fabs(left_output) && right_output > -min_output && right_output < 0) {
    left_output = left_output / right_output * -min_output;
    right_output = -min_output;
  }
}

/*
 * Ensures output values do not exceed the specified maximum for both sides.
 * - left_output: Reference to left output voltage.
 * - right_output: Reference to right output voltage.
 * - max_output: Maximum allowed output voltage.
 */
void scaleToMax(double& left_output, double& right_output, double max_output) {
  // Scale outputs to ensure maximum voltage is not exceeded for both sides
  if (fabs(left_output) >= fabs(right_output) && left_output > max_output) {
    right_output = right_output / left_output * max_output;
    left_output = max_output;
  } else if (fabs(right_output) > fabs(left_output) && right_output > max_output) {
    left_output = left_output / right_output * max_output;
    right_output = max_output;
  } else if (fabs(left_output) > fabs(right_output) && left_output < -max_output) {
    right_output = right_output / left_output * -max_output;
    left_output = -max_output;
  } else if (fabs(right_output) > fabs(left_output) && right_output < -max_output) {
    left_output = left_output / right_output * -max_output;
    right_output = -max_output;
  }
}

// ============================================================================
// STALL WATCHDOG
// ============================================================================
//
// A move that is commanding real voltage and not moving is not going to arrive,
// and every millisecond it spends discovering that is auton time spent pushing
// on a wall. This watches the POSE rather than motor current, because from the
// motors' side a robot pinned against a field wall, a robot whose target is
// inside that wall, and a robot wedged on a goal all look the same -- and all
// three want the same answer, which is to give up and hand over to the next
// movement.
//
// Rotation counts as moving. A point move that starts badly out of line spends
// its first stretch turning on the spot with almost no linear velocity, and
// that is the algorithm working, not a stall.
//
// Set stall_timeout_msec to 0 in config/tuning.cpp to switch this off.

// Below this, the robot is not really being asked to move, so failing to move
// is not a stall -- it is an under-command, and the fix for that is the gains.
//
// 1.5 rather than 2.0 because of the gap it left: a boomerang finishing beside
// its carrot projects most of its drive command away through the cos() term and
// ends up asking for ~1.7 V at 1.9 inches of error -- too weak to look like a
// stall, too far out to satisfy the arrival tolerance. It sat there for 600 ms
// waiting for the time limit. Do not push this much lower; a genuine slow creep
// to the last half inch lives just underneath it.
static const double stall_min_volts = 1.5;
// What counts as "not moving", in inches/sec and degrees/sec.
static const double stall_min_vel = 1.0;
static const double stall_min_omega = 8.0;

static double stall_prev_x = 0, stall_prev_y = 0, stall_prev_h = 0,
              stall_prev_t = 0, stall_still_since = -1;

/*
 * stallReset
 * Arms the watchdog at the start of a movement.
 */
static void stallReset() {
  stall_prev_x = x_pos;
  stall_prev_y = y_pos;
  stall_prev_h = getInertialHeading();
  stall_prev_t = Brain.timer(msec);
  stall_still_since = -1;
}

/*
 * stallCheck
 * Call once per control tick with the volts just commanded. Returns true when
 * the robot has been asked to move but has not, for stall_timeout_msec.
 */
static bool stallCheck(double left_v, double right_v) {
  if (stall_timeout_msec <= 0) return false;
  double now = Brain.timer(msec);
  double dt = now - stall_prev_t;
  // Measure over a window rather than a single 10 ms tick: over one tick the
  // pose barely changes even at speed, and encoder quantization is most of it.
  if (dt < 50) return false;

  double h = getInertialHeading();
  double vel = hypot(x_pos - stall_prev_x, y_pos - stall_prev_y) / (dt / 1000.0);
  double omega = fabs(h - stall_prev_h) / (dt / 1000.0);
  stall_prev_x = x_pos;
  stall_prev_y = y_pos;
  stall_prev_h = h;
  stall_prev_t = now;

  bool asking = fabs(left_v) > stall_min_volts || fabs(right_v) > stall_min_volts;
  if (asking && vel < stall_min_vel && omega < stall_min_omega) {
    if (stall_still_since < 0) stall_still_since = now;
    return now - stall_still_since >= stall_timeout_msec;
  }
  stall_still_since = -1;
  return false;
}

// ============================================================================
// MAIN DRIVE AND TURN FUNCTIONS
// ============================================================================

/*
 * Turns the robot to a specified angle using PID control.
 * - turn_angle: Target angle to turn to (in degrees).
 * - time_limit_msec: Maximum time allowed for the turn (in milliseconds).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 */
void turnToAngle(double turn_angle, double time_limit_msec, bool exit, double max_output) {
  // Prepare for turn
  stopChassis(vex::brakeType::coast);
  is_turning = true;
  double threshold = 1;
  PID pid = PID(turn_kp, turn_ki, turn_kd);

  // Normalize and set PID target
  turn_angle = normalizeTarget(turn_angle);
  pid.setTarget(turn_angle);
  pid.setIntegralMax(0);  
  pid.setIntegralRange(3);
  pid.setSmallBigErrorTolerance(threshold, threshold * 3);
  pid.setSmallBigErrorDuration(50, 250);
  pid.setDerivativeTolerance(threshold * 4.5);

  // Draw baseline for visualization
  double draw_amplifier = 230 / fabs(turn_angle);
  Brain.Screen.clearScreen(black);
  Brain.Screen.setPenColor(green);
  Brain.Screen.drawLine(0, fabs(turn_angle) * draw_amplifier, 600, fabs(turn_angle) * draw_amplifier);
  Brain.Screen.setPenColor(red);

  // PID loop for turning
  double start_time = Brain.timer(msec);
  double output, raw_output = 0;
  double current_heading = getInertialHeading();
  double previous_heading = 0;
  int index = 1;
  telemetry::motionBegin("turnToAngle", turn_angle, 0, turn_angle, false, 1, max_output, time_limit_msec);
  if(exit == false && correct_angle < turn_angle) {
    // Turn right without stopping at end
    while (getInertialHeading() < turn_angle && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading); // PID update for heading
      raw_output = output;                  // pre-clamp, for the motion log
      // Draw heading trace
      // Throttle the live graph to 1-in-3 iterations: the per-iteration screen
      // write is the main source of loop-period jitter, which perturbs the
      // (dt-less) derivative term. Drawing less keeps the turn D term steadier.
      if (index % 3 == 0) Brain.Screen.drawLine(index * 3, fabs(previous_heading) * draw_amplifier, (index + 1) * 3, fabs(current_heading * draw_amplifier));
      index++;
      previous_heading = current_heading;
      // Clamp output
      if(output < min_output) output = min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;
      telemetry::motionTick(turn_angle - current_heading, raw_output, turn_angle, 0, output, -output);
      driveChassis(output, -output);
      wait(10, msec);
    }
  } else if(exit == false && correct_angle > turn_angle) {
    // Turn left without stopping at end
    while (getInertialHeading() > turn_angle && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);
      raw_output = output;  // pre-clamp, for the motion log
      // Throttle the live graph to 1-in-3 iterations: the per-iteration screen
      // write is the main source of loop-period jitter, which perturbs the
      // (dt-less) derivative term. Drawing less keeps the turn D term steadier.
      if (index % 3 == 0) Brain.Screen.drawLine(index * 3, fabs(previous_heading) * draw_amplifier, (index + 1) * 3, fabs(current_heading * draw_amplifier));
      index++;
      previous_heading = current_heading;
      if(output < min_output) output = min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;
      telemetry::motionTick(turn_angle - current_heading, raw_output, turn_angle, 0, -output, output);
      driveChassis(-output, output);
      wait(10, msec);
    }
  } else {
    // Standard PID turn
    while (!pid.targetArrived() && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);
      raw_output = output;  // pre-clamp, for the motion log
      // Throttle the live graph to 1-in-3 iterations: the per-iteration screen
      // write is the main source of loop-period jitter, which perturbs the
      // (dt-less) derivative term. Drawing less keeps the turn D term steadier.
      if (index % 3 == 0) Brain.Screen.drawLine(index * 3, fabs(previous_heading) * draw_amplifier, (index + 1) * 3, fabs(current_heading * draw_amplifier));
      index++;
      previous_heading = current_heading;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;
      telemetry::motionTick(turn_angle - current_heading, raw_output, turn_angle, 0, output, -output);
      driveChassis(output, -output);
      wait(10, msec);
    }
  }
  if(exit) {
    stopChassis(vex::hold);
  }
  telemetry::motionEnd(pid.targetArrived() ? "arrived" : "timeout_or_swept", exit);
  correct_angle = turn_angle;
  is_turning = false;
}

/*
 * Drives the robot a specified distance (in inches) using PID control.
 * - distance_in: Target distance to drive (positive or negative).
 * - time_limit_msec: Maximum time allowed for the move (in milliseconds).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 */
void driveTo(double distance_in, double time_limit_msec, bool exit, double max_output) {
  // Store initial encoder values
  double start_left = getLeftRotationDegree(), start_right = getRightRotationDegree();
  stopChassis(vex::brakeType::coast);
  is_turning = true;
  double threshold = 0.5;
  int drive_direction = distance_in > 0 ? 1 : -1;
  double max_slew_fwd = drive_direction > 0 ? max_slew_accel_fwd : max_slew_decel_rev;
  double max_slew_rev = drive_direction > 0 ? max_slew_decel_fwd : max_slew_accel_rev;
  bool min_speed = false;
  if(!exit) {
    // Adjust slew rates and min speed for chaining
    if(!dir_change_start && dir_change_end) {
      max_slew_fwd = drive_direction > 0 ? 24 : max_slew_decel_rev;
      max_slew_rev = drive_direction > 0 ? max_slew_decel_fwd : 24;
    }
    if(dir_change_start && !dir_change_end) {
      max_slew_fwd = drive_direction > 0 ? max_slew_accel_fwd : 24;
      max_slew_rev = drive_direction > 0 ? 24 : max_slew_accel_rev;
      min_speed = true;
    }
    if(!dir_change_start && !dir_change_end) {
      max_slew_fwd = 24;
      max_slew_rev = 24;
      min_speed = true;
    }
  }

  distance_in = distance_in * drive_direction;
  PID pid_distance = PID(distance_kp, distance_ki, distance_kd);
  PID pid_heading = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  // Configure PID controllers
  pid_distance.setTarget(distance_in);
  pid_distance.setIntegralMax(3);
  // Only integrate inside the last 3 inches. The integral exists here to break
  // static friction when the proportional term has decayed below what it takes
  // to move a stopped robot; letting it wind up over a whole long drive would
  // turn it into overshoot instead.
  pid_distance.setIntegralRange(3);
  pid_distance.setSmallBigErrorTolerance(threshold, threshold * 3);
  // The big-tolerance arrival is the "close enough, stop trying" path, and at
  // 250 ms it was firing before the integral had built enough voltage to break
  // static friction -- a driveTo(-1) declared itself arrived after 261 ms
  // having travelled 0.00 inches. 500 ms gives the integral room to either move
  // the robot or hand over to the stall watchdog.
  pid_distance.setSmallBigErrorDuration(50, 500);
  pid_distance.setDerivativeTolerance(5);

  pid_heading.setTarget(normalizeTarget(correct_angle));
  pid_heading.setIntegralMax(0);  
  pid_heading.setIntegralRange(1);
  pid_heading.setSmallBigErrorTolerance(0, 0);
  pid_heading.setSmallBigErrorDuration(0, 0);
  pid_heading.setDerivativeTolerance(0);
  pid_heading.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0;
  double current_distance = 0, current_angle = 0;
  double head_target = normalizeTarget(correct_angle);
  const char* exit_reason = nullptr;  // set by whichever break fires
  stallReset();
  // Where a perfect drive would finish, so the log can report the miss the same
  // way it does for point moves: `along` is how far short the drive stopped and
  // `lat` is how far it veered off the line. Note this is the ODOMETRY's view of
  // the same move the encoders are driving -- the two disagreeing is itself
  // worth seeing, and means the tracking wheels need looking at.
  telemetry::motionBegin("driveTo",
                         x_pos + distance_in * drive_direction * sin(degToRad(head_target)),
                         y_pos + distance_in * drive_direction * cos(degToRad(head_target)),
                         head_target, true, drive_direction, max_output, time_limit_msec);

  // Main PID loop for driving straight
  while (((!pid_distance.targetArrived()) && Brain.timer(msec) - start_time <= time_limit_msec && exit) || (exit == false && current_distance < distance_in && Brain.timer(msec) - start_time <= time_limit_msec)) {
    // Calculate current distance and heading
    // SIGNED average of the two sides, not the average of their magnitudes.
    // With fabs() on each side, a pure rotation reads as forward travel: both
    // wheels turn, and taking the magnitude first throws away the cancellation.
    // So a move that has to unwind a heading error "completes" its distance by
    // turning on the spot -- 8.7 inches of it logged during a 95 degree turn.
    //
    // Worse, an unsigned distance can only ever grow, so once it passes the
    // target the PID reverses and driving back makes the error larger still.
    // That runs away: logged travelling 22 inches on a driveTo(-4).
    double left_travel = ((getLeftRotationDegree() - start_left) / 360.0) * wheel_distance_in;
    double right_travel = ((getRightRotationDegree() - start_right) / 360.0) * wheel_distance_in;
    current_distance = ((left_travel + right_travel) / 2.0) * drive_direction;
    current_angle = getInertialHeading();
    left_output = pid_distance.update(current_distance) * drive_direction;
    right_output = left_output;
    double logged_out = left_output;  // what the distance PID asked for, pre-clamp
    correction_output = pid_heading.update(current_angle);

    // Minimum Output Check
    if(min_speed) {
      scaleToMin(left_output, right_output, min_output);
    }
    if(!exit) {
      left_output = 24 * drive_direction;
      right_output = 24 * drive_direction;
    }

    left_output += correction_output;
    right_output -= correction_output;

    // Max Output Check
    scaleToMax(left_output, right_output, max_output);

    // Max Acceleration/Deceleration Check
    if(prev_left_output - left_output > max_slew_rev) {
      left_output = prev_left_output - max_slew_rev;
    }
    if(prev_right_output - right_output > max_slew_rev) {
      right_output = prev_right_output - max_slew_rev;
    }
    if(left_output - prev_left_output > max_slew_fwd) {
      left_output = prev_left_output + max_slew_fwd;
    }
    if(right_output - prev_right_output > max_slew_fwd) {
      right_output = prev_right_output + max_slew_fwd;
    }
    prev_left_output = left_output;
    prev_right_output = right_output;
    telemetry::motionTick(distance_in - current_distance, logged_out,
                          head_target, correction_output, left_output,
                          right_output);
    driveChassis(left_output, right_output);
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(10, msec);
  }
  if(!exit_reason) {
    exit_reason = pid_distance.targetArrived() ? "arrived"
                : (!exit && current_distance >= distance_in) ? "distance"
                : "timeout";
  }
  if(exit) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold);
  }
  telemetry::motionEnd(exit_reason, exit);
  is_turning = false;
}

/*
 * CurveCircle
 * Drives the robot in a circular arc with a specified radius and angle.
 * - result_angle_deg: Target ending angle (in degrees) for the arc.
 * - center_radius: Radius of the circle's center (positive for curve to the right, negative for curve to the left).
 * - time_limit_msec: Maximum time allowed for the curve (in milliseconds).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 */
void curveCircle(double result_angle_deg, double center_radius, double time_limit_msec, bool exit, double max_output) {
  // Store initial encoder values for both sides
  double start_right = getRightRotationDegree(), start_left = getLeftRotationDegree();
  double in_arc, out_arc;
  double real_angle = 0, current_angle = 0;
  double ratio, result_angle;

  // Normalize the target angle to be within +/-180 degrees of the current heading
  result_angle_deg = normalizeTarget(result_angle_deg);
  result_angle = (result_angle_deg - correct_angle) * 3.14159265359 / 180;

  // Calculate arc lengths for inner and outer wheels
  in_arc = fabs((fabs(center_radius) - (distance_between_wheels / 2)) * result_angle);
  out_arc = fabs((fabs(center_radius) + (distance_between_wheels / 2)) * result_angle);
  ratio = in_arc / out_arc;

  stopChassis(vex::brakeType::coast);
  is_turning = true;
  double threshold = 0.5;

  // Determine curve and drive direction
  int curve_direction = center_radius > 0 ? 1 : -1;
  int drive_direction = 0;
  if ((curve_direction == 1 && (result_angle_deg - correct_angle) > 0) || (curve_direction == -1 && (result_angle_deg - correct_angle) < 0)) {
    drive_direction = 1;
  } else {
    drive_direction = -1;
  }

  // Slew rate and minimum speed logic for chaining
  double max_slew_fwd = drive_direction > 0 ? max_slew_accel_fwd : max_slew_decel_rev;
  double max_slew_rev = drive_direction > 0 ? max_slew_decel_fwd : max_slew_accel_rev;
  bool min_speed = false;
  if(!exit) {
    if(!dir_change_start && dir_change_end) {
      max_slew_fwd = drive_direction > 0 ? 24 : max_slew_decel_rev;
      max_slew_rev = drive_direction > 0 ? max_slew_decel_fwd : 24;
    }
    if(dir_change_start && !dir_change_end) {
      max_slew_fwd = drive_direction > 0 ? max_slew_accel_fwd : 24;
      max_slew_rev = drive_direction > 0 ? 24 : max_slew_accel_rev;
      min_speed = true;
    }
    if(!dir_change_start && !dir_change_end) {
      max_slew_fwd = 24;
      max_slew_rev = 24;
      min_speed = true;
    }
  }

  // Initialize PID controllers for arc distance and heading correction
  PID pid_out = PID(distance_kp, distance_ki, distance_kd);
  PID pid_turn = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  pid_out.setTarget(out_arc);
  pid_out.setIntegralMax(0);  
  pid_out.setIntegralRange(5);
  pid_out.setSmallBigErrorTolerance(0.3, 0.9);
  pid_out.setSmallBigErrorDuration(50, 250);
  pid_out.setDerivativeTolerance(threshold * 4.5);

  pid_turn.setTarget(0);
  pid_turn.setIntegralMax(0);  
  pid_turn.setIntegralRange(1);
  pid_turn.setSmallBigErrorTolerance(0, 0);
  pid_turn.setSmallBigErrorDuration(0, 0);
  pid_turn.setDerivativeTolerance(0);
  pid_turn.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0;
  double current_right = 0, current_left = 0;

  // Main control loop for each curve/exit configuration
  if (curve_direction == -1 && exit == true) {
    // Left curve, stop at end
    while (!pid_out.targetArrived() && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_angle = getInertialHeading();
      current_right = fabs(((getRightRotationDegree() - start_right) / 360.0) * wheel_distance_in);
      // Calculate the real angle along the arc
      real_angle = current_right/out_arc * (result_angle_deg - correct_angle) + correct_angle;
      pid_turn.setTarget(normalizeTarget(real_angle));
      right_output = pid_out.update(current_right) * drive_direction;
      left_output = right_output * ratio;
      correction_output = pid_turn.update(current_angle);

      // Enforce minimum output if chaining
      if(min_speed) {
        scaleToMin(left_output, right_output, min_output);
      }

      // Apply heading correction
      left_output += correction_output;
      right_output -= correction_output;

      // Enforce maximum output
      scaleToMax(left_output, right_output, max_output);

      driveChassis(left_output, right_output);
      wait(10, msec);
    }
  } else if (curve_direction == 1 && exit == true) {
    // Right curve, stop at end
    while (!pid_out.targetArrived() && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_angle = getInertialHeading();
      current_left = fabs(((getLeftRotationDegree() - start_left) / 360.0) * wheel_distance_in);
      real_angle = current_left/out_arc * (result_angle_deg - correct_angle) + correct_angle;
      pid_turn.setTarget(normalizeTarget(real_angle));
      left_output = pid_out.update(current_left) * drive_direction;
      right_output = left_output * ratio;
      correction_output = pid_turn.update(current_angle);

      if(min_speed) {
        scaleToMin(left_output, right_output, min_output);
      }

      left_output += correction_output;
      right_output -= correction_output;

      scaleToMax(left_output, right_output, max_output);

      driveChassis(left_output, right_output);
      wait(10, msec);
    }
  } else if (curve_direction == -1 && exit == false) {
    // Left curve, chaining (do not stop at end)
    while (current_right < out_arc && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_angle = getInertialHeading();
      current_right = fabs(((getRightRotationDegree() - start_right) / 360.0) * wheel_distance_in);
      real_angle = current_right/out_arc * (result_angle_deg - correct_angle) + correct_angle;
      pid_turn.setTarget(normalizeTarget(real_angle));
      right_output = pid_out.update(current_right) * drive_direction;
      left_output = right_output * ratio;
      correction_output = pid_turn.update(current_angle);

      if(min_speed) {
        scaleToMin(left_output, right_output, min_output);
      }
      
      left_output += correction_output;
      right_output -= correction_output;

      scaleToMax(left_output, right_output, max_output);

      driveChassis(left_output, right_output);
      wait(10, msec);
    }
  } else {
    // Right curve, chaining (do not stop at end)
    while (current_left < out_arc && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_angle = getInertialHeading();
      current_left = fabs(((getLeftRotationDegree() - start_left) / 360.0) * wheel_distance_in);
      real_angle = current_left/out_arc * (result_angle_deg - correct_angle) + correct_angle;
      pid_turn.setTarget(normalizeTarget(real_angle));
      left_output = pid_out.update(current_left) * drive_direction;
      right_output = left_output * ratio;
      correction_output = pid_turn.update(current_angle);

      if(min_speed) {
        scaleToMin(left_output, right_output, min_output);
      }

      left_output += correction_output;
      right_output -= correction_output;

      scaleToMax(left_output, right_output, max_output);

      driveChassis(left_output, right_output);
      wait(10, msec);
    }
  }
  // Stop the chassis if required
  if(exit == true) {
    stopChassis(vex::brakeType::hold);
  }
  // Update the global heading
  correct_angle = result_angle_deg;
  is_turning = false;
}

/*
 * Swing
 * Performs a swing turn, rotating the robot around a point while driving forward or backward.
 * - swing_angle: Target angle to swing to (in degrees).
 * - drive_side: Which side of the drive moves (left or right); the other side holds.
 * - drive_direction: Direction to drive (1 for forward, -1 for backward).
 * - time_limit_msec: Maximum time allowed for the swing (in milliseconds).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 */
void swing(double swing_angle, vex::turnType drive_side, double drive_direction, double time_limit_msec, bool exit, double max_output) {
  stopChassis(vex::brakeType::coast); // Stop chassis before starting swing
  is_turning = true;                  // Set turning state
  double threshold = 1;
  PID pid = PID(turn_kp, turn_ki, turn_kd); // Initialize PID for turning

  swing_angle = normalizeTarget(swing_angle); // Normalize target angle
  pid.setTarget(swing_angle);                 // Set PID target
  pid.setIntegralMax(0);  
  pid.setIntegralRange(5);

  pid.setSmallBigErrorTolerance(threshold, threshold * 3);
  pid.setSmallBigErrorDuration(50, 250);
  pid.setDerivativeTolerance(threshold * 4.5);

  // Draw the baseline for visualization
  double draw_amplifier = 230 / fabs(swing_angle);
  Brain.Screen.clearScreen(black);
  Brain.Screen.setPenColor(green);
  Brain.Screen.drawLine(0, fabs(swing_angle) * draw_amplifier, 600, fabs(swing_angle) * draw_amplifier);
  Brain.Screen.setPenColor(red);

  // Start the PID loop
  double start_time = Brain.timer(msec);
  double output;
  double current_heading = correct_angle;
  double previous_heading = 0;
  int index = 1;
  int choice = 1;

  // Map the chosen drive side + direction to the swing case
  if(drive_side == vex::turnType::right && drive_direction == 1) {
    choice = 1;
  } else if(drive_side == vex::turnType::left && drive_direction == 1) {
    choice = 2;
  } else if(drive_side == vex::turnType::left && drive_direction == -1) {
    choice = 3;
  } else {
    choice = 4;
  }

  // Swing logic for each case, chaining (exit == false)
  if(choice == 1 && exit == false) {
    // Swing left, forward
    while (current_heading > swing_angle && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);

      // Draw heading trace
      // Throttle the live graph to 1-in-3 iterations to keep loop timing (and
      // thus the dt-less derivative term) steadier -- see turnToAngle.
      if (index % 3 == 0) Brain.Screen.drawLine(
          index * 3, fabs(previous_heading) * draw_amplifier,
          (index + 1) * 3, fabs(current_heading * draw_amplifier));
      index++;
      previous_heading = current_heading;

      // Clamp output
      if(output < min_output) output = min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;

      left_chassis.stop(hold); // Hold left, swing right
      right_chassis.spin(fwd, output * drive_direction, volt);
      wait(10, msec);
    }
  } else if(choice == 2 && exit == false) {
    // Swing right, forward
    while (current_heading < swing_angle && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);

      // Draw heading trace
      // Throttle the live graph to 1-in-3 iterations to keep loop timing (and
      // thus the dt-less derivative term) steadier -- see turnToAngle.
      if (index % 3 == 0) Brain.Screen.drawLine(
          index * 3, fabs(previous_heading) * draw_amplifier,
          (index + 1) * 3, fabs(current_heading * draw_amplifier));
      index++;
      previous_heading = current_heading;

      // Clamp output
      if(output < min_output) output = min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;

      left_chassis.spin(fwd, output * drive_direction, volt);
      right_chassis.stop(hold); // Hold right, swing left
      wait(10, msec);
    }
  } else if(choice == 3 && exit == false) {
    // Swing left, backward
    while (current_heading > swing_angle && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);

      // Draw heading trace
      // Throttle the live graph to 1-in-3 iterations to keep loop timing (and
      // thus the dt-less derivative term) steadier -- see turnToAngle.
      if (index % 3 == 0) Brain.Screen.drawLine(
          index * 3, fabs(previous_heading) * draw_amplifier,
          (index + 1) * 3, fabs(current_heading * draw_amplifier));
      index++;
      previous_heading = current_heading;

      // Clamp output
      if(output < min_output) output = min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;

      left_chassis.spin(fwd, output * drive_direction, volt);
      right_chassis.stop(hold);
      wait(10, msec);
    }
  } else {
    // Swing right, backward
    while (current_heading < swing_angle && Brain.timer(msec) - start_time <= time_limit_msec && exit == false) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);

      // Draw heading trace
      // Throttle the live graph to 1-in-3 iterations to keep loop timing (and
      // thus the dt-less derivative term) steadier -- see turnToAngle.
      if (index % 3 == 0) Brain.Screen.drawLine(
          index * 3, fabs(previous_heading) * draw_amplifier,
          (index + 1) * 3, fabs(current_heading * draw_amplifier));
      index++;
      previous_heading = current_heading;

      // Clamp output
      if(output < min_output) output = min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;

      left_chassis.stop(hold);
      right_chassis.spin(fwd, output * drive_direction, volt);
      wait(10, msec);
    }
  }

  // PID loop for exit == true (stop at end)
  while (!pid.targetArrived() && Brain.timer(msec) - start_time <= time_limit_msec && exit == true) {
    current_heading = getInertialHeading();
    output = pid.update(current_heading);

    // Draw heading trace (throttled 1-in-3 to keep loop timing steady)
    if (index % 3 == 0) Brain.Screen.drawLine(
        index * 3, fabs(previous_heading) * draw_amplifier,
        (index + 1) * 3, fabs(current_heading * draw_amplifier));
    index++;
    previous_heading = current_heading;

    // Clamp output
    if(output > max_output) output = max_output;
    else if(output < -max_output) output = -max_output;

    // Apply output to correct side based on swing direction
    switch(choice) {
    case 1:
      left_chassis.stop(hold);
      right_chassis.spin(fwd, -output * drive_direction, volt);
      break;
    case 2:
      left_chassis.spin(fwd, output * drive_direction, volt);
      right_chassis.stop(hold);
      break;
    case 3:
      left_chassis.spin(fwd, -output * drive_direction, volt);
      right_chassis.stop(hold);
      break;
    case 4:
      left_chassis.stop(hold);
      right_chassis.spin(fwd, output * drive_direction, volt);
      break;
    }
    wait(10, msec);
  }
  if(exit == true) {
    stopChassis(vex::hold); // Stop chassis at end if required
  }
  correct_angle = swing_angle; // Update global heading
  is_turning = false;          // Reset turning state
}

/*
 * heading_correction
 * Continuously adjusts the robot's heading to maintain a straight course.
 * Uses a PID controller to minimize the error between the current heading and the target heading.
 */
void correctHeading() {
  double output = 0;
  PID pid = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  pid.setTarget(correct_angle); // Set PID target to current heading
  pid.setIntegralRange(fabs(correct_angle) / 2.5);

  pid.setSmallBigErrorTolerance(0, 0);
  pid.setSmallBigErrorDuration(0, 0);
  pid.setDerivativeTolerance(0);
  pid.setArrive(false);

  // Continuously correct heading while enabled
  while(heading_correction) {
    pid.setTarget(correct_angle);
    if(is_turning == false) {
      output = pid.update(getInertialHeading());
      driveChassis(output, -output); // Apply correction to chassis
    }
    wait(10, msec);
  }
}

/*
 * setPos
 * Overrides the current odometry pose. Sets the tracked (x, y) position (inches,
 * origin = field center) and the heading (theta, degrees, same convention as
 * getInertialHeading(): 0 = +Y, 90 = +X, increasing clockwise). Use it to seed
 * the starting pose at the beginning of autonomous, or to snap the pose after a
 * known landmark.
 *
 * The request is handed to whichever track* odom loop is running, which applies
 * the heading + pose and re-seeds its own prev_* state in a single iteration, so
 * the loop never integrates the heading jump as a phantom translation. If no
 * odom loop consumes it within a short window (e.g. called before tracking has
 * started), it is applied directly here as a fallback.
 */
void setPos(double x, double y, double theta) {
  odom_set_x = x;
  odom_set_y = y;
  odom_set_theta = theta;
  odom_set_pending = true;

  // Wait briefly for the odom loop to apply it (atomic path); fall back to a
  // direct write if nothing consumes the request.
  double start = Brain.timer(msec);
  while (odom_set_pending && Brain.timer(msec) - start < 60) {
    wait(5, msec);
  }
  if (odom_set_pending) {
    inertial_sensor.setRotation(theta, degrees);
    correct_angle = theta;
    x_pos = x;
    y_pos = y;
    odom_set_pending = false;
  }
}

/*
 * trackNoOdomWheel
 * Tracks the robot's position using only drivetrain encoders and inertial sensor.
 * Assumes no external odometry tracking wheels.
 */
void trackNoOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_left_deg = getLeftRotationDegree(), prev_right_deg = getRightRotationDegree();
  double delta_local_y_in = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_left_deg = getLeftRotationDegree();
      prev_right_deg = getRightRotationDegree();
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    double heading_rad = degToRad(getInertialHeading());
    double left_deg = getLeftRotationDegree();
    double right_deg = getRightRotationDegree();
    double delta_heading_rad = heading_rad - prev_heading_rad; // Change in heading (radians)
    double delta_left_in = (left_deg - prev_left_deg) * wheel_distance_in / 360.0;   // Left wheel delta (inches)
    double delta_right_in = (right_deg - prev_right_deg) * wheel_distance_in / 360.0; // Right wheel delta (inches)
    // If no heading change, treat as straight movement
    if (fabs(delta_heading_rad) < 1e-6) {
      delta_local_y_in = (delta_left_in + delta_right_in) / 2.0;
    } else {
      // Calculate arc movement for each wheel
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      double delta_local_y_left_in = sin_multiplier * (delta_left_in / delta_heading_rad + distance_between_wheels / 2.0);
      double delta_local_y_right_in = sin_multiplier * (delta_right_in / delta_heading_rad + distance_between_wheels / 2.0);
      delta_local_y_in = (delta_local_y_left_in + delta_local_y_right_in) / 2.0;
    }
    // Update global position using polar coordinates
    double polar_angle_rad = prev_heading_rad + delta_heading_rad / 2.0;
    double polar_radius_in = delta_local_y_in;

    x_pos += polar_radius_in * sin(polar_angle_rad);
    y_pos += polar_radius_in * cos(polar_angle_rad);

    prev_heading_rad = heading_rad;
    prev_left_deg = left_deg;
    prev_right_deg = right_deg;

    wait(10, msec);
  }
}

/*
 * trackXYOdomWheel
 * Tracks the robot’s position using both horizontal and vertical odometry wheels plus inertial heading.
 */
void trackXYOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_horizontal_pos_deg = horizontal_tracker.position(degrees), prev_vertical_pos_deg = vertical_tracker.position(degrees);
  double delta_local_x_in = 0, delta_local_y_in = 0;
  double local_polar_angle_rad = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_horizontal_pos_deg = horizontal_tracker.position(degrees);
      prev_vertical_pos_deg = vertical_tracker.position(degrees);
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    odom_ticks++; // TEMP DIAGNOSTIC: proves this loop is actually executing
    double heading_rad = degToRad(getInertialHeading());
    double horizontal_pos_deg = horizontal_tracker.position(degrees);
    double vertical_pos_deg = vertical_tracker.position(degrees);
    double delta_heading_rad = heading_rad - prev_heading_rad;
    double delta_horizontal_in = (horizontal_pos_deg - prev_horizontal_pos_deg) * horizontal_tracker_diameter * M_PI / 360.0; // horizontal tracker delta (inches)
    double delta_vertical_in = (vertical_pos_deg - prev_vertical_pos_deg) * vertical_tracker_diameter * M_PI / 360.0; // vertical tracker delta (inches)

    // Calculate local movement based on heading change
    if (fabs(delta_heading_rad) < 1e-6) {
      delta_local_x_in = delta_horizontal_in;
      delta_local_y_in = delta_vertical_in;
    } else {
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      delta_local_x_in = sin_multiplier * ((delta_horizontal_in / delta_heading_rad) + horizontal_tracker_dist_from_center);
      delta_local_y_in = sin_multiplier * ((delta_vertical_in / delta_heading_rad) + vertical_tracker_dist_from_center);
    }

    // Avoid undefined atan2(0, 0)
    if (fabs(delta_local_x_in) < 1e-6 && fabs(delta_local_y_in) < 1e-6) {
      local_polar_angle_rad = 0;
    } else {
      local_polar_angle_rad = atan2(delta_local_y_in, delta_local_x_in);
    }
    double polar_radius_in = sqrt(pow(delta_local_x_in, 2) + pow(delta_local_y_in, 2));
    double polar_angle_rad = local_polar_angle_rad - heading_rad - (delta_heading_rad / 2);

    x_pos += polar_radius_in * cos(polar_angle_rad);
    y_pos += polar_radius_in * sin(polar_angle_rad);

    prev_heading_rad = heading_rad;
    prev_horizontal_pos_deg = horizontal_pos_deg;
    prev_vertical_pos_deg = vertical_pos_deg;

    wait(10, msec);
  }
}

/*
 * trackXOdomWheel
 * Tracks position using only horizontal odometry wheel + drivetrain encoders + inertial heading.
 */
void trackXOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_horizontal_pos_deg = horizontal_tracker.position(degrees);
  double prev_left_deg = getLeftRotationDegree(), prev_right_deg = getRightRotationDegree();
  double delta_local_x_in = 0, delta_local_y_in = 0;
  double local_polar_angle_rad = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_horizontal_pos_deg = horizontal_tracker.position(degrees);
      prev_left_deg = getLeftRotationDegree();
      prev_right_deg = getRightRotationDegree();
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    double heading_rad = degToRad(getInertialHeading());
    double horizontal_pos_deg = horizontal_tracker.position(degrees);
    double left_deg = getLeftRotationDegree();
    double right_deg = getRightRotationDegree();
    double delta_heading_rad = heading_rad - prev_heading_rad;
    double delta_horizontal_in = (horizontal_pos_deg - prev_horizontal_pos_deg) * horizontal_tracker_diameter * M_PI / 360.0; // horizontal tracker delta (inches)
    double delta_left_in = (left_deg - prev_left_deg) * wheel_distance_in / 360.0;   // Left wheel delta (inches)
    double delta_right_in = (right_deg - prev_right_deg) * wheel_distance_in / 360.0; // Right wheel delta (inches)

    // Calculate local movement based on heading change
    if (fabs(delta_heading_rad) < 1e-6) {
      delta_local_x_in = delta_horizontal_in;
      delta_local_y_in = (delta_left_in + delta_right_in) / 2.0;
    } else {
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      delta_local_x_in = sin_multiplier * ((delta_horizontal_in / delta_heading_rad) + horizontal_tracker_dist_from_center);
      double delta_local_y_left_in = sin_multiplier * (delta_left_in / delta_heading_rad + distance_between_wheels / 2.0);
      double delta_local_y_right_in = sin_multiplier * (delta_right_in / delta_heading_rad + distance_between_wheels / 2.0);
      delta_local_y_in = (delta_local_y_left_in + delta_local_y_right_in) / 2.0;
    }

    if (fabs(delta_local_x_in) < 1e-6 && fabs(delta_local_y_in) < 1e-6) {
      local_polar_angle_rad = 0;
    } else {
      local_polar_angle_rad = atan2(delta_local_y_in, delta_local_x_in);
    }
    double polar_radius_in = sqrt(pow(delta_local_x_in, 2) + pow(delta_local_y_in, 2));
    double polar_angle_rad = local_polar_angle_rad - heading_rad - (delta_heading_rad / 2);

    x_pos += polar_radius_in * cos(polar_angle_rad);
    y_pos += polar_radius_in * sin(polar_angle_rad);
    
    prev_heading_rad = heading_rad;
    prev_horizontal_pos_deg = horizontal_pos_deg;
    prev_left_deg = left_deg;
    prev_right_deg = right_deg;

    wait(10, msec);
  }
}

/*
 * trackYOdomWheel
 * Tracks position using only vertical odometry wheel + inertial heading.
 */
void trackYOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_vertical_pos_deg = vertical_tracker.position(degrees);
  double delta_local_y_in = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_vertical_pos_deg = vertical_tracker.position(degrees);
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    double heading_rad = degToRad(getInertialHeading());
    double vertical_pos_deg = vertical_tracker.position(degrees);
    double delta_heading_rad = heading_rad - prev_heading_rad;
    double delta_vertical_in = (vertical_pos_deg - prev_vertical_pos_deg) * vertical_tracker_diameter * M_PI / 360.0; // vertical tracker delta (inches)

    // Calculate local movement based on heading change
    if (fabs(delta_heading_rad) < 1e-6) {
      delta_local_y_in = delta_vertical_in;
    } else {
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      delta_local_y_in = sin_multiplier * ((delta_vertical_in / delta_heading_rad) + vertical_tracker_dist_from_center);
    }

    double polar_angle_rad = prev_heading_rad + delta_heading_rad / 2.0;
    double polar_radius_in = delta_local_y_in;

    x_pos += polar_radius_in * cos(polar_angle_rad);
    y_pos += polar_radius_in * sin(polar_angle_rad);

    prev_heading_rad = heading_rad;
    prev_vertical_pos_deg = vertical_pos_deg;

    wait(10, msec);
  }
}

/*
 * turnToPoint
 * Turns the robot to face a specific point in the field.
 * - x, y: Coordinates of the target point.
 * - direction: Direction to face the point (1 for forward, -1 for backward).
 * - time_limit_msec: Maximum time allowed for the turn (in milliseconds).
 */
void turnToPoint(double x, double y, int direction, double time_limit_msec) {
  stopChassis(vex::brakeType::coast); // Stop chassis before turning
  is_turning = true;                  // Set turning state
  double threshold = 1, add = 0;
  if(direction == -1) {
    add = 180; // Add 180 degrees if turning to face backward
  }
  // Calculate target angle using atan2 and normalize
  double turn_angle = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
  PID pid = PID(turn_kp, turn_ki, turn_kd);

  pid.setTarget(turn_angle); // Set PID target
  pid.setIntegralMax(0);  
  pid.setIntegralRange(3);

  pid.setSmallBigErrorTolerance(threshold, threshold * 3);
  pid.setSmallBigErrorDuration(100, 500);
  pid.setDerivativeTolerance(threshold * 4.5);

  // Draw the baseline for visualization
  double draw_amplifier = 230 / fabs(turn_angle);
  Brain.Screen.clearScreen(black);
  Brain.Screen.setPenColor(green);
  Brain.Screen.drawLine(0, fabs(turn_angle) * draw_amplifier, 
                        600, fabs(turn_angle) * draw_amplifier);
  Brain.Screen.setPenColor(red);

  // Start the PID loop
  double start_time = Brain.timer(msec);
  double output;
  double current_heading;
  double previous_heading = 0;
  int index = 1;
  while (!pid.targetArrived() && Brain.timer(msec) - start_time <= time_limit_msec) {
    // Continuously update target as robot moves
    pid.setTarget(normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add));
    current_heading = getInertialHeading();
    output = pid.update(current_heading);

    // Draw heading trace (throttled 1-in-3 to keep loop timing steady)
    if (index % 3 == 0) Brain.Screen.drawLine(
        index * 3, fabs(previous_heading) * draw_amplifier,
        (index + 1) * 3, fabs(current_heading * draw_amplifier));
    index++;
    previous_heading = current_heading;

    driveChassis(output, -output); // Apply output to chassis
    wait(10, msec);
  }  
  stopChassis(vex::hold); // Stop at end
  correct_angle = getInertialHeading(); // Update global heading
  is_turning = false;                   // Reset turning state
}

/*
 * moveToPoint
 * Moves the robot to a specific point in the field, adjusting heading as needed.
 * - x, y: Coordinates of the target point.
 * - dir: Direction to move in (1 for forward, -1 for backward).
 * - time_limit_msec: Maximum time allowed for the move (in milliseconds).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 * - overturn: If true, allows overturning for sharp turns.
 */
void moveToPoint(double x, double y, int dir, double time_limit_msec, bool exit, double max_output, bool overturn) {
  stopChassis(vex::brakeType::coast); // Stop chassis before moving
  is_turning = true;                  // Set turning state
  double threshold = 0.5;
  int add = dir > 0 ? 0 : 180;
  double max_slew_fwd = dir > 0 ? max_slew_accel_fwd : max_slew_decel_rev;
  double max_slew_rev = dir > 0 ? max_slew_decel_fwd : max_slew_accel_rev;
  bool min_speed = false;
  if(!exit) {
    // Adjust slew rates and min speed for chaining
    if(!dir_change_start && dir_change_end) {
      max_slew_fwd = dir > 0 ? 24 : max_slew_decel_rev;
      max_slew_rev = dir > 0 ? max_slew_decel_fwd : 24;
    }
    if(dir_change_start && !dir_change_end) {
      max_slew_fwd = dir > 0 ? max_slew_accel_fwd : 24;
      max_slew_rev = dir > 0 ? 24 : max_slew_accel_rev;
      min_speed = true;
    }
    if(!dir_change_start && !dir_change_end) {
      max_slew_fwd = 24;
      max_slew_rev = 24;
      min_speed = true;
    }
  }

  PID pid_distance = PID(distance_kp, distance_ki, distance_kd);
  PID pid_heading = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  // Set PID targets for distance and heading
  pid_distance.setTarget(hypot(x - x_pos, y - y_pos));
  // Integrate only inside the last 3 inches, and cap what it can contribute at
  // 3 V. The cap was 0, which in this PID means "do not clamp at all" rather
  // than "no integral" -- harmless while distance_ki was 0, an unbounded windup
  // the moment it is not.
  pid_distance.setIntegralMax(3);
  pid_distance.setIntegralRange(3);
  pid_distance.setSmallBigErrorTolerance(threshold, threshold * 3);
  // The big-tolerance arrival is the "close enough, stop trying" path, and at
  // 250 ms it was firing before the integral had built enough voltage to break
  // static friction -- a driveTo(-1) declared itself arrived after 261 ms
  // having travelled 0.00 inches. 500 ms gives the integral room to either move
  // the robot or hand over to the stall watchdog.
  pid_distance.setSmallBigErrorDuration(50, 500);
  pid_distance.setDerivativeTolerance(5);
  
  pid_heading.setTarget(normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add));
  pid_heading.setIntegralMax(0);  
  pid_heading.setIntegralRange(1);
  
  pid_heading.setSmallBigErrorTolerance(0, 0);
  pid_heading.setSmallBigErrorDuration(0, 0);
  pid_heading.setDerivativeTolerance(0);
  pid_heading.setArrive(false);

  // Reset the chassis
  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0;
  // How far past the target plane the robot is allowed to be before the
  // crossing check fires. The check is "(robot - target) . heading >=
  // -exittolerance", so a positive number here exits EARLY by that many inches.
  double exittolerance = 0;
  // Inside this radius the bearing to the target swings wildly (and is
  // meaningless once the robot is sitting on the point), so the heading target
  // stops following it and latches at the last good bearing.
  double close_radius = 8;
  // The crossing test is only trusted inside this radius -- see the note at the
  // check itself, and the same guard in boomerang().
  double cross_check_radius = 10;
  bool perpendicular_line = false, prev_perpendicular_line = true;

  double current_angle = 0, overturn_value = 0;
  double head_target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
  const char* exit_reason = nullptr;  // set by whichever break fires
  stallReset();
  telemetry::motionBegin("moveToPoint", x, y, head_target, true, dir, max_output, time_limit_msec);

  // Main PID loop for moving to point
  while ((!pid_distance.targetArrived()) && Brain.timer(msec) - start_time <= time_limit_msec) {
    // Continuously update targets as robot moves
    if(hypot(x - x_pos, y - y_pos) > close_radius) {
      head_target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
      pid_heading.setTarget(head_target);
    }
    pid_distance.setTarget(hypot(x - x_pos, y - y_pos));
    current_angle = getInertialHeading();
    // Calculate drive output based on heading and distance
    left_output = pid_distance.update(0) * cos(degToRad(atan2(x - x_pos, y - y_pos) * 180 / M_PI + add - current_angle)) * dir;
    right_output = left_output;
    double logged_out = left_output;  // what the distance PID asked for, pre-clamp
    // Check if robot has crossed the perpendicular line to the target
    perpendicular_line = ((y_pos - y) * -cos(degToRad(normalizeTarget(current_angle + add))) <= (x_pos - x) * sin(degToRad(normalizeTarget(current_angle + add))) + exittolerance);
    // Only trusted near the target: far out, the robot's distance to the plane
    // is odometry noise and one wobble across it reads as an arrival. The
    // transition is still tracked every tick, so only the break is gated.
    if(perpendicular_line && !prev_perpendicular_line && hypot(x - x_pos, y - y_pos) < cross_check_radius) {
      exit_reason = "crossed_line";
      break;
    }
    prev_perpendicular_line = perpendicular_line;

    // Heading correction stays on all the way in, against the latched target
    // set above. Switching it off near the target would leave the last stretch
    // steered open-loop, and whatever heading error the robot carried into it
    // becomes lateral error at the point.
    correction_output = pid_heading.update(current_angle);

    // Minimum Output Check
    if(min_speed) {
      scaleToMin(left_output, right_output, min_output);
    }

    // Overturn logic for sharp turns
    overturn_value = fabs(left_output) + fabs(correction_output) - max_output;
    if(overturn_value > 0 && overturn) {
      if(left_output > 0) {
        left_output -= overturn_value;
      }
      else {
        left_output += overturn_value;
      }
    }
    right_output = left_output;
    left_output = left_output + correction_output;
    right_output = right_output - correction_output;

    // Max Output Check
    scaleToMax(left_output, right_output, max_output);

    // Max Acceleration/Deceleration Check
    if(prev_left_output - left_output > max_slew_rev) {
      left_output = prev_left_output - max_slew_rev;
    }
    if(prev_right_output - right_output > max_slew_rev) {
      right_output = prev_right_output - max_slew_rev;
    }
    if(left_output - prev_left_output > max_slew_fwd) {
      left_output = prev_left_output + max_slew_fwd;
    }
    if(right_output - prev_right_output > max_slew_fwd) {
      right_output = prev_right_output + max_slew_fwd;
    }
    prev_left_output = left_output;
    prev_right_output = right_output;
    telemetry::motionTick(hypot(x - x_pos, y - y_pos), logged_out, head_target,
                          correction_output, left_output, right_output);
    driveChassis(left_output, right_output); // Apply output to chassis
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(10, msec);
  }
  if(!exit_reason) exit_reason = pid_distance.targetArrived() ? "arrived" : "timeout";
  if(exit == true) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold); // Stop at end if required
  }
  telemetry::motionEnd(exit_reason, exit);
  correct_angle = getInertialHeading(); // Update global heading
  is_turning = false;                   // Reset turning state
}

/*
 * boomerang
 * Drives the robot in a boomerang-shaped path to a target point.
 * - x, y: Coordinates of the target point.
 * - a: Final angle of the robot to target (in degrees).
 * - dlead: Distance to lead the target by (in inches, set higher for curvier path, don't set above 0.6).
 * - time_limit_msec: Maximum time allowed for the maneuver (in milliseconds).
 * - dir: Direction to move in (1 for forward, -1 for backward).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 * - overturn: If true, allows overturning for sharp turns.
 * - slow_dist: Distance from target (in inches) at which to start slowing down (0 disables).
 * - slow_output: Voltage cap when at the target; ramps linearly from max_output at slow_dist.
 */
void boomerang(double x, double y, int dir, double a, double dlead, double time_limit_msec, bool exit, double max_output, bool overturn, double slow_dist, double slow_output) {
  stopChassis(vex::brakeType::coast); // Stop chassis before moving
  is_turning = true;                  // Set turning state
  double threshold = 0.5;
  int add = dir > 0 ? 0 : 180;
  double max_slew_fwd = dir > 0 ? max_slew_accel_fwd : max_slew_decel_rev;
  double max_slew_rev = dir > 0 ? max_slew_decel_fwd : max_slew_accel_rev;
  bool min_speed = false;
  if(!exit) {
    // Adjust slew rates and min speed for chaining
    if(!dir_change_start && dir_change_end) {
      max_slew_fwd = dir > 0 ? 24 : max_slew_decel_rev;
      max_slew_rev = dir > 0 ? max_slew_decel_fwd : 24;
    }
    if(dir_change_start && !dir_change_end) {
      max_slew_fwd = dir > 0 ? max_slew_accel_fwd : 24;
      max_slew_rev = dir > 0 ? 24 : max_slew_accel_rev;
      min_speed = true;
    }
    if(!dir_change_start && !dir_change_end) {
      max_slew_fwd = 24;
      max_slew_rev = 24;
      min_speed = true;
    }
  }

  PID pid_distance = PID(distance_kp, distance_ki, distance_kd);
  PID pid_heading = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  pid_distance.setTarget(0); // Target is dynamically updated
  pid_distance.setIntegralMax(3);
  // Only integrate inside the last 3 inches -- see the note in driveTo.
  pid_distance.setIntegralRange(3);
  pid_distance.setSmallBigErrorTolerance(threshold, threshold * 3);
  // The big-tolerance arrival is the "close enough, stop trying" path, and at
  // 250 ms it was firing before the integral had built enough voltage to break
  // static friction -- a driveTo(-1) declared itself arrived after 261 ms
  // having travelled 0.00 inches. 500 ms gives the integral room to either move
  // the robot or hand over to the stall watchdog.
  pid_distance.setSmallBigErrorDuration(50, 500);
  pid_distance.setDerivativeTolerance(5);

  pid_heading.setTarget(normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos))));
  pid_heading.setIntegralMax(0);  
  pid_heading.setIntegralRange(1);
  pid_heading.setSmallBigErrorTolerance(0, 0);
  pid_heading.setSmallBigErrorDuration(0, 0);
  pid_heading.setDerivativeTolerance(0);
  pid_heading.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0, slip_speed = 0, overturn_value = 0;
  // How far past the target plane the robot is allowed to be before the
  // crossing check fires. Positive numbers exit EARLY (the check is
  // "(robot - target) . heading >= -exit_tolerance"), so keep this at 0 unless
  // you deliberately want to stop short.
  double exit_tolerance = 0;
  // Radius around the target at which a settling move gives up and stops. The
  // robot is still rolling when this fires, so anything large enough to matter
  // here shows up as a variable undershoot. Raise it only if the move stalls
  // out and runs to its time limit instead of arriving.
  double arrive_radius = 1;
  // The crossing test is only trusted inside this radius -- see the note at the
  // check itself. Comfortably larger than any legitimate overshoot, small
  // enough to exclude an approach running parallel to the plane.
  double cross_check_radius = 10;
  bool perpendicular_line = false, prev_perpendicular_line = true;
  double current_angle = 0, hypotenuse = 0, carrot_x = 0, carrot_y = 0;
  double head_target = 0;
  int prev_head_source = 0;  // which heading source the last tick used
  const char* exit_reason = nullptr;  // set by whichever break fires
  bool reached_target = false;        // did it actually get there
  stallReset();
  telemetry::motionBegin("boomerang", x, y, a, true, dir, max_output, time_limit_msec);

  // Main PID loop for boomerang path
  while ((!pid_distance.targetArrived()) && Brain.timer(msec) - start_time <= time_limit_msec) {
    hypotenuse = hypot(x_pos - x, y_pos - y); // Distance to target
    // Calculate carrot point for path leading
    carrot_x = x - hypotenuse * sin(degToRad(a + add)) * dlead;
    carrot_y = y - hypotenuse * cos(degToRad(a + add)) * dlead;
    pid_distance.setTarget(hypot(carrot_x - x_pos, carrot_y - y_pos) * dir);
    current_angle = getInertialHeading();
    // Calculate drive output based on carrot point
    left_output = pid_distance.update(0) * cos(degToRad(atan2(carrot_x - x_pos, carrot_y - y_pos) * 180 / M_PI + add - current_angle));
    right_output = left_output;
    double logged_out = left_output;  // what the distance PID asked for, pre-clamp
    // Check if robot has crossed the perpendicular line to the target.
    // The line is measured along the direction of travel (a + add), not the
    // final heading, so it triggers on reverse moves too -- on those the robot
    // approaches the plane from the other side.
    perpendicular_line = ((y_pos - y) * -cos(degToRad(normalizeTarget(a + add))) <= (x_pos - x) * sin(degToRad(normalizeTarget(a + add))) + exit_tolerance);
    // The crossing only means "I have passed the target" when the robot is
    // actually near it. Far out -- and especially when the approach runs nearly
    // parallel to the plane, which is exactly what happens when the robot has
    // to loop around onto its final heading -- its distance to that plane is a
    // fraction of an inch of odometry noise, and one wobble across reads as an
    // arrival. Logged doing that 13.65 inches out, 119 degrees off heading.
    //
    // The transition is still tracked every tick; only the break is gated, so
    // coming into range already past the plane cannot fire it spuriously.
    if(perpendicular_line && !prev_perpendicular_line && hypotenuse < cross_check_radius) {
      exit_reason = "crossed_line";
      reached_target = true;
      break;
    }
    prev_perpendicular_line = perpendicular_line;

    // Minimum Output Check
    if(min_speed) {
      scaleToMin(left_output, right_output, min_output);
    }

    // Heading correction. Three sources, in order of how close the robot is:
    // aim at the carrot, then at the target itself, then just hold the final
    // angle. The switch between them is a STEP in the heading target -- 25 to
    // 55 degrees of it -- so two things guard it.
    //
    // Hysteresis first: each threshold is an inch looser to leave than to
    // enter. Without it the robot hovering at exactly 8 inches from its carrot
    // flips source every tick, which is what happened here; the heading target
    // chattered between two values 28 degrees apart for a second at a time.
    //
    // Then a derivative reset on every real change, because a step in the
    // target reads as an enormous rate of change: logged at 113 V of heading
    // correction on one flip and 230 V on another, both of which arrive as the
    // drive slamming into a turn it was never asked for.
    double carrot_dist = hypot(carrot_x - x_pos, carrot_y - y_pos);
    double target_dist = hypot(x - x_pos, y - y_pos);
    int head_source;
    if(carrot_dist > (prev_head_source == 1 ? 7.0 : 8.0)) {
      head_source = 1;
      head_target = normalizeTarget(radToDeg(atan2(carrot_x - x_pos, carrot_y - y_pos)) + add);
    } else if(target_dist > (prev_head_source == 2 ? 5.0 : 6.0)) {
      head_source = 2;
      head_target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
    } else {
      head_source = 3;
      head_target = normalizeTarget(a);
    }
    if(prev_head_source != 0 && head_source != prev_head_source) {
      pid_heading.resetDerivative();
    }
    prev_head_source = head_source;
    pid_heading.setTarget(head_target);
    correction_output = pid_heading.update(current_angle);
    if(head_source == 3 && exit && target_dist < arrive_radius) {
      exit_reason = "arrive_radius";
      reached_target = true;
      break;
    }

    // Limit slip speed for smoother curves
    slip_speed = sqrt(chase_power * getRadius(x_pos, y_pos, carrot_x, carrot_y, current_angle) * 9.8);
    if(left_output > slip_speed) {
      left_output = slip_speed;
    } else if(left_output < -slip_speed) {
      left_output = -slip_speed;
    }

    // Ramp the voltage cap down from max_output to slow_output inside slow_dist
    double effective_max = max_output;
    if(slow_dist > 0 && hypotenuse < slow_dist) {
      effective_max = slow_output + (max_output - slow_output) * (hypotenuse / slow_dist);
    }

    // Overturn logic for sharp turns
    overturn_value = fabs(left_output) + fabs(correction_output) - effective_max;
    if(overturn_value > 0 && overturn) {
      if(left_output > 0) {
        left_output -= overturn_value;
      }
      else {
        left_output += overturn_value;
      }
    }
    right_output = left_output;
    left_output = left_output + correction_output;
    right_output = right_output - correction_output;

    // Max Output Check
    scaleToMax(left_output, right_output, effective_max);

    // Max Acceleration/Deceleration Check
    if(prev_left_output - left_output > max_slew_rev) {
      left_output = prev_left_output - max_slew_rev;
    }
    if(prev_right_output - right_output > max_slew_rev) {
      right_output = prev_right_output - max_slew_rev;
    }
    if(left_output - prev_left_output > max_slew_fwd) {
      left_output = prev_left_output + max_slew_fwd;
    }
    if(right_output - prev_right_output > max_slew_fwd) {
      right_output = prev_right_output + max_slew_fwd;
    }
    prev_left_output = left_output;
    prev_right_output = right_output;
    telemetry::motionTick(hypot(carrot_x - x_pos, carrot_y - y_pos) * dir,
                          logged_out, head_target, correction_output,
                          left_output, right_output);
    driveChassis(left_output, right_output); // Apply output to chassis
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(10, msec);
  }
  if(!exit_reason) {
    reached_target = pid_distance.targetArrived();
    exit_reason = reached_target ? "arrived" : "timeout";
  }
  if(exit) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold); // Stop at end if required
  }
  telemetry::motionEnd(exit_reason, exit);
  // Only claim the commanded heading if the move actually got there. A move
  // that stalled or ran out of clock can be a long way off `a`, and leaving
  // correct_angle at a heading the robot is 110 degrees away from hands the
  // next driveTo a spin instead of a drive -- which is how a single failed
  // boomerang takes the rest of the routine with it.
  correct_angle = reached_target ? a : getInertialHeading();
  is_turning = false;     // Reset turning state
}

// ============================================================================
// DISTANCE SENSOR POSITION RESET FUNCTIONS
// ============================================================================

/*
 * resetPositionWithSensor
 * Resets position using a distance sensor based on which wall the robot is facing.
 * Only resets X or Y position (not both) based on the wall being measured.
 * 
 * - sensor: Distance sensor to use
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - sensor_angle_offset: Angle offset for the sensor direction (0° = front, 90° = right, 180° = back, 270° = left)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)

 ** - IMPORTANT NOTE FOR THE USER - **
 * - DO NOT CALL THIS FUNCTION DIRECTLY, use the specific direction functions below instead.
 */
void resetPositionWithSensor(vex::distance& sensor, double s_x, double s_y, double sensor_angle_offset, double field_half_size) {
    double sensorReading = sensor.objectDistance(inches);
  
    if (sensorReading < 0 || sensorReading > 200) {
        // Say so. Returning quietly leaves the pose at whatever setPos() guessed
        // and there is nothing in the log to distinguish that from a reset that
        // worked and agreed -- which is how a start position ends up inches out
        // with every move after it inheriting the error.
        telemetry::motionMark("POSE RESET REJECTED (sensor out of range)");
        return;
    }
    
    double current_heading_deg = getInertialHeading();
    double sensor_heading_deg = current_heading_deg + sensor_angle_offset;
    
    // Normalize to 0–360
    double heading = fmod(sensor_heading_deg, 360.0);
    if (heading < 0) heading += 360;

    bool resettingX = false;
    double wallAngle = 0;
    double wallSign = 1.0;

    // Identify which wall we are looking at
    if (heading <= 45 || heading >= 315)      { resettingX = false; wallAngle = 0;   wallSign = 1.0; }  // North (+Y)
    else if (heading > 45 && heading <= 135)  { resettingX = true;  wallAngle = 90;  wallSign = 1.0; }  // East (+X)
    else if (heading > 135 && heading <= 225) { resettingX = false; wallAngle = 180; wallSign = -1.0; } // South (-Y)
    else                                      { resettingX = true;  wallAngle = 270; wallSign = -1.0; } // West (-X)

    // Calculate the perpendicular distance from sensor to wall
    double angleErrorRad = (heading - wallAngle) * M_PI / 180.0;
    double perpendicularDistance = sensorReading * cos(angleErrorRad);

    // Convert robot heading to radians
    double thetaRad = current_heading_deg * M_PI / 180.0;
    double rotatedOffset;

    if (resettingX) {
        // Contribution of the sensor's X/Y physical position to the X-axis distance
        rotatedOffset = (s_x * cos(thetaRad)) + (s_y * sin(thetaRad));
    } else {
        // Contribution of the sensor's X/Y physical position to the Y-axis distance
        rotatedOffset = (-s_x * sin(thetaRad)) + (s_y * cos(thetaRad));
    }

    // Final Position Calculation
    double wallToCenter = perpendicularDistance + (wallSign * rotatedOffset);
    double actualPos = wallSign * (field_half_size - wallToCenter);

    if (resettingX) x_pos = actualPos; else y_pos = actualPos;
    telemetry::motionMark(resettingX ? "pose reset applied (X)"
                                     : "pose reset applied (Y)");
}

/*
 * resetPositionFront
 * Resets position using the front distance sensor.
 * - sensor: Front distance sensor
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */
void resetPositionFront() {
    resetPositionWithSensor(front_sensor, front_sensor_offsetX, front_sensor_offsetY, 0.0, field_half_size);
}

/*
 * resetPositionBack
 * Resets position using the back distance sensor.
 * Remember to only use these when perpendicular to the wall!
 * - sensor: Back distance sensor 
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */

void resetPositionBack() {
    resetPositionWithSensor(back_sensor, back_sensor_offsetX, back_sensor_offsetY, 180.0, field_half_size);
}
   

/*
 * resetPositionLeft
 * Resets position using the left distance sensor.
 * - sensor: Left distance sensor
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */
void resetPositionLeft() {
    resetPositionWithSensor(left_sensor, left_sensor_offsetX, left_sensor_offsetY, 270.0, field_half_size);
}

/*
 * resetPositionRight
 * Resets position using the right distance sensor.
 * - sensor: Right distance sensor
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */
void resetPositionRight() {
    resetPositionWithSensor(right_sensor, right_sensor_offsetX, right_sensor_offsetY, 90.0, field_half_size);
}

// ============================================================================
// TEMPLATE NOTE
// ============================================================================
// This file is intended as a template for VEX/V5 robotics teams.
// All functions and variables use clear, consistent naming conventions.
// Comments are concise and explain the intent of each section.
// Teams can adapt PID values, drive base geometry, and logic as needed for their robot.
