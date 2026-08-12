#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <stdio.h>  // snprintf, for the wall-reset telemetry marks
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
double robot_vel_in_s = 0, robot_omega_deg_s = 0;
// Timestamp of the last velocity update, shared by all four trackers -- only one
// of them ever runs, so there is no contention.
static double prev_vel_t_msec = 0;

// Pose-override request, consumed by whichever track* odom loop is running.
// setPos() posts the target pose here instead of writing x_pos/y_pos/heading
// directly, so the running odom loop can apply the heading change and re-seed
// its own prev_* state in the same iteration. Doing it any other way lets the
// loop see a heading discontinuity and integrate a phantom position shift
// (the tracker offsets from center make a pure rotation look like translation).
bool odom_set_pending = false;
double odom_set_x = 0, odom_set_y = 0, odom_set_theta = 0;

// Pose-CORRECTION request, consumed by the same odom loops. A wall reset is not
// a setPos(): it nudges one axis and leaves the heading, the encoders and the
// velocity estimate alone, so it must NOT go through odom_set_pending -- that
// path re-seeds the trackers and zeroes the velocity, which is exactly the
// wrong thing to do to a move that is still running.
//
// It is posted as a DELTA rather than an absolute position on purpose. The
// reset spends a few milliseconds sampling; anything the odom loop integrates
// in that window is real motion, and an absolute write would throw it away.
// Adding an offset keeps it.
bool pose_fix_pending = false;
double pose_fix_dx = 0, pose_fix_dy = 0;

/*
 * applyPendingPoseFix
 * Called once per iteration by every tracker. Pure translation, so unlike the
 * odom_set_pending branch there is nothing to re-seed: a position offset does
 * not change any encoder or heading delta.
 */
static void applyPendingPoseFix() {
  if (!pose_fix_pending) return;
  x_pos += pose_fix_dx;
  y_pos += pose_fix_dy;
  pose_fix_dx = 0;
  pose_fix_dy = 0;
  pose_fix_pending = false;
}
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
// VELOCITY ESTIMATION
// ============================================================================
//
// Nothing in this project had a velocity before the path follower needed one,
// and the obvious source is not available: the drivetrain runs MIXED
// CARTRIDGES (the middle motor on each side is green and geared up, the outer
// two are blue), so left_chassis.velocity() is an average across two different
// scales and is simply wrong. The odometry loop, on the other hand, already
// computes the body-frame forward step and the heading step every tick for the
// pose -- the velocity is the same two numbers divided by time.
//
// Called once per tick by whichever track* loop is running, with the same
// deltas that were just integrated into x_pos/y_pos.

/*
 * updateVelocity
 * - delta_fwd_in: body-frame forward travel this tick, in inches. SIGNED --
 *   pass the local-Y component, not hypot(), or reversing reads as driving
 *   forward and the feedforward's sgn(v) term pushes kS the wrong way.
 * - delta_heading_rad: heading change this tick, radians, same sign convention
 *   as the inertial sensor (clockwise positive).
 */
static void updateVelocity(double delta_fwd_in, double delta_heading_rad) {
  double now_msec = Brain.timer(msec);
  double vel_dt = (now_msec - prev_vel_t_msec) / 1000.0;
  // A dt this small means the clock has not ticked between iterations; dividing
  // by it produces a meaningless spike that the filter then takes 30 ms to
  // forget. Skip the sample and let the next one cover both intervals.
  if (vel_dt <= 0.002) return;

  // Divide by the MEASURED interval rather than a nominal 10 ms. The dominant
  // error here is not encoder quantization -- a 0.088 degree rotation-sensor
  // count is 0.0016" on a 2.059" wheel, i.e. 0.16 in/s, which is nothing. It is
  // LOOP JITTER: this thread shares one core with the control loop, the
  // telemetry printer and the cascade PID, so a nominal 10 ms tick that
  // actually took 12 ms would report a speed 20% low.
  double raw_v = delta_fwd_in / vel_dt;
  double raw_w = radToDeg(delta_heading_rad) / vel_dt;

  // First-order IIR. At ~100 Hz, alpha = 0.30 is a time constant of about 28 ms
  // and a corner near 5.6 Hz -- well above anything a drivetrain this heavy can
  // actually do, and well below the jitter. It costs 28 ms of lag, about a
  // third of an inch at 12 in/s, which the path follower's feedback absorbs.
  // Do not raise it past ~0.5 (no filtering left) or drop it below ~0.15 (the
  // lag starts showing up as a kA fit that is too large).
  robot_vel_in_s += vel_filter_alpha * (raw_v - robot_vel_in_s);
  robot_omega_deg_s += vel_filter_alpha * (raw_w - robot_omega_deg_s);
  prev_vel_t_msec = now_msec;
}

/*
 * resetVelocity
 * Call from the odom_set_pending branch of every tracker. A setPos() moves the
 * pose discontinuously, so the deltas either side of it describe nothing the
 * robot did; carrying the old velocity across would leave the feedforward
 * commanding volts for a motion that is not happening.
 */
static void resetVelocity() {
  robot_vel_in_s = 0;
  robot_omega_deg_s = 0;
  prev_vel_t_msec = Brain.timer(msec);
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
void stallReset() {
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
bool stallCheck(double left_v, double right_v) {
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
 * - exit_radius: If > 0, stop once there are this many inches of the commanded
 *   distance left, instead of settling on it. 0 disables. Purely a termination
 *   criterion on travelled distance, so it means the same thing on both the
 *   PID branch and the flat-voltage !exit branch of the loop below -- and at 0
 *   it degenerates to exactly the `current_distance < distance_in` test the
 *   !exit branch has always used.
 */
void driveTo(double distance_in, double time_limit_msec, bool exit, double max_output, double exit_radius) {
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
    // Early hand-off. Both quantities are positive here -- distance_in was made
    // positive at the top and current_distance counts up the same way -- so the
    // remainder is a plain subtraction.
    if (exit_radius > 0 && distance_in - current_distance <= exit_radius) {
      exit_reason = "exit_radius";
      break;
    }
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
 * curveCircle
 * Drives a constant-radius circular arc, ending on a given field heading.
 *
 * The robot traces a circle whose center sits `center_radius` inches off to one
 * side. Both sides of the drive run the whole way at a fixed ratio -- the inner
 * wheel travels the shorter arc -- with the inertial correcting heading against
 * where along the arc the robot ought to be pointing by now. The arc LENGTH is
 * what the distance PID closes on, measured off the outer wheel; the heading is
 * a correction laid on top, exactly as in driveTo.
 *
 * - result_angle_deg: field heading to finish on, degrees, 0 = +Y, clockwise
 *   positive. NOT wrapped to +/-180: the arc sweeps in the direction implied by
 *   center_radius and dir, so an arc past a half circle is simply a further
 *   target. Ask for more than one full circle by passing a delta over 360.
 *   Asking for the heading already held is a no-op, not a lap.
 * - center_radius: inches from the center of the circle to the center of the
 *   robot. THE SIGN IS WHICH SIDE THE CENTER IS ON, not which way the robot
 *   turns: positive = center to the robot's right, negative = to its left. A
 *   robot REVERSING around a center on its right turns left.
 *   Below distance_between_wheels / 2 the inner wheel counter-rotates; at 0
 *   this degenerates into a point turn.
 * - dir: 1 drives forward around the circle, -1 backs around it.
 * - time_limit_msec: give up after this long.
 * - exit: true settles and holds at the end; false chains into the next
 *   movement without stopping (see the min_output / slew notes in driveTo).
 * - max_output: volts, the cap on the faster (outer) side.
 *
 * Tuned by distance_kp/ki/kd (the arc length) and heading_correction_kp/ki/kd
 * (staying on the circle). See docs/curve-circle.md.
 */
void curveCircle(double result_angle_deg, double center_radius, int dir, double time_limit_msec, bool exit, double max_output) {
  stopChassis(vex::brakeType::coast);
  is_turning = true;
  dir = dir >= 0 ? 1 : -1;

  // --- Arc geometry, all of it fixed for the whole movement -----------------
  //
  // Which way the heading runs takes BOTH inputs: backing around a right-hand
  // circle turns the robot left.
  int turn_sign = (center_radius > 0 ? 1 : -1) * dir;
  double start_angle = correct_angle;
  double sweep = result_angle_deg - start_angle;

  // Asking for the heading already held is a no-op. This has to be checked
  // BEFORE the unwrap below, which would otherwise read a zero delta as "sweep
  // round to here the long way" and drive a complete lap. It is also what keeps
  // out_arc away from zero, which would divide into the heading feedforward and
  // hand the drive NaN volts.
  if (fabs(sweep) < 0.5) {
    if (exit) {
      prev_left_output = 0;
      prev_right_output = 0;
      stopChassis(vex::hold);
    }
    correct_angle = result_angle_deg;
    is_turning = false;
    return;
  }

  // Unwrap into the commanded rotation direction rather than calling
  // normalizeTarget(), which clamps to +/-180 and would make every arc past a
  // half circle unreachable. A delta already over 360 is left alone -- that is
  // a caller explicitly asking for a multi-turn arc.
  if (fabs(sweep) <= 360.0) {
    sweep = fmod(sweep, 360.0);
    if (sweep * turn_sign <= 0) sweep += 360.0 * turn_sign;
  }

  // SIGNED inner radius. Taking fabs() here -- as this function used to -- is
  // wrong inside half a track width, where the inner wheel has to counter-
  // rotate to hold the circle: a positive ratio drives both sides the same way
  // and the robot leaves the arc. Working from the two radii rather than the
  // two arc lengths also keeps the ratio defined at any sweep.
  double out_radius = fabs(center_radius) + distance_between_wheels / 2;
  double in_radius = fabs(center_radius) - distance_between_wheels / 2;
  double ratio = in_radius / out_radius;  // in (-1, 1]
  double out_arc = out_radius * fabs(sweep) * M_PI / 180.0;

  // The outer wheel is the one on the far side from the circle's center,
  // whichever way round the robot is travelling.
  bool left_is_outer = center_radius > 0;
  double start_left = getLeftRotationDegree(), start_right = getRightRotationDegree();

  // --- Slew and chaining, same derivation as driveTo ------------------------
  double max_slew_fwd = dir > 0 ? max_slew_accel_fwd : max_slew_decel_rev;
  double max_slew_rev = dir > 0 ? max_slew_decel_fwd : max_slew_accel_rev;
  bool min_speed = false;
  if(!exit) {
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

  // --- PIDs, configured as driveTo's pair -----------------------------------
  PID pid_arc = PID(distance_kp, distance_ki, distance_kd);
  PID pid_turn = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  pid_arc.setTarget(out_arc);
  // 3, not 0: 0 in this PID means "do not clamp the integral" rather than "no
  // integral", and distance_ki is not zero. Same note as in moveToPoint.
  pid_arc.setIntegralMax(3);
  pid_arc.setIntegralRange(3);
  pid_arc.setSmallBigErrorTolerance(0.5, 1.5);
  pid_arc.setSmallBigErrorDuration(50, 500);
  pid_arc.setDerivativeTolerance(5);

  pid_turn.setTarget(normalizeTarget(start_angle));
  pid_turn.setIntegralMax(0);
  pid_turn.setIntegralRange(1);
  pid_turn.setSmallBigErrorTolerance(0, 0);
  pid_turn.setSmallBigErrorDuration(0, 0);
  pid_turn.setDerivativeTolerance(0);
  pid_turn.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0;
  double outer_travel = 0, head_target = start_angle;
  const char* exit_reason = nullptr;  // set by whichever break fires
  stallReset();

  // Where a perfect arc would finish, so the log can report the miss the same
  // way it does for point moves. Headings are clockwise-positive off +Y, so the
  // robot's right-hand unit vector is (cos h, -sin h), and carrying the start
  // point round the center by the sweep is a clockwise rotation.
  double center_x = x_pos + center_radius * cos(degToRad(start_angle));
  double center_y = y_pos - center_radius * sin(degToRad(start_angle));
  double sweep_rad = degToRad(sweep);
  double end_x = center_x + (x_pos - center_x) * cos(sweep_rad) + (y_pos - center_y) * sin(sweep_rad);
  double end_y = center_y - (x_pos - center_x) * sin(sweep_rad) + (y_pos - center_y) * cos(sweep_rad);
  telemetry::motionBegin("curveCircle", end_x, end_y, start_angle + sweep, true,
                         dir, max_output, time_limit_msec);

  // Main control loop. One loop for all four cases: the only things that ever
  // differed between them were which encoder reads the outer wheel and which
  // test ends the movement, and both are now values rather than branches.
  while (Brain.timer(msec) - start_time <= time_limit_msec) {
    // SIGNED travel, flipped by dir so it counts up either way round. Taking
    // fabs() per side would let a pure rotation read as progress along the arc
    // -- see the longer note in driveTo.
    double outer_now = left_is_outer ? getLeftRotationDegree() - start_left
                                     : getRightRotationDegree() - start_right;
    outer_travel = (outer_now / 360.0) * wheel_distance_in * dir;

    // A chained arc hands over on distance, a settling one on PID arrival.
    if (exit ? pid_arc.targetArrived() : outer_travel >= out_arc) {
      exit_reason = exit ? "arrived" : "distance";
      break;
    }

    // Heading feedforward: how far round the circle the outer wheel says we
    // are, mapped onto the sweep. Clamped so a wheel that runs past the target
    // cannot drag the heading target past the end of the arc with it.
    double frac = fmin(fmax(outer_travel / out_arc, 0.0), 1.0);
    head_target = start_angle + frac * sweep;
    pid_turn.setTarget(normalizeTarget(head_target));

    double outer_output = pid_arc.update(outer_travel) * dir;
    double inner_output = outer_output * ratio;
    double logged_out = outer_output;  // what the arc PID asked for, pre-clamp
    left_output = left_is_outer ? outer_output : inner_output;
    right_output = left_is_outer ? inner_output : outer_output;

    correction_output = pid_turn.update(getInertialHeading());

    // Minimum Output Check. Only meaningful while both sides pull the same
    // way: inside half a track width the inner side is counter-rotating, and
    // scaleToMin() scaling one side off the other's sign would flip the outer
    // wheel round.
    if(min_speed && ratio > 0) {
      scaleToMin(left_output, right_output, min_output);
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

    telemetry::motionTick(out_arc - outer_travel, logged_out, head_target,
                          correction_output, left_output, right_output);
    driveChassis(left_output, right_output);
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(10, msec);
  }
  if(!exit_reason) exit_reason = "timeout";
  if(exit) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold);
  }
  telemetry::motionEnd(exit_reason, exit);
  // The commanded end heading, unnormalized -- as turnToAngle leaves it.
  // normalizeTarget() rewraps it against the inertial on next use.
  correct_angle = start_angle + sweep;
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
      resetVelocity();
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    applyPendingPoseFix();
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

    updateVelocity(delta_local_y_in, delta_heading_rad);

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
      resetVelocity();
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    applyPendingPoseFix();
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

    updateVelocity(delta_local_y_in, delta_heading_rad);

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
      resetVelocity();
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    applyPendingPoseFix();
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

    updateVelocity(delta_local_y_in, delta_heading_rad);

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
      resetVelocity();
      odom_set_pending = false;
      wait(10, msec);
      continue;
    }
    applyPendingPoseFix();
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

    updateVelocity(delta_local_y_in, delta_heading_rad);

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
 * - exit_radius: If > 0, stop as soon as the robot is within this many inches
 *   of the target, from ANY direction. 0 disables. Distinct from the local
 *   `exittolerance` below, which shifts the perpendicular plane and so is an
 *   along-track offset that can only fire once the robot has driven far enough
 *   forward; this one is a plain radius.
 */
void moveToPoint(double x, double y, int dir, double time_limit_msec, bool exit, double max_output, bool overturn, double exit_radius) {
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
    // One hypot per tick instead of the five this loop used to take -- the pose
    // does not change inside an iteration, so they were all the same number.
    double dist_to_target = hypot(x - x_pos, y - y_pos);
    // Early hand-off, checked before anything else so a move already inside the
    // radius commands nothing at all.
    if(exit_radius > 0 && dist_to_target <= exit_radius) {
      exit_reason = "exit_radius";
      break;
    }
    // Continuously update targets as robot moves
    if(dist_to_target > close_radius) {
      head_target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
      pid_heading.setTarget(head_target);
    }
    pid_distance.setTarget(dist_to_target);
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
    if(perpendicular_line && !prev_perpendicular_line && dist_to_target < cross_check_radius) {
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
    telemetry::motionTick(dist_to_target, logged_out, head_target,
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
 * - exit_radius: If > 0, stop as soon as the robot is within this many inches
 *   of the target, from ANY direction. 0 disables. Independent of the
 *   `arrive_radius` below, which is the final-heading phase's settling
 *   tolerance and only applies once that phase has been entered.
 */
void boomerang(double x, double y, int dir, double a, double dlead, double time_limit_msec, bool exit, double max_output, bool overturn, double slow_dist, double slow_output, double exit_radius) {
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
    // Early hand-off, ungated -- unlike arrive_radius this applies in every
    // heading phase.
    if(exit_radius > 0 && hypotenuse <= exit_radius) {
      exit_reason = "exit_radius";
      // Deliberately NOT reached_target. A move that stops 6 inches out
      // mid-curve is nowhere near heading `a`, and setting reached_target would
      // make the tail below write correct_angle = a -- handing the next driveTo
      // a heading the robot is tens of degrees away from.
      break;
    }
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

// Rejection reporting. Every gate below leaves through here, so a rejected
// reset is never silent: returning quietly leaves the pose at whatever
// setPos() guessed and nothing in the log distinguishes that from a reset that
// ran and agreed -- which is how a start position ends up inches out with every
// move after it inheriting the error.
static bool rejectReset(const char* why) {
  char buf[160];
  snprintf(buf, sizeof(buf), "POSE RESET REJECTED (%s)", why);
  telemetry::motionMark(buf);
  return false;
}

/*
 * medianOf
 * Median of the first n entries of v, in place. n is small and bounded, so the
 * insertion sort is the cheap answer.
 */
static double medianOf(double* v, int n) {
  for (int i = 1; i < n; i++) {
    double key = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  return (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

/*
 * resetPositionWithSensor
 * Snaps ONE axis of the odometry pose off a field wall. X or Y, never both --
 * one range to one flat wall constrains the robot's distance from that wall and
 * nothing else, and it says nothing at all about heading.
 *
 * The robot does NOT have to be square to the wall. Three things make an angled
 * reset work, and all three matter:
 *
 *   1. WHICH WALL. The beam is ray-cast from the sensor's estimated field
 *      position, and the wall it actually reaches is the wall used. Bucketing
 *      the heading into 90 degree quadrants -- the obvious version -- picks the
 *      wall the sensor points *toward*, which near a corner is not the wall the
 *      beam *hits*. The ray-cast also knows where along the wall the beam
 *      lands, which is what makes the corner check possible.
 *
 *   2. CONE, NOT RAY. A ToF sensor lights a cone and reports the nearest strong
 *      return in it, so while the incidence angle is inside the cone half-angle
 *      the reading already IS the perpendicular distance. Only past that does
 *      it stretch, as 1/cos(incidence - half_angle). See
 *      wall_reset_cone_half_angle_deg in tuning.cpp; set it to 0 for the naive
 *      reading*cos(incidence) model.
 *
 *   3. KNOWING WHEN TO REFUSE. Angle costs signal and multiplies error, and a
 *      distance sensor cannot tell a wall from a robot parked against one. Each
 *      gate in tuning.cpp's wall-reset block throws out a reading the geometry
 *      cannot vouch for; the pose then stays on odometry, which is the safe
 *      answer. `motion_log` prints every rejection with its numbers.
 *
 * The ray-cast and the corner check read the current pose estimate -- the same
 * estimate being corrected. That is fine for choosing a wall (an error big
 * enough to change the answer is an error big enough to fail
 * wall_reset_max_correction_in) but it is why the corner margin wants to be
 * comfortably larger than the pose error you actually expect.
 *
 * - sensor: distance sensor to read
 * - s_x, s_y: where it sits relative to robot center, inches. X: + = right.
 *   Y: + = toward the front.
 * - sensor_angle_offset: which way it points relative to the robot's front, in
 *   degrees (0 = front, 90 = right, 180 = back, 270 = left)
 * - field_half_size: center to wall, inches
 *
 * Returns true only if the pose was actually corrected.
 *
 ** - IMPORTANT NOTE FOR THE USER - **
 * - DO NOT CALL THIS FUNCTION DIRECTLY, use the specific direction functions below instead.
 */
bool resetPositionWithSensor(vex::distance& sensor, double s_x, double s_y, double sensor_angle_offset, double field_half_size) {
  char buf[160];

  // ---- Gate 1: hold still -------------------------------------------------
  // The range, the heading and the pose are read over a few milliseconds. While
  // the robot moves they describe three different instants and the reset
  // quietly absorbs the difference.
  //
  // Wait for the robot to settle rather than refusing outright: these are
  // almost always called the instant a move ends, and the velocity estimate is
  // filtered, so it trails the real stop by a few ticks. Free when the robot is
  // already still.
  double settle_start = Brain.timer(msec);
  while (Brain.timer(msec) - settle_start < wall_reset_settle_msec) {
    bool fast = wall_reset_max_speed_in_s > 0 && fabs(robot_vel_in_s) > wall_reset_max_speed_in_s;
    bool spinning = wall_reset_max_omega_deg_s > 0 && fabs(robot_omega_deg_s) > wall_reset_max_omega_deg_s;
    if (!fast && !spinning) break;
    wait(10, msec);
  }
  if (wall_reset_max_speed_in_s > 0 && fabs(robot_vel_in_s) > wall_reset_max_speed_in_s) {
    snprintf(buf, sizeof(buf), "moving, %.1f in/s", fabs(robot_vel_in_s));
    return rejectReset(buf);
  }
  if (wall_reset_max_omega_deg_s > 0 && fabs(robot_omega_deg_s) > wall_reset_max_omega_deg_s) {
    snprintf(buf, sizeof(buf), "turning, %.0f deg/s", fabs(robot_omega_deg_s));
    return rejectReset(buf);
  }

  // ---- Gate 2: a reading we can stand behind ------------------------------
  // The median survives a single dropout; the spread catches the robot still
  // rocking on its wheels, or a beam grazing an edge and flicking between the
  // near object and the wall behind it.
  int n_want = wall_reset_samples;
  if (n_want < 1) n_want = 1;
  if (n_want > 21) n_want = 21;
  double samples[21];
  int n_got = 0;
  for (int i = 0; i < n_want; i++) {
    if (i) wait(10, msec);
    if (!sensor.isObjectDetected()) continue;
    double r = sensor.objectDistance(inches);
    if (r <= 0 || r > wall_reset_max_range_in) continue;
    if (wall_reset_min_signal > 0 && sensor.objectRawSize() < wall_reset_min_signal) continue;
    samples[n_got++] = r;
  }
  if (n_got < (n_want + 1) / 2) {
    snprintf(buf, sizeof(buf), "only %d/%d readings usable", n_got, n_want);
    return rejectReset(buf);
  }
  double spread = samples[0], lo = samples[0];
  for (int i = 1; i < n_got; i++) {
    if (samples[i] > spread) spread = samples[i];
    if (samples[i] < lo) lo = samples[i];
  }
  spread -= lo;
  if (wall_reset_max_spread_in > 0 && spread > wall_reset_max_spread_in) {
    snprintf(buf, sizeof(buf), "readings spread %.2f in", spread);
    return rejectReset(buf);
  }
  double reading = medianOf(samples, n_got);

  // ---- Where the sensor is, and where it is looking -----------------------
  // Field frame: heading is CLOCKWISE from +Y, so a unit vector at heading h is
  // (sin h, cos h), matching the rest of this file.
  double theta_rad = degToRad(getInertialHeading());
  double off_x = (s_x * cos(theta_rad)) + (s_y * sin(theta_rad));
  double off_y = (-s_x * sin(theta_rad)) + (s_y * cos(theta_rad));
  double sensor_x = x_pos + off_x;
  double sensor_y = y_pos + off_y;

  double beam_rad = degToRad(getInertialHeading() + sensor_angle_offset);
  double dir_x = sin(beam_rad), dir_y = cos(beam_rad);

  // ---- Gate 3: ray-cast to find the wall the beam actually reaches --------
  // Walls in order N(+Y), E(+X), S(-Y), W(-X), each by its OUTWARD normal.
  const double wall_nx[4] = {0, 1, 0, -1};
  const double wall_ny[4] = {1, 0, -1, 0};
  const char* wall_name[4] = {"N", "E", "S", "W"};
  // The beam hits the NEAREST wall it is pointed at; that one is the answer or
  // there is no answer. A wall that fails the corner check must not hand the
  // reset off to the wall behind it -- the beam never gets that far.
  int hit_wall = -1;
  double hit_t = 0, hit_approach = 0;

  for (int w = 0; w < 4; w++) {
    double approach = dir_x * wall_nx[w] + dir_y * wall_ny[w];  // = cos(incidence)
    if (approach <= 1e-6) continue;                             // pointing away
    double gap = field_half_size - (sensor_x * wall_nx[w] + sensor_y * wall_ny[w]);
    if (gap <= 0) continue;                                     // already past it
    double t = gap / approach;
    if (hit_wall >= 0 && t >= hit_t) continue;                  // a nearer wall wins
    hit_wall = w;
    hit_t = t;
    hit_approach = approach;
  }

  if (hit_wall < 0) return rejectReset("beam finds no wall");

  // Where along the wall the beam lands. At an angle this walks a long way
  // sideways, and near the end of the wall the beam slips into the corner and
  // ranges on the adjoining one instead -- plausible-looking and completely
  // wrong.
  double along = (wall_nx[hit_wall] != 0) ? (sensor_y + hit_t * dir_y)
                                          : (sensor_x + hit_t * dir_x);
  if (fabs(along) > field_half_size - wall_reset_corner_margin_in) {
    snprintf(buf, sizeof(buf), "beam lands %.1f in along the %s wall, too near a corner",
             along, wall_name[hit_wall]);
    return rejectReset(buf);
  }

  double hit_incidence_deg = radToDeg(acos(hit_approach > 1.0 ? 1.0 : hit_approach));

  // ---- Gate 4: incidence ---------------------------------------------------
  // Past roughly 40 degrees the return off a smooth wall goes specular and the
  // 1/cos stretch is steep enough that a couple of degrees of inertial drift is
  // worth an inch of pose.
  if (hit_incidence_deg > wall_reset_max_incidence_deg) {
    snprintf(buf, sizeof(buf), "incidence %.0f deg > %.0f", hit_incidence_deg,
             wall_reset_max_incidence_deg);
    return rejectReset(buf);
  }

  // ---- The correction itself ----------------------------------------------
  // Cone model: the nearest return inside the cone is the one the sensor
  // reports, so the effective off-normal angle is the incidence less the cone
  // half-angle, floored at zero.
  double effective_deg = hit_incidence_deg - wall_reset_cone_half_angle_deg;
  if (effective_deg < 0) effective_deg = 0;
  double perpendicular = reading * cos(degToRad(effective_deg));

  // The sensor's coordinate along the wall's outward normal is field_half_size
  // minus its perpendicular distance; back the mounting offset out of that to
  // get robot center.
  bool resetting_x = (wall_nx[hit_wall] != 0);
  double wall_sign = resetting_x ? wall_nx[hit_wall] : wall_ny[hit_wall];
  double new_pos = wall_sign * (field_half_size - perpendicular)
                   - (resetting_x ? off_x : off_y);

  // ---- Gate 5: does the answer make sense? --------------------------------
  double old_pos = resetting_x ? x_pos : y_pos;
  double correction = new_pos - old_pos;
  if (fabs(new_pos) > field_half_size) {
    snprintf(buf, sizeof(buf), "%c=%.1f is off the field", resetting_x ? 'X' : 'Y', new_pos);
    return rejectReset(buf);
  }
  if (wall_reset_max_correction_in > 0 && fabs(correction) > wall_reset_max_correction_in) {
    // Most likely the beam found a robot, a goal or a stack rather than the
    // wall. Trusting it would be worse than keeping the odometry.
    snprintf(buf, sizeof(buf), "%c off by %.1f in, expected %.1f in of wall, read %.1f",
             resetting_x ? 'X' : 'Y', correction, hit_t, reading);
    return rejectReset(buf);
  }

  // ---- Apply, through the odom loop ---------------------------------------
  // As a delta, so anything the tracker integrates between here and the loop
  // picking it up survives. Falls back to a direct write if no tracker is
  // running, mirroring setPos().
  pose_fix_dx = resetting_x ? correction : 0;
  pose_fix_dy = resetting_x ? 0 : correction;
  pose_fix_pending = true;
  double start = Brain.timer(msec);
  while (pose_fix_pending && Brain.timer(msec) - start < 60) {
    wait(5, msec);
  }
  if (pose_fix_pending) {
    if (resetting_x) x_pos += pose_fix_dx; else y_pos += pose_fix_dy;
    pose_fix_dx = 0;
    pose_fix_dy = 0;
    pose_fix_pending = false;
  }

  snprintf(buf, sizeof(buf), "pose reset applied (%c %+.2f in, %s wall, %.0f deg, read %.2f)",
           resetting_x ? 'X' : 'Y', correction, wall_name[hit_wall],
           hit_incidence_deg, reading);
  telemetry::motionMark(buf);
  return true;
}

/*
 * resetPositionFront
 * Resets position using the front distance sensor.
 * - sensor: Front distance sensor
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */
bool resetPositionFront() {
    return resetPositionWithSensor(front_sensor, front_sensor_offsetX, front_sensor_offsetY, 0.0, field_half_size);
}

/*
 * resetPositionBack
 * Resets position using the back distance sensor.
 * Remember to only use these when perpendicular to the wall!
 * - sensor: Back distance sensor 
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */

bool resetPositionBack() {
    return resetPositionWithSensor(back_sensor, back_sensor_offsetX, back_sensor_offsetY, 180.0, field_half_size);
}
   

/*
 * resetPositionLeft
 * Resets position using the left distance sensor.
 * - sensor: Left distance sensor
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */
bool resetPositionLeft() {
    return resetPositionWithSensor(left_sensor, left_sensor_offsetX, left_sensor_offsetY, 270.0, field_half_size);
}

/*
 * resetPositionRight
 * Resets position using the right distance sensor.
 * - sensor: Right distance sensor
 * - sensor_offset: Distance offset of the sensor from robot center (in inches)
 * - field_half_size: Half the field dimension (distance from center to wall, in inches)
 */
bool resetPositionRight() {
    return resetPositionWithSensor(right_sensor, right_sensor_offsetX, right_sensor_offsetY, 90.0, field_half_size);
}

// ============================================================================
// TEMPLATE NOTE
// ============================================================================
// This file is intended as a template for VEX/V5 robotics teams.
// All functions and variables use clear, consistent naming conventions.
// Comments are concise and explain the intent of each section.
// Teams can adapt PID values, drive base geometry, and logic as needed for their robot.
