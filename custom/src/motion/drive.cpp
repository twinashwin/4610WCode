/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/drive.cpp                                                          */
/*                                                                            */
/*  driveTo() -- drive a straight line for a commanded distance, measured off  */
/*  the drive encoders, with the inertial holding the heading.                 */
/*                                                                            */
/*  The only movement in this library that does NOT steer by odometry. It is   */
/*  the right tool when you want "go forward 12 inches from wherever I am"     */
/*  rather than "go to this coordinate" -- and it is what the toggle-mech hits */
/*  at the top of most autons use, because it does not care that the pose is   */
/*  wrong yet. (Those hits trip the toggle; they are not a pose correction.)   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "pid.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "telemetry.h"
#include <cmath>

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
  int drive_direction = distance_in > 0 ? 1 : -1;

  double max_slew_fwd, max_slew_rev;
  bool min_speed;
  motion::resolveSlew(drive_direction, exit, max_slew_fwd, max_slew_rev, min_speed);

  distance_in = distance_in * drive_direction;
  PID pid_distance = PID(distance_kp, distance_ki, distance_kd);
  PID pid_heading = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  // Configure PID controllers
  pid_distance.setTarget(distance_in);
  pid_distance.setIntegralMax(drive_integral_max_volts);
  // Only integrate inside the last few inches. The integral exists here to break
  // static friction when the proportional term has decayed below what it takes
  // to move a stopped robot; letting it wind up over a whole long drive would
  // turn it into overshoot instead.
  pid_distance.setIntegralRange(drive_integral_range_in);
  pid_distance.setSmallBigErrorTolerance(drive_tolerance_in,
                                         drive_tolerance_in * drive_big_tolerance_scale);
  pid_distance.setSmallBigErrorDuration(drive_small_settle_msec, drive_big_settle_msec);
  pid_distance.setSettleRate(drive_settle_rate_in_s);

  pid_heading.setTarget(normalizeTarget(correct_angle));
  pid_heading.setIntegralMax(0);
  pid_heading.setIntegralRange(heading_integral_range_deg);
  pid_heading.setSmallBigErrorTolerance(0, 0);
  pid_heading.setSmallBigErrorDuration(0, 0);
  pid_heading.setSettleRate(0);
  pid_heading.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0;
  double current_distance = 0, current_angle = 0;
  double head_target = normalizeTarget(correct_angle);
  const char* exit_reason = nullptr;  // set by whichever break fires
  stallReset();
  motion::stopWhenBegin();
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
    // stopNextMoveWhen()'s condition, e.g. claw::grabOnSight() seeing a piece.
    if (motion::stopWhenCheck()) {
      exit_reason = "stop_when";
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
      // A chained drive runs flat out and lets the NEXT movement do the
      // settling; the distance PID's output is ignored, and only the exit test
      // at the top of the loop ends it.
      left_output = chain_drive_volts * drive_direction;
      right_output = chain_drive_volts * drive_direction;
    }

    left_output += correction_output;
    right_output -= correction_output;

    // Max Output Check
    scaleToMax(left_output, right_output, max_output);

    // Max Acceleration/Deceleration Check
    motion::applySlew(left_output, right_output, max_slew_fwd, max_slew_rev);

    telemetry::motionTick(distance_in - current_distance, logged_out,
                          head_target, correction_output, left_output,
                          right_output);
    driveChassis(left_output, right_output);
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(motion_tick_msec, msec);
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
  motion::stopWhenEnd();
  is_turning = false;
}
