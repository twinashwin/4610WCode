/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/chassis-io.cpp                                                     */
/*                                                                            */
/*  The bottom layer of the motion library: commanding the drive motors,       */
/*  reading their encoders and the inertial, and the output shaping every      */
/*  movement runs its command through on the way out.                          */
/*                                                                            */
/*  Nothing here closes a loop or knows what a movement is. The motion         */
/*  primitives live in drive.cpp / turn.cpp / curve.cpp / point.cpp.           */
/*                                                                            */
/*  Public API: include/motor-control.h. Shared internals: motion/internal.h.  */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "motor-control.h"
#include "motion/internal.h"
#include <cmath>

// ============================================================================
// SHARED MOTION STATE (DO NOT CHANGE)
// ============================================================================

// True while a motion function owns the chassis. correctHeading() reads it to
// stay off the motors while a movement is running.
bool is_turning = false;

// Last volts commanded to each side, carried ACROSS motion calls -- that
// persistence is what lets an exit = false hand-off slew smoothly into the next
// move instead of restarting from zero. See motion::applySlew().
double prev_left_output = 0, prev_right_output = 0;

// The heading every movement steers against, in degrees. Each movement writes
// where it believes it finished; the next one picks it up.
double correct_angle = 0;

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
 * Returns the current inertial sensor heading in degrees.
 * 0 = +Y, 90 = +X, increasing clockwise. Reads .rotation(), a free-running
 * accumulator, NOT .heading() -- so it does not wrap at 360, and setHeading()
 * will not reset it.
 */
double getInertialHeading() {
  // Get inertial sensor rotation in degrees
  return inertial_sensor.rotation(degrees);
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
 * Normalizes an angle so the robot reaches it by turning one way.
 * - angle: The target angle to normalize.
 * - direction: right lands it within [heading, heading + 360), left within
 *   (heading - 360, heading], each widened by turn_tolerance_deg so a robot
 *   already on the target does not spin a full circle to get back to it.
 */
double normalizeTarget(double angle, vex::turnType direction) {
  double heading = getInertialHeading();
  if (direction == vex::turnType::right) {
    while (angle < heading - turn_tolerance_deg) angle += 360;
    while (angle >= heading - turn_tolerance_deg + 360) angle -= 360;
  } else {
    while (angle > heading + turn_tolerance_deg) angle -= 360;
    while (angle <= heading + turn_tolerance_deg - 360) angle += 360;
  }
  return angle;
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

namespace motion {

// ============================================================================
// SLEW AND CHAINING
// ============================================================================
//
// This block used to be copy-pasted verbatim into driveTo, curveCircle,
// moveToPoint and boomerang, with a fifth partial copy in path/ramsete.cpp.
// See motion/internal.h for what it decides and why.

void resolveSlew(int dir, bool exit, double& max_slew_fwd, double& max_slew_rev,
                 bool& min_speed) {
  max_slew_fwd = dir > 0 ? max_slew_accel_fwd : max_slew_decel_rev;
  max_slew_rev = dir > 0 ? max_slew_decel_fwd : max_slew_accel_rev;
  min_speed = false;
  if (exit) return;

  // Chaining. Each branch removes the slew limit at whichever end of the move
  // does NOT involve a direction change -- there is nothing to be gentle about
  // if the wheels are not reversing there.
  if (!dir_change_start && dir_change_end) {
    max_slew_fwd = dir > 0 ? slew_unlimited : max_slew_decel_rev;
    max_slew_rev = dir > 0 ? max_slew_decel_fwd : slew_unlimited;
  }
  if (dir_change_start && !dir_change_end) {
    max_slew_fwd = dir > 0 ? max_slew_accel_fwd : slew_unlimited;
    max_slew_rev = dir > 0 ? slew_unlimited : max_slew_accel_rev;
    min_speed = true;
  }
  if (!dir_change_start && !dir_change_end) {
    max_slew_fwd = slew_unlimited;
    max_slew_rev = slew_unlimited;
    min_speed = true;
  }
}

void applySlew(double& left_output, double& right_output, double max_slew_fwd,
               double max_slew_rev) {
  if (prev_left_output - left_output > max_slew_rev) {
    left_output = prev_left_output - max_slew_rev;
  }
  if (prev_right_output - right_output > max_slew_rev) {
    right_output = prev_right_output - max_slew_rev;
  }
  if (left_output - prev_left_output > max_slew_fwd) {
    left_output = prev_left_output + max_slew_fwd;
  }
  if (right_output - prev_right_output > max_slew_fwd) {
    right_output = prev_right_output + max_slew_fwd;
  }
  prev_left_output = left_output;
  prev_right_output = right_output;
}

}  // namespace motion
