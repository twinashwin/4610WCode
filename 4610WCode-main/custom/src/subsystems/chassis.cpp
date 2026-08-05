/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/chassis.cpp                                                    */
/*                                                                            */
/*  Driver-controlled driving and odometry startup. See                       */
/*  subsystems/chassis.h -- autonomous motion is the library's job, not     */
/*  this file's.                                                              */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "subsystems/chassis.h"
#include <cmath>

namespace chassis {

// Stick values are [-100, 100] and motors take [-12, 12] volts, so every stick
// reading is scaled by this to become a voltage.
static const double STICK_TO_VOLTS = 0.12;

// Stick counts below this are treated as zero, so a stick that does not quite
// re-center cannot creep the robot.
static const double STICK_DEADBAND = 10;

void startTracking() {
  // Each `static thread` initializes exactly once, so the first call wins and
  // every later call is a no-op -- only one tracker is ever running.
  if (using_horizontal_tracker && using_vertical_tracker) {
    static thread odom = thread(trackXYOdomWheel);
  } else if (using_horizontal_tracker) {
    static thread odom = thread(trackXOdomWheel);
  } else if (using_vertical_tracker) {
    static thread odom = thread(trackYOdomWheel);
  } else {
    static thread odom = thread(trackNoOdomWheel);
  }
}

void arcadeTick() {
  double forward = controller_1.Axis3.value() * STICK_TO_VOLTS;
  double turn = controller_1.Axis1.value() * STICK_TO_VOLTS;
  driveChassis(forward + turn, forward - turn);
}

void controlNormalized() {
  while (true) {
    double forward = deadband(controller_1.Axis3.value(), STICK_DEADBAND);
    double turn = deadband(controller_1.Axis1.value(), STICK_DEADBAND);

    // Scale both channels by their sum, then re-scale by whichever input is
    // larger. The result keeps the ratio between forward and turn while
    // capping the total at the dominant stick's magnitude, so neither side of
    // the drive saturates and steals authority from the other.
    double normal = fabs(turn) + fabs(forward);
    double forward_result = 0, turn_result = 0;
    if (normal != 0) {
      forward_result = forward / normal, turn_result = turn / normal;
      if (fabs(turn) > fabs(forward)) {
        forward_result *= fabs(turn);
        turn_result *= fabs(turn);
      } else {
        forward_result *= fabs(forward);
        turn_result *= fabs(forward);
      }
    }

    left_chassis.spin(fwd, (forward_result + turn_result) * STICK_TO_VOLTS, volt);
    right_chassis.spin(fwd, (forward_result - turn_result) * STICK_TO_VOLTS, volt);
    wait(10, msec);
  }
}

}  // namespace chassis
