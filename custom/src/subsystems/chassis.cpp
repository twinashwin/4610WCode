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

// NO FLIPS: stick up drives the auton's forward (config/devices.cpp), and
// stick right turns right -- clockwise from above, the same way turnToAngle()
// to a larger angle does. Checked on the robot 2026-11-08. A driver-only
// direction change belongs here, not in devices.cpp, which the autons share.
void arcadeTick() {
  double forward = controller_1.Axis3.value() * driver_stick_to_volts;
  double turn = controller_1.Axis1.value() * driver_stick_to_volts;
  driveChassis(forward + turn, forward - turn);
}

void normalizedTick() {
  double forward = deadband(controller_1.Axis3.value(), driver_stick_deadband);
  double turn = deadband(controller_1.Axis1.value(), driver_stick_deadband);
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

  driveChassis((forward_result + turn_result) * driver_stick_to_volts,
               (forward_result - turn_result) * driver_stick_to_volts);
}

void controlNormalized() {
  while (true) {
    normalizedTick();
    wait(10, msec);
  }
}

}  // namespace chassis
