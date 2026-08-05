/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  driver.cpp                                                                */
/*                                                                            */
/*  The driver control period. This file does two things: spawn one thread     */
/*  per independent behavior, then loop forever driving the chassis off the    */
/*  sticks.                                                                   */
/*                                                                            */
/*  Everything a button does lives in a subsystem or in macros.cpp -- see the  */
/*  button map at the top of macros.h. Nothing in this file decides what a     */
/*  button means.                                                             */
/*                                                                            */
/*  WHY THREADS: each behavior needs to watch its own input and run its own    */
/*  timed sequence without blocking the others. A macro that raises the lift   */
/*  for a second must not stall the drive. They coordinate over the cascade    */
/*  subsystem's ownership protocol rather than by taking turns.                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "robot.h"
#include "macros.h"
#include "telemetry.h"
#include "subsystems/cascade.h"
#include "subsystems/chassis.h"
#include "subsystems/claw.h"
#include "subsystems/colorsort.h"
#include "subsystems/intake.h"

// Where the robot is assumed to be standing when driver control starts. Only
// matters for the odom readout on the debug screen during a driver practice
// run -- a real match seeds the pose in the auton instead.
static const double DRIVER_START_X = 0;
static const double DRIVER_START_Y = -48;
static const double DRIVER_START_HEADING = 0;

void runDriver() {
  claw::close();
  stopChassis(coast);

  // The driver steers; nothing should be fighting them to hold a heading.
  heading_correction = false;

  // Nothing resets the cascade encoders here any more: cascade.cpp now reads
  // them to cover the bottom few inches the lidar cannot see, and zeroing one
  // of the two motors mid-session would move its idea of where the floor is
  // until the lidar next sees the lift. The subsystem does not need them
  // zeroed -- it derives its own reference from the lidar.

  chassis::startTracking();  // no-op if pre-auton already started it

  // Seed the driver-start pose atomically through the odom loop (setPos) so it
  // cannot race the already-running tracker. setPos uses setRotation
  // internally, which is what getInertialHeading() and odometry read --
  // setHeading() would not reset it.
  setPos(DRIVER_START_X, DRIVER_START_Y, DRIVER_START_HEADING);

  cascade::start();  // PID worker; idle until a macro commands a move

  // Stream the lift's sensors to the console while debugging. No-op when
  // `debug` is false, so this is safe to leave in for a competition.
 // telemetry::startCascadeLog();

  // ===== One thread per behavior =====
  thread cascade_control = thread(cascade::manualControl);  // L1 / L2
  thread intake_control = thread(intake::manualControl);    // R1 / Y / Down
  thread claw_grab = thread(claw::grabControl);             // R2
  thread claw_move = thread(claw::positionControl);         // B

  thread wing_toggle = thread(macros::wingToggle);  // Left
  thread print_point = thread(macros::printPoint);  // X

  // Color sorting is wired up but left off, as it was in the original code.
  // Uncomment to run it; it drives the intake power that intake::manualControl
  // applies while an intake button is held.
  //
  // 
  // colorsort::start();

  // ===== Drive =====
  //
  // Split arcade off the left stick. chassis::controlNormalized() is the
  // alternative -- curvature-style, normalized so neither channel saturates --
  // and would run as its own thread instead of this call:
  //   thread drive = thread(chassis::controlNormalized);
  while (true) {
    chassis::arcadeTick();
    wait(10, msec);
  }
}
