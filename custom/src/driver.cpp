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
#include "subsystems/cascade.h"
#include "subsystems/colorsort.h"
#include "subsystems/chassis.h"
#include "subsystems/hood.h"

// Where the robot is assumed to be standing when driver control starts. Only
// matters for the odom readout on the debug screen during a driver practice
// run -- a real match seeds the pose in the auton instead.
static const double DRIVER_START_X = 0;
static const double DRIVER_START_Y = -48;
static const double DRIVER_START_HEADING = 0;

void runDriver() {
  claw_piston.set(false);
  stopChassis(coast);

  // The driver steers; nothing should be fighting them to hold a heading.
  heading_correction = false;
  left_cascade.resetPosition();

  chassis::startTracking();  // no-op if pre-auton already started it

  // Seed the driver-start pose atomically through the odom loop (setPos) so it
  // cannot race the already-running tracker. setPos uses setRotation
  // internally, which is what getInertialHeading() and odometry read --
  // setHeading() would not reset it.
  setPos(DRIVER_START_X, DRIVER_START_Y, DRIVER_START_HEADING);

  cascade::start();  // PID worker; idle until a macro commands a move

  // ===== One thread per behavior =====
  thread cascade_control = thread(cascade::manualControl);
  thread hood_control = thread(hood::manage);

  thread cup_up = thread(macros::cupUp);
  thread toggle_toggle = thread(macros::toggleToggle);
  thread claw_toggle = thread(macros::clawToggle);
  thread grab_point = thread(macros::changeGrabPoint);
  thread flip_cup = thread(macros::flipCup);
  thread flip_pin_cup = thread(macros::flipPinCup);
  thread print_point = thread(macros::printPoint);

  // Color sorting is wired up but left off, as it was in the original code.
  // Uncomment to run it; it drives the intake power that cascade::manualControl
  // applies while R1 is held.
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
