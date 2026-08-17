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
#include "motion/mcl.h"
#include "robot.h"
#include "macros.h"
#include "telemetry.h"
#include "subsystems/cascade.h"
#include "subsystems/chassis.h"
#include "subsystems/claw.h"
#include "subsystems/colorsort.h"
#include "subsystems/intake.h"

void runDriver() {
  claw::close();
  stopChassis(coast);

  // MCL is a skills-auton tool. Field control can cut an auton off before its
  // own setEnabled(false) runs, so make sure it is off here.
  mcl::setEnabled(false);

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
  setPos(driver_start_x, driver_start_y, driver_start_heading);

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

  // Color sorting. Not a button behavior of its own -- it watches the optical
  // sensor and drives the intake power that intake::manualControl() applies
  // while an intake button is held, so it has to be running for R1 and Y to do
  // anything more than spin the roller.
  //
  // Turn colorsort_log off in config/tuning.cpp before a competition; it is on
  // by default while the sorter is being tuned.
  colorsort::start();

  // ===== Drive =====
  //
  // Normalized drive off the left stick: deadbanded, and scaled so forward and
  // turn together never exceed the larger of the two sticks.
  //
  // This replaced chassis::arcadeTick(), which had neither. Without the
  // deadband, stick drift commands the drive continuously; without the
  // normalization, full forward plus full turn asks for 24 V and 0 V, the
  // motors clamp that to 12 and 0, and the robot turns much harder than the
  // driver asked -- but only at speed, which is the worst place to find out.
  //
  // arcadeTick() is still there if the driver prefers it; swap the call.
  // chassis::controlNormalized() is the same thing as its own thread, if this
  // loop ever needs to do something else as well.
  while (true) {
    chassis::normalizedTick();
    wait(10, msec);
  }
}
