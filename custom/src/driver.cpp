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
/*  and claw subsystems' ownership protocols rather than by taking turns.      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "motion/mcl.h"
#include "robot.h"
#include "macros.h"
#include "subsystems/cascade.h"
#include "subsystems/chassis.h"
#include "subsystems/claw.h"

// The moment the claw lidar sees a pin inside, lift the cascade 5 in from
// wherever it is, so the pin clears the floor. The rollers keep spinning for
// the 0.5 s wait (claw_cup_close_delay_msec), then stop and coast. Doesn't wait -- the lift moves in the background. Pressing L1 / L2
// takes over the lift at any time.
static void liftAfterPin() {
  cascade::moveTo(cascade::height() + 5, 1500);
}

void runDriver() {
  stopChassis(coast);

  // MCL is a skills-auton tool. Field control can cut an auton off before its
  // own setEnabled(false) runs, so make sure it is off here.
  mcl::setEnabled(false);

  // The driver steers; nothing should be fighting them to hold a heading.
  heading_correction = false;

  // Nothing re-zeroes the lift here. It was zeroed in pre-auton with the lift
  // down and that is the only zero there is -- re-zeroing now, with the lift
  // wherever the auton left it, would move the bottom stop with it.

  chassis::startTracking();  // no-op if pre-auton already started it

  // Seed the driver-start pose atomically through the odom loop (setPos) so it
  // cannot race the already-running tracker. setPos uses setRotation
  // internally, which is what getInertialHeading() and odometry read --
  // setHeading() would not reset it.
  setPos(driver_start_x, driver_start_y, driver_start_heading);

  cascade::start();  // move worker; idle until something commands a move
  claw::start();     // claw worker; applies open / close / the piece stop
  claw::onCupClosed(liftAfterPin);  // pin seen -> lift 5 in right away

  // ===== One thread per behavior =====
  //
  // ALL `static`: started once per program run, on the first driver period.
  // runDriver() runs again every time driver control is re-entered (a comp
  // switch, re-enabling, auton then driver), and a thread outlives the period
  // that started it -- without `static` every re-entry would add another copy
  // polling the same button. Two R2 threads each saw one press, and the second
  // turned the first's open() straight back into an intake().
  static thread cascade_control = thread(cascade::manualControl);  // L1 / L2
  static thread claw_control = thread(claw::manualControl);        // R2
  static thread print_point = thread(macros::printPoint);          // X

  // B. `static` = exactly once per program run, like cascade::start(). It
  // outlives the driver period and stands itself down outside driver control
  // (macros.h), so a later driver period must not start or restart it mid-move.
  static thread flip_toggle = thread(macros::flipToggle);

  // ===== Drive =====
  //
  // Normalized split arcade -- left stick up/down drives, right stick
  // left/right turns -- deadbanded, and scaled so forward and turn together
  // never exceed the larger of the two sticks. Stick up drives the auton's
  // forward and stick right turns right (chassis.cpp).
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
