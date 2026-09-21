/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  pre-auton.cpp                                                             */
/*                                                                            */
/*  Everything that happens once at power-on, before either competition        */
/*  period: sensor setup, inertial calibration, starting odometry, and putting */
/*  the selector (or the debug screen) on the brain.                          */
/*                                                                            */
/*  THIS FUNCTION MUST RETURN. The competition tasks do not start until it     */
/*  does, so anything that runs continuously -- the selector, the debug        */
/*  screen, odometry -- is started as a thread rather than looped here.        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "robot.h"
#include "sdimage.h"
#include "selector.h"
#include "telemetry.h"
#include "subsystems/colorsort.h"
#include "subsystems/chassis.h"
#include "subsystems/cascade.h"
#include "subsystems/claw.h"
#include "path/ltv.h"
#include <cstdio>

void runPreAutonomous() {
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();

  // Put the team splash up before anything slow happens. The inertial
  // calibration below is a couple of seconds of the robot sitting still doing
  // nothing visible, which is exactly the window this fills -- and a screen
  // that is obviously doing something is a screen nobody power-cycles halfway
  // through a calibration.
  //
  // A one-shot drawImageFromFile straight from the card: it happens once, the
  // selector paints over it the moment it starts, and nothing here is in a
  // loop. No card or no LOGO.BMP just means the old blank screen.
  if (sd_images && sdimage::splash("LOGO.BMP")) {
    Brain.Screen.setPenColor(vex::white);
    Brain.Screen.printAt(8, 232, false, "calibrating...");
    Brain.Screen.render();
  }

  // Optical LEDs on, pin-swap piston retracted, intake power reset.
  colorsort::init();
  claw::down();

  // (cascade::zeroHeight() was called here, and the lift HAD to be resting on
  // the floor at power-on for it to mean anything: the height came from the
  // motor encoders, which are relative, and nothing re-zeroed them afterwards.
  // The lidar is absolute, so there is no zero to establish and no wrong way to
  // power the robot on.)
  //
  // The worker is started instead, so the lift's height is sampled and live on
  // the debug screen while the selector is up. It commands nothing until a move
  // is, and calling it again from autonomous or driver control is a no-op.
  cascade::start();

  // Solve the LTV follower's gain table now, while the robot is sitting still
  // and nothing is timing us. It is a Riccati solve per speed and takes a few
  // milliseconds, but it has no business happening inside a fifteen-second
  // auton -- and doing it here means a failure prints to the console at
  // power-on rather than being discovered mid-path. path::follow() re-checks
  // and rebuilds if anything changed, so this is an optimization, not a
  // requirement.
  if (!path::ltvBuildTable()) {
    printf("# pre-auton: LTV gain table FAILED (%s)\n", path::ltvError());
    printf("# path::follow() will fall back to Ramsete. Check the ltv_* values\n");
    printf("# in config/tuning.cpp -- one of them is zero, negative or absurd.\n");
  }

  // The inertial must finish calibrating before anything reads a heading, and
  // the robot has to sit still while it does.
  inertial_sensor.calibrate();
  while (inertial_sensor.isCalibrating()) {
    wait(10, msec);
  }
  controller_1.Screen.clearScreen();

  // Start odometry here so the pose is live for the whole session -- pre-auton,
  // autonomous, and driver control. startTracking() spawns a single thread, so
  // the later calls in runAutonomous/runDriver are no-ops and this one thread
  // keeps integrating across every period.
  chassis::startTracking();

  // Note: the drive encoders were already zeroed by startTracking() (each
  // tracker calls resetChassis() at startup), so we deliberately do NOT reset
  // them again here -- doing so mid-flight would jolt the live odom pose.

  // Put the touchscreen UI on the brain: the auton selector, device health,
  // system status, and the live debug telemetry, all as tabs. Returns
  // immediately (it spawns a thread).
  selector::start();

  // Seed the color sorter. Returns the configured default until somebody taps
  // an alliance on the selector, which calls this again with their choice.
  colorsort::setAlliance(selector::alliance());
  intake_motor.setStopping(hold);
  left_cascade.setStopping(hold);
  right_cascade.setStopping(hold);

   controller_1.rumble(".");  // short rumble to say calibration is done

}
