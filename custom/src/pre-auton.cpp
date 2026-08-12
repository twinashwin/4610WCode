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
#include "selector.h"
#include "telemetry.h"
#include "subsystems/colorsort.h"
#include "subsystems/chassis.h"
#include "subsystems/cascade.h"
#include "subsystems/claw.h"

void runPreAutonomous() {
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();

  // Optical LEDs on, pin-swap piston retracted, intake power reset.
  colorsort::init();
  claw::down();

  // THE CASCADE MUST BE RESTING ON THE FLOOR RIGHT NOW. This is the only time
  // the lift's zero is established -- its height comes from the motor encoders,
  // which are relative, and nothing re-zeroes them afterwards. Power on with
  // the lift up and every cascade height is wrong for the rest of the match,
  // including the bottom stop that keeps the string from unspooling.
  cascade::zeroHeight();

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

  // Put something on the brain screen. Exactly one of these does anything,
  // depending on `debug` in config/tuning.cpp: telemetry when debugging, the
  // alliance + routine selector at a competition. Both return immediately.
  telemetry::startDebugScreen();
  selector::start();

  // Seed the color sorter. Returns the configured default until somebody taps
  // an alliance on the selector, which calls this again with their choice.
  colorsort::setAlliance(selector::alliance());
   controller_1.rumble(".");  // short rumble to say calibration is done

}
