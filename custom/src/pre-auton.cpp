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

  // ZERO THE LIFT. THE LIFT MUST BE FULLY DOWN WHEN THE ROBOT IS POWERED ON.
  // The four cascade motors' encoders are the height (there is no winch
  // sensor), and this is their one and only zero: 0 = the floor, and
  // cascade_bottom_deg (the anti-backdrive stop) is measured from it. There is
  // deliberately no re-zero anywhere else -- a re-zero with the lift up would
  // move the floor up with it and let the winch drive past the real one. If it
  // was powered on raised, power-cycle it down.
  //
  // Done before the inertial calibration so the motors have those seconds of
  // stillness to take the reset before anything reads them.
  left_cascade.resetPosition();
  mid_cascade.resetPosition();
  right_cascade.resetPosition();
  half_cascade.resetPosition();

  // Stopping modes, set once, before the first command. Every stop() in both
  // subsystems names its mode anyway; this is what a motor does before then.
  // The lift holds (a winch with no ratchet), and so does the claw, so a piece
  // in it stays gripped.
  left_cascade.setStopping(hold);
  mid_cascade.setStopping(hold);
  right_cascade.setStopping(hold);
  half_cascade.setStopping(hold);
  claw_motor.setStopping(hold);

  // The toggle macro's optical sensors: LEDs on at full power from here on, so
  // the hue the DEBUG tab shows before a match is the hue the macro sees in
  // one -- the toggle_*_hue values are read with the LEDs on. The proximity
  // gate is set here too (0 leaves the sensor's own); the line printed is the
  // one in force, read back after setting it.
  toggle_sensor1.setLight(ledState::on);
  toggle_sensor1.setLightPower(100, pct);
  toggle_sensor2.setLight(ledState::on);
  toggle_sensor2.setLightPower(100, pct);
  toggle_sensor1.objectDetectThreshold(toggle_near_threshold);
  toggle_sensor2.objectDetectThreshold(toggle_near_threshold);
  printf("pre-auton: toggle sensor near threshold %d / %d\n",
         (int)toggle_sensor1.objectDetectThreshold(0),
         (int)toggle_sensor2.objectDetectThreshold(0));

  // The workers: idle until a command. Started here so the DEBUG tab shows the
  // lift and claw live while the selector is up, and so a blocking move in an
  // auton can never wait on a thread that does not exist. Both are no-ops when
  // called again from autonomous or driver control.
  cascade::start();
  claw::start();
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

  controller_1.rumble(".");  // short rumble to say calibration is done
}
