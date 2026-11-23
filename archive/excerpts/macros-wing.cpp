// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: the wing piston is gone (no pneumatics).

// ---- from custom/include/macros.h lines 9-19 (button map) and 27-29 ----
/*  BUTTON MAP                                                                */
/*    Left   wingToggle    deploy/retract the horizontal wing                  */
/*    X      printPoint    log the current odom pose to the console            */
/*                                                                            */
/*  The rest of the driver controls are their own subsystems, not macros:      */
/*  R1/Down intake (subsystems/intake.h), L1/L2/Y lift (subsystems/cascade.h,  */
/*  where Y is a press that parks the lift at 2.5"),                           */
/*  R2/B claw (subsystems/claw.h), left stick drive (subsystems/chassis.h).    */
/*                                                                            */
/*  Right and Up are unbound.                                                  */
/*                                                                            */
// THREAD. Left arrow: deploy/retract the horizontal wing on each
// press-and-release.
void wingToggle();

// ---- from custom/src/macros.cpp lines 34-44 ----
void wingToggle() {
  bool deployed = false;
  while (true) {
    if (controller_1.ButtonLeft.pressing()) {
      waitForRelease(controller_1.ButtonLeft);
      deployed = !deployed;
    }
    wing.set(deployed);
    wait(button_poll_msec, msec);
  }
}
