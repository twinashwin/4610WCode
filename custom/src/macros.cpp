/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  macros.cpp                                                                */
/*                                                                            */
/*  The driver's button macros. See macros.h for the button map.              */
/*                                                                            */
/*  Three things every macro in this file does, which the older version of     */
/*  this code did not:                                                        */
/*                                                                            */
/*   1. Every watch loop waits 10 ms per tick. A `while(1)` with no wait pins  */
/*      a task at 100% CPU and starves the other threads driver.cpp spawns.    */
/*                                                                            */
/*   2. Every lift move has a time limit, via cascade::raiseTo(). A raise loop */
/*      with no timeout will grind the motors at full volts forever if the     */
/*      lift jams or the sensor never reaches the threshold.                   */
/*                                                                            */
/*   3. Heights are read through cascade::height(), in INCHES, never from      */
/*      cascade_height_sensor directly. Down at the bottom -- which is exactly */
/*      where these macros start -- the claw sits inside the lidar's minimum   */
/*      range and a raw read jumps to ~9999 mm. Compared against a raw         */
/*      threshold of "15 mm" that reads as "already high enough", so the raise */
/*      would be skipped entirely and the piston would fire with the lift      */
/*      still down. cascade::height() returns 0 there, which is the truth.     */
/*                                                                            */
/*  The thresholds below are the original millimeter values, written as        */
/*  mm / 25.4 so the number you would measure with a ruler stays visible.      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "macros.h"
#include "subsystems/cascade.h"
#include <iostream>

namespace macros {

// ============================================================================
// Heights and timings
// ============================================================================

// Clearance needed before the claw can rotate a cup over.
static const double FLIP_CUP_HEIGHT_IN = 15.0 / 25.4;

// A cup sitting on a pin starts higher, so it needs more clearance.
static const double FLIP_PIN_CUP_HEIGHT_IN = 30.0 / 25.4;

// How high to go to reach the upper grip point on a goal.
static const double GRAB_POINT_HEIGHT_IN = 70.0 / 25.4;

// How high a held cup rides so it does not drag on the floor.
static const double CUP_CARRY_HEIGHT_IN = 15.0 / 25.4;

// Time limit for a macro's lift move. Generous enough for the full travel,
// short enough that a jam does not sit on the motors.
static const double RAISE_TIMEOUT_MS = 1500;

// Poll interval for every button-watch loop.
static const int TICK_MS = 10;

// ============================================================================
// Helpers
// ============================================================================

// Block until `button` is released. Every macro fires on release rather than
// on press so that holding a button does not retrigger the sequence.
static void waitForRelease(const controller::button& button) {
  while (button.pressing()) {
    wait(TICK_MS, msec);
  }
}

// ============================================================================
// Macros
// ============================================================================

void flipCup() {
  while (true) {
    if (controller_1.ButtonDown.pressing()) {
      waitForRelease(controller_1.ButtonDown);
      cascade::raiseTo(FLIP_CUP_HEIGHT_IN, RAISE_TIMEOUT_MS);
      claw_flip_piston.set(!claw_flip_piston.value());
    }
    wait(TICK_MS, msec);
  }
}

void flipPinCup() {
  while (true) {
    if (controller_1.ButtonRight.pressing()) {
      waitForRelease(controller_1.ButtonRight);
      cascade::raiseTo(FLIP_PIN_CUP_HEIGHT_IN, RAISE_TIMEOUT_MS);
      claw_flip_piston.set(!claw_flip_piston.value());
    }
    wait(TICK_MS, msec);
  }
}

void changeGrabPoint() {
  while (true) {
    if (controller_1.ButtonB.pressing()) {
      waitForRelease(controller_1.ButtonB);

      // Let go, ride up to the new grip point, and take hold again.
      claw_piston.set(false);
      wait(TICK_MS, msec);
      cascade::raiseTo(GRAB_POINT_HEIGHT_IN, RAISE_TIMEOUT_MS);
      claw_piston.set(true);

      // Then settle back to carry height with the goal now held higher up.
      cascade::raiseTo(CUP_CARRY_HEIGHT_IN, RAISE_TIMEOUT_MS);
    }
    wait(TICK_MS, msec);
  }
}

void cupUp() {
  while (true) {
    // Only step in when nothing else wants the lift: not intaking, no PID move
    // running, sitting below carry height, and the claw piston released.
    //
    // Released is value 0 -- the autons and changeGrabPoint() both set the
    // piston true to take hold of a goal, so 0 is the not-gripping state.
    if (!cascade::isIntaking() && !cascade::isPidActive() &&
        cascade::height() < CUP_CARRY_HEIGHT_IN && claw_piston.value() == 0) {
      cascade::raiseTo(CUP_CARRY_HEIGHT_IN, RAISE_TIMEOUT_MS);
    }
    wait(TICK_MS, msec);
  }
}

void toggleToggle() {
  bool toggled = false;
  while (true) {
    if (controller_1.ButtonY.pressing()) {
      waitForRelease(controller_1.ButtonY);
      toggled = !toggled;
    }
    toggle_piston.set(toggled);
    wait(TICK_MS, msec);
  }
}

void clawToggle() {
  bool toggled = false;
  while (true) {
    if (controller_1.ButtonL2.pressing()) {
      waitForRelease(controller_1.ButtonL2);
      toggled = !toggled;
    }
    claw_piston.set(toggled);
    wait(TICK_MS, msec);
  }
}

void printPoint() {
  while (true) {
    if (controller_1.ButtonX.pressing()) {
      waitForRelease(controller_1.ButtonX);
      // Printed in the same (x, y, heading) order the auton motion functions
      // take their arguments, so it can be pasted straight into a routine.
      std::cout << "(" << x_pos << ", " << y_pos << ", " << getInertialHeading()
                << ")\n";
    }
    wait(TICK_MS, msec);
  }
}

}  // namespace macros
