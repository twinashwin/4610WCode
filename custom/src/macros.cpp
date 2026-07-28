/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  macros.cpp                                                                */
/*                                                                            */
/*  The driver's button macros. See macros.h for the button map.              */
/*                                                                            */
/*  Every watch loop here waits 10 ms per tick. A `while(1)` with no wait pins */
/*  a task at 100% CPU and starves the other threads driver.cpp spawns -- that */
/*  was a real defect in this file, not a hypothetical one.                    */
/*                                                                            */
/*  If a macro ever needs to move the lift again, it must go through the       */
/*  cascade subsystem's ownership protocol (cascade::isPidActive() /           */
/*  cancelMove()) rather than commanding the motors directly. Simply adding a  */
/*  wait() to a loop that spins motors is what caused the driver's idle-stop   */
/*  to strobe against it.                                                     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "macros.h"
#include <iostream>

namespace macros {

// Poll interval for every button-watch loop.
static const int TICK_MS = 10;

// Block until `button` is released. Every macro fires on release rather than on
// press so that holding a button does not retrigger the action.
static void waitForRelease(const controller::button& button) {
  while (button.pressing()) {
    wait(TICK_MS, msec);
  }
}

void clawToggle() {
  bool closed = false;
  while (true) {
    if (controller_1.ButtonR2.pressing()) {
      waitForRelease(controller_1.ButtonR2);
      closed = !closed;
    }
    claw.set(closed);
    wait(TICK_MS, msec);
  }
}

void wingToggle() {
  bool deployed = false;
  while (true) {
    if (controller_1.ButtonLeft.pressing()) {
      waitForRelease(controller_1.ButtonLeft);
      deployed = !deployed;
    }
    wing.set(deployed);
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
