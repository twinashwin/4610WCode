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
/*  If a macro ever needs to move the lift or the claw, it must go through     */
/*  the subsystem's own API (cascade::moveTo/moveToDeg/moveFor,                */
/*  claw::open/close) or its ownership protocol (cascade::isMoving() /         */
/*  cancelMove()) rather than commanding the motors directly. Simply adding a  */
/*  wait() to a loop that spins motors is what caused the driver's idle-stop   */
/*  to strobe against it.                                                      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "macros.h"
#include "selector.h"
#include "subsystems/cascade.h"
#include <cmath>
#include <iostream>

namespace macros {

// Block until `button` is released. Every macro fires on release rather than on
// press so that holding a button does not retrigger the action.
static void waitForRelease(const controller::button& button) {
  while (button.pressing()) {
    wait(button_poll_msec, msec);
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
    wait(button_poll_msec, msec);
  }
}

// ============================================================================
// B: the toggle macro
// ============================================================================

// Where the macro is. Each step owns one cascade move and lasts until it ends.
enum class Step { Off, Home, Stroke, Return };

static volatile Step step = Step::Off;

const char* toggleState() {
  switch (step) {
    case Step::Home:   return "HOME";
    case Step::Stroke: return "STROKE";
    case Step::Return: return "RETURN";
    default:           return "OFF";
  }
}

// Enabled driver control -- or no competition switch at all, which reads the
// same. The status bits are the ones the SYSTEM tab's Field row decodes.
static bool driverEnabled() {
  uint32_t comp = vexCompetitionStatus();
  return !(comp & V5_COMP_BIT_EBL) && !(comp & V5_COMP_BIT_MODE);
}

// Absolute 0 (toggle_home_deg) at toggle_home_volts: where every stroke starts
// and comes back to. From above, within toggle_home_tolerance_deg is close
// enough. From below the floor -- coming back from a stroke -- it winds all
// the way back: stopping short would idle with string paid out, and a
// power-off there would put the next power-on zero below the real floor.
static void goHome(double timeLimitMsec) {
  double tol = (cascade::heightDeg() < toggle_home_deg) ? 0 : toggle_home_tolerance_deg;
  cascade::moveToDeg(toggle_home_deg, tol, timeLimitMsec, toggle_home_volts,
                     false);
}

// Stopped. A move of the macro's own still running is cancelled: the worker
// abandons without a final command, and cascade::manualControl() holds the
// lift where it is. A move the driver already cancelled needs nothing more.
static void turnOff() {
  if (step != Step::Off && cascade::isMoving()) cascade::cancelMove();
  step = Step::Off;
  controller_1.rumble("-");
}

void flipToggle() {
  while (true) {
    // Driver control only. This thread lives on through disabled and any
    // later autonomous, where B is the tuners' abort button.
    if (!driverEnabled()) {
      if (step != Step::Off) turnOff();
      wait(button_poll_msec, msec);
      continue;
    }

    if (controller_1.ButtonB.pressing()) {
      waitForRelease(controller_1.ButtonB);
      // Held across the end of driver control, the release counts for nothing
      // (the top of the loop turns the macro off).
      if (!driverEnabled()) continue;
      if (step != Step::Off) {
        turnOff();
      } else {
        goHome(toggle_home_msec);
        step = Step::Home;
        controller_1.rumble(".");
      }
    }

    // A bumper means the driver has taken the lift. manualControl() has
    // already cancelled the move in flight; this only stops the next one.
    if (step != Step::Off &&
        (controller_1.ButtonL1.pressing() || controller_1.ButtonL2.pressing())) {
      turnOff();
    }

    // A step ends when its move does. Cancelled rather than finished means a
    // bumper took the lift too briefly for the check above: stop.
    if (step != Step::Off && !cascade::isMoving()) {
      if (cascade::wasCancelled()) {
        turnOff();
      } else if (step == Step::Home) {
        // Past the floor if toggle_stroke_deg is negative: on purpose.
        cascade::moveToDeg(toggle_stroke_deg, 0, toggle_stroke_msec,
                           toggle_stroke_volts, true);
        step = Step::Stroke;
      } else if (step == Step::Stroke) {
        goHome(toggle_stroke_msec);
        step = Step::Return;
      } else {
        step = Step::Off;  // back at 0: one flip done
      }
    }

    wait(button_poll_msec, msec);
  }
}

}  // namespace macros
