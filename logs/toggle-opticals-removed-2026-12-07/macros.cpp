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

// Degrees between two hues the short way round the wheel: 355 and 8 are 13
// apart, not 347. Red sits on the wrap, so a plain subtraction would put half
// of every red reading nearer blue than red.
static double hueGap(double a, double b) {
  double d = fmod(fabs(a - b), 360.0);
  return d > 180 ? 360 - d : d;
}

// One hue to one color: the nearest of the three toggle_*_hue values, if it is
// within toggle_hue_tolerance of it.
static ToggleColor classifyHue(double hue) {
  struct Band { ToggleColor color; double hue; };
  const Band bands[] = {{ToggleColor::Red, toggle_red_hue},
                        {ToggleColor::Yellow, toggle_yellow_hue},
                        {ToggleColor::Blue, toggle_blue_hue}};
  ToggleColor best = ToggleColor::None;
  double best_gap = toggle_hue_tolerance;
  for (const Band& b : bands) {
    double gap = hueGap(hue, b.hue);
    if (gap <= best_gap) {
      best = b.color;
      best_gap = gap;
    }
  }
  return best;
}

ToggleColor toggleSeen(int which) {
  optical& sensor = (which == 2) ? toggle_sensor2 : toggle_sensor1;
  // An unplugged sensor's hue is a stale number, not a reading.
  if (!sensor.installed() || !sensor.isNearObject()) return ToggleColor::None;
  return classifyHue(sensor.hue());
}

// What the two sensors add up to. Ours wins: either sensor seeing our color is
// enough to hold still, whatever the other one sees.
enum class Look { Nothing, Ours, Wrong };

static Look look() {
  ToggleColor ours = (selector::alliance() == Alliance::Red) ? ToggleColor::Red
                                                             : ToggleColor::Blue;
  ToggleColor a = toggleSeen(1);
  ToggleColor b = toggleSeen(2);
  if (a == ours || b == ours) return Look::Ours;
  if (a != ToggleColor::None || b != ToggleColor::None) return Look::Wrong;
  return Look::Nothing;
}

// Where the macro is. HOME, STROKE and RETURN each own one cascade move and
// last until it ends; WATCH and SETTLE command nothing. WATCH and SETTLE only
// ever happen with the winch at absolute 0: out on a stroke the flipper can
// cover the sensors.
enum class Step { Off, Home, Watch, Stroke, Return, Settle };

static volatile Step step = Step::Off;

const char* toggleState() {
  switch (step) {
    case Step::Home:   return "HOME";
    case Step::Watch:  return "WATCH";
    case Step::Stroke: return "STROKE";
    case Step::Return: return "RETURN";
    case Step::Settle: return "SETTLE";
    default:           return "OFF";
  }
}

// Enabled driver control -- or no competition switch at all, which reads the
// same. The status bits are the ones the SYSTEM tab's Field row decodes.
static bool driverEnabled() {
  uint32_t comp = vexCompetitionStatus();
  return !(comp & V5_COMP_BIT_EBL) && !(comp & V5_COMP_BIT_MODE);
}

// Absolute 0 (toggle_home_deg) at toggle_home_volts: where the macro starts,
// where every stroke comes back to, and the only place it looks. From above,
// within toggle_home_tolerance_deg is close enough. From below the floor --
// coming back from a stroke -- it winds all the way back: stopping short would
// idle with string paid out, and a power-off there would put the next
// power-on zero below the real floor.
static void goHome(double timeLimitMsec) {
  double tol = (cascade::heightDeg() < toggle_home_deg) ? 0 : toggle_home_tolerance_deg;
  cascade::moveToDeg(toggle_home_deg, tol, timeLimitMsec, toggle_home_volts,
                     false);
}

// Off. A move of the macro's own still running is cancelled: the worker
// abandons without a final command, and cascade::manualControl() holds the
// lift where it is. A move the driver already cancelled needs nothing more.
static void turnOff() {
  bool own_move = step == Step::Home || step == Step::Stroke || step == Step::Return;
  if (own_move && cascade::isMoving()) cascade::cancelMove();
  step = Step::Off;
  controller_1.rumble("-");
}

void flipToggle() {
  double wrong_since = -1;  // when the current run of wrong-color reads began
  double settle_t0 = 0;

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

    double now = Brain.timer(msec);
    switch (step) {
      case Step::Off:
        break;

      // A move step ends when its move does. Cancelled rather than finished
      // means a bumper took the lift too briefly for the check above: off.
      case Step::Home:
      case Step::Stroke:
      case Step::Return:
        if (cascade::isMoving()) break;
        if (cascade::wasCancelled()) {
          turnOff();
        } else if (step == Step::Stroke) {
          goHome(toggle_stroke_msec);
          step = Step::Return;
        } else if (step == Step::Return) {
          settle_t0 = now;
          step = Step::Settle;
        } else {
          wrong_since = -1;
          step = Step::Watch;
        }
        break;

      case Step::Settle:
        if (now - settle_t0 >= toggle_settle_msec) {
          wrong_since = -1;
          step = Step::Watch;
        }
        break;

      case Step::Watch:
        if (look() != Look::Wrong) {
          wrong_since = -1;  // our color, or nothing there: hold still
          break;
        }
        if (wrong_since < 0) wrong_since = now;
        if (now - wrong_since >= toggle_confirm_msec) {
          // Past the floor if toggle_stroke_deg is negative: on purpose.
          cascade::moveToDeg(toggle_stroke_deg, 0, toggle_stroke_msec,
                             toggle_stroke_volts, true);
          step = Step::Stroke;
        }
        break;
    }

    wait(button_poll_msec, msec);
  }
}

}  // namespace macros
