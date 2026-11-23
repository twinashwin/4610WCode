/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/claw.cpp                                                       */
/*                                                                            */
/*  Driver-controlled claw: R2 grabs, B changes the claw's position. See       */
/*  subsystems/claw.h for why these are two threads and why the position       */
/*  piston is manual rather than the automatic latch it used to be.            */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "subsystems/claw.h"

namespace claw {

// claw_piston:   true = open, false = closed  (see config/devices.h).
// claw_position: true = up,   false = down.
//
// The driver toggles flip these; open()/close()/up()/down() set them outright.
// One copy of the state either way, so a mid-match call and the next button
// press cannot disagree about where the claw is.
static bool claw_open = false;
static bool claw_raised = false;

bool isOpen() { return claw_open; }

bool isUp() { return claw_raised; }

bool isDown() { return !claw_raised; }

void open() {
  claw_open = true;
  claw_piston.set(true);
}

void close() {
  claw_open = false;
  claw_piston.set(false);
}

// NOTE ON POLARITY: these must agree with positionControl() below, which writes
// claw_position.set(claw_raised) every tick. They used to be inverted relative
// to it -- up() drove the piston false while the button thread drove it true for
// the same state -- so a claw::up() call in an auton was silently undone the
// moment the driver thread ran, and pre-auton's claw::down() left the piston in
// the opposite state to the one claw_raised recorded. The convention here is the
// one documented in config/devices.h: true = up, false = down.
void up() {
  claw_raised = true;
  claw_position.set(true);
}

void down() {
  claw_raised = false;
  claw_position.set(false);
}

// Block until `button` is released. Both loops toggle on release rather than on
// press, or a held button would flip its piston back and forth every 10 ms.
static void waitForRelease(const controller::button& button) {
  while (button.pressing()) {
    wait(button_poll_msec, msec);
  }
}

void grabControl() {
  while (true) {
    if (controller_1.ButtonR2.pressing()) {
      waitForRelease(controller_1.ButtonR2);
      claw_open = !claw_open;
    }

    claw_piston.set(claw_open);
    wait(button_poll_msec, msec);
  }
}

// Starts down: claw_raised is false at power-on, so the piston sits
// de-energized until the driver's first B press raises the claw.
void positionControl() {
  while (true) {
    if (controller_1.ButtonB.pressing()) {
      waitForRelease(controller_1.ButtonB);
      claw_raised = !claw_raised;
    }

    claw_position.set(claw_raised);
    wait(button_poll_msec, msec);
  }
}

}  // namespace claw
