/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/hood.cpp                                                       */
/*                                                                            */
/*  Driver-controlled intake hood. See subsystems/hood.h for why this is       */
/*  manual rather than the automatic latch it used to be.                      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "subsystems/hood.h"

namespace hood {

// hood_piston: true = down, false = up (see config/devices.h).
static bool hood_down = false;

bool isDown() { return hood_down; }

void manualControl() {
  while (true) {
    // One button, so it toggles: fires on release rather than press, or a held
    // button would flip the hood back and forth every 10 ms.
    if (controller_1.ButtonB.pressing()) {
      while (controller_1.ButtonB.pressing()) {
        wait(10, msec);
      }
      hood_down = !hood_down;
    }

    hood_piston.set(hood_down);
    wait(10, msec);
  }
}

}  // namespace hood
