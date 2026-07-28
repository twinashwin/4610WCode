/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/hood.cpp                                                       */
/*                                                                            */
/*  Raises and lowers the intake hood. See subsystems/hood.h for why the       */
/*  state is latched instead of tracking the intake button.                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "subsystems/hood.h"
#include "subsystems/cascade.h"

namespace hood {

// Cascade height that separates "hood may be down" from "hood must be up",
// in inches. Above this the lift is carrying something and the hood has to be
// out of the way.
static const double DOWN_MAX_HEIGHT_IN = 35.0 / 25.4;  // 35 mm

void manage() {
  // Latched: intaking below the threshold puts the hood down and it stays down
  // after the intake stops. Only raising the cascade past the threshold
  // releases it.
  bool hood_down = false;

  while (true) {
    // cascade::height() rather than the raw sensor: down low the claw sits
    // inside the lidar's minimum range and a raw read jumps to ~9999 mm, which
    // would read as "cascade is high" and wrongly raise the hood.
    double height_in = cascade::height();

    if (height_in > DOWN_MAX_HEIGHT_IN) {
      hood_down = false;  // cascade rose past the threshold -- release
    } else if (cascade::isIntaking()) {
      hood_down = true;   // latches; survives the driver letting go of R1
    }

    hood_piston.set(hood_down);  // true = down, false = up
    wait(10, msec);
  }
}

}  // namespace hood
