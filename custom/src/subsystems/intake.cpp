/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/intake.cpp                                                     */
/*                                                                            */
/*  The intake roller. See subsystems/intake.h for why this is separate from   */
/*  the cascade, and why the speed comes from the color sorter rather than     */
/*  from the buttons.                                                         */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "subsystems/intake.h"
#include "subsystems/colorsort.h"

namespace intake {

// True while either intake button is held.
static volatile bool running = false;

bool isRunning() { return running; }

void manualControl() {
  while (true) {
    bool alliance_button = controller_1.ButtonR1.pressing();
    bool neutral_button = controller_1.ButtonA.pressing();

    if (alliance_button || neutral_button) {
      // Pick what the sorter keeps. R1 wins if somehow both are held, because
      // "our alliance color" is the safer default -- keeping a neutral pin we
      // did not mean to keep costs less than flipping out one of ours.
      if (alliance_button) {
        colorsort::useAllianceColor();
      } else {
        colorsort::setExpected(PieceColor::Yellow);
      }

      // The sorter owns the speed: normally full, but it drops to a crawl,
      // zero, or negative while it works a wrong-color pin through the flip.
      intake_motor.spin(fwd, colorsort::intakePower(), pct);
      running = true;
    } else {
      intake_motor.stop();
      running = false;
    }

    wait(10, msec);
  }
}

}  // namespace intake
