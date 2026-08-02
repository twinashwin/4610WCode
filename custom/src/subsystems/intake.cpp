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

// How hard Down runs the roller backwards. Full power on purpose -- this is the
// unjam/eject button, and a crawl does not clear a stuck pin.
static const double REVERSE_POWER_PCT = 100;

// True while the driver is commanding the roller, in either direction.
static volatile bool running = false;

bool isRunning() { return running; }

void manualControl() {
  while (true) {
    bool alliance_button = controller_1.ButtonR1.pressing();
    bool neutral_button = controller_1.ButtonY.pressing();
    bool reverse_button = controller_1.ButtonDown.pressing();

    if (reverse_button) {
      // Reverse beats the intake buttons and bypasses the sorter entirely. The
      // driver presses this to spit a piece back out or clear a jam, so the
      // sorter's idea of what the roller should be doing is exactly what we are
      // overriding -- deferring to intakePower() here would let it fight the
      // command mid-flip.
      intake_motor.spin(reverse, REVERSE_POWER_PCT, pct);
      running = true;

    } else if (alliance_button || neutral_button) {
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
