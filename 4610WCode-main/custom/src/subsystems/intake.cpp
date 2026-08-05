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

// ============================================================================
// Auto-load
//
// Feed a piece in and stop on the sensor, without blocking the routine that
// asked for it. See subsystems/intake.h for the calling pattern.
// ============================================================================

// Poll interval for the load loop. Matches the 10 ms every other loop in this
// project runs at; at 100 pct the piece moves far enough in 10 ms that a faster
// poll would only cost CPU.
static const int LOAD_TICK_MS = 10;

// Consecutive ticks post_flip_sensor must see the piece before we believe it.
// One reading is enough to stop the roller early on a glitch, and stopping
// early leaves the piece short of where the next piece needs it to be.
static const int LOAD_CONFIRM_TICKS = 2;

// Set by loadUntilPiece(), cleared by the worker when the load ends. This is
// the flag isLoading() reports, so it must stay true for the whole attempt.
static volatile bool load_armed = false;

// Owned by the worker: true from the moment it picks up a load until it has
// stopped the motor. loadUntilPiece() waits on this to hand over cleanly rather
// than mutating the parameters of a load that is already running.
static volatile bool load_active = false;

static volatile bool load_saw_piece = false;
static volatile double load_power = 100;
static volatile int load_timeout_ms = 0;

/*
 * loadTask
 * THREAD. Idles until a load is armed, runs the roller forward until the piece
 * arrives (or the attempt runs out of time, or someone cancels), stops, and
 * goes back to idling. One worker for every load, spawned once -- arming a
 * fresh thread per call would burn a V5 task slot every time an auton loaded a
 * piece.
 */
static void loadTask() {
  while (true) {
    if (!load_armed) {
      wait(LOAD_TICK_MS, msec);
      continue;
    }

    load_active = true;
    load_saw_piece = false;
    int elapsed = 0;
    int confirm = 0;

    while (load_armed) {
      // The driver's buttons own the motor whenever they are commanding it.
      // Without this, a load left armed into driver control would re-command
      // the roller every tick against manualControl() -- the same strobe the
      // cascade macros used to cause.
      if (running) break;

      if (load_timeout_ms > 0 && elapsed >= load_timeout_ms) break;

      intake_motor.spin(fwd, load_power, pct);

      if (colorsort::pieceAtFlip()) {
        if (++confirm >= LOAD_CONFIRM_TICKS) {
          load_saw_piece = true;
          break;
        }
      } else {
        confirm = 0;
      }

      wait(LOAD_TICK_MS, msec);
      elapsed += LOAD_TICK_MS;
    }

    // Leave the motor alone if the driver is on it -- manualControl() is
    // commanding it this tick and every tick after.
    if (!running) {
      intake_motor.stop();
    }

    load_armed = false;
    load_active = false;
  }
}

void loadUntilPiece(double power_pct, int timeout_ms) {
  // Retire whatever is running first, so the worker starts this attempt with a
  // fresh clock instead of inheriting the previous one's elapsed time.
  cancelLoad();
  while (load_active) {
    wait(LOAD_TICK_MS, msec);
  }

  load_power = power_pct;
  load_timeout_ms = timeout_ms;
  load_saw_piece = false;
  load_armed = true;

  // `static thread` initializes exactly once, so later calls just re-arm the
  // worker that is already running.
  static thread loader = thread(loadTask);
}

bool isLoading() { return load_armed; }

bool sawPiece() { return load_saw_piece; }

void cancelLoad() { load_armed = false; }

bool waitForLoad() {
  while (load_armed) {
    wait(LOAD_TICK_MS, msec);
  }
  return load_saw_piece;
}

}  // namespace intake
