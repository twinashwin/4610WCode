/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/colorsort.cpp                                                  */
/*                                                                            */
/*  Watches the intake optical sensors and flips out any game piece that is    */
/*  not the color we are keeping.                                             */
/*                                                                            */
/*  Timing constants for the flip sequence are all together in the "Flip       */
/*  sequence timing" section below -- that is where to tune if pieces are      */
/*  jamming, flipping twice, or not seating before the swap.                   */
/*                                                                            */
/*  See subsystems/colorsort.h for how this cooperates with the cascade        */
/*  subsystem over the intake motors instead of owning them.                   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "subsystems/colorsort.h"

namespace colorsort {

// ============================================================================
// Hue bands
// ============================================================================

// Hue-band edges in degrees. Pins read roughly red 10, yellow 60, blue 220 on
// the V5 optical. Verify with the live hue on the debug screen and tune here.
static const double RED_MAX_HUE = 40;     // <= this -> Red
static const double YELLOW_MAX_HUE = 130; // between RED_MAX and this -> Yellow;
                                          // above -> Blue

// ============================================================================
// Flip sequence timing
// ============================================================================

// Creep speeds (pct) while feeding a wrong-color piece up to the swapper.
static const double SLOW_POWER = 40;
static const double SLOWER_POWER = 30;

// post_flip_sensor reading (mm) below which the piece has reached the swapper.
static const double POSTFLIP_TRIGGER_MM = 150;

// How long to hold SLOW_POWER after detection before easing to SLOWER_POWER.
static const int WAIT_TOFLIP_MS = 200;
static const int SLOW_TO_SLOWER_MS = 125;

// Brief reverse to seat the piece once it reaches the swapper, before the flip.
static const double REVERSE_POWER = -25;  // pct
static const int REVERSE_MS = 170;

// Dwell after firing the pin-swap piston, before resuming full speed.
static const int SWAP_SETTLE_MS = 300;

// Post-flip jog: nudge forward, then kick reverse, before resuming full speed.
static const double POSTFLIP_FWD_POWER = 10;    // pct
static const int POSTFLIP_FWD_MS = 50;
static const double POSTFLIP_REV_POWER = -100;  // pct
static const int POSTFLIP_REV_MS = 250;

// How long a single sort attempt may take before we give up and resume full
// speed. Also how long post_flip_sensor must see nothing before the watchdog
// retracts the swap piston.
static const int TIME_LIMIT_MS = 3000;

// Normal intake power (pct) when the sorter is not intervening.
static const double DEFAULT_POWER = 100;

// ============================================================================
// State
// ============================================================================

static PieceColor expected_color = PieceColor::Blue;

// Our alliance's color, remembered separately so the driver's R1 override can
// return to it after L1 has switched to sorting for yellow.
static PieceColor alliance_color = PieceColor::Blue;

static volatile double power = DEFAULT_POWER;  // published to cascade
static volatile int current_time = 0;          // ticked by timerTask

// ============================================================================
// Which color to keep
// ============================================================================

void setAlliance(Alliance alliance) {
  alliance_color =
      (alliance == Alliance::Red) ? PieceColor::Red : PieceColor::Blue;
  expected_color = alliance_color;
}

void setExpected(PieceColor color) { expected_color = color; }

void useAllianceColor() { expected_color = alliance_color; }

PieceColor expected() { return expected_color; }

double intakePower() { return power; }

// ============================================================================
// Reading the sensors
// ============================================================================

double hue() {
  // Averaged so a piece sitting off-center on one sensor still classifies.
  return (pin_color1.hue() + pin_color2.hue()) / 2;
}

bool isNear() {
  return pin_color1.isNearObject() || pin_color2.isNearObject();
}

PieceColor classifyHue(double hueDeg) {
  if (hueDeg <= RED_MAX_HUE) {
    return PieceColor::Red;
  } else if (hueDeg <= YELLOW_MAX_HUE) {
    return PieceColor::Yellow;
  } else {
    return PieceColor::Blue;
  }
}

PieceColor detectedColor() {
  if (isNear()) {
    return classifyHue(hue());
  }
  return PieceColor::None;
}

const char* name(PieceColor color) {
  switch (color) {
    case PieceColor::Red:    return "Red";
    case PieceColor::Yellow: return "Yellow";
    case PieceColor::Blue:   return "Blue";
    default:                 return "None";
  }
}

// ============================================================================
// Setup
// ============================================================================

void init() {
  power = DEFAULT_POWER;

  // LEDs on at full power so hue readings do not depend on ambient light.
  // A short integration time keeps the reading fresh enough for a piece moving
  // through the intake.
  pin_color1.setLight(ledState::on);
  pin_color1.setLightPower(100, pct);
  pin_color1.integrationTime(25);
  pin_color2.setLight(ledState::on);
  pin_color2.setLightPower(100, pct);
  pin_color2.integrationTime(25);

  pin_swap_piston.set(true);  // retract the solenoid at start
}

// ============================================================================
// The sorter
// ============================================================================

/*
 * sortTask
 * THREAD. Watches for the leading half of an incoming piece. If it is the
 * expected color, it passes through at full speed. Otherwise the intake slows
 * to a crawl until the piece reaches post_flip_sensor, stops, toggles the
 * pin-swap piston to flip the piece's orientation, and resumes full speed after
 * a short settle. If the piece never reaches the sensor within TIME_LIMIT_MS,
 * full speed resumes anyway.
 *
 * Drives the shared `power`, which cascade::manualControl() applies while R1
 * is held.
 */
static void sortTask() {
  // After a flip, the piece reverses back past the sensors; suppress that one
  // re-detection so a just-flipped piece passes through instead of re-flipping.
  bool ignore_next = false;

  while (true) {
    PieceColor leading = detectedColor();
    if (leading != PieceColor::None && leading != expected_color) {
      if (ignore_next) {
        // Second pass of the just-flipped piece: let it through at full speed
        power = DEFAULT_POWER;
        while (isNear()) {
          wait(10, msec);
        }
        ignore_next = false;
        wait(10, msec);
        continue;
      }

      power = SLOW_POWER;
      current_time = 0;
      bool arrived = false;
      while (current_time < TIME_LIMIT_MS) {
        // Ease from SLOW_POWER down to SLOWER_POWER after the initial window
        if (current_time >= SLOW_TO_SLOWER_MS) {
          power = SLOWER_POWER;
        }
        if (post_flip_sensor.objectDistance(mm) < POSTFLIP_TRIGGER_MM) {
          arrived = true;
          break;
        }
        wait(10, msec);
      }

      if (arrived) {
        // Back the piece off briefly to seat it before the flip
        power = REVERSE_POWER;
        wait(REVERSE_MS, msec);
        power = 0;
        wait(WAIT_TOFLIP_MS, msec);
        // The solenoid has no auto-retract; either stroke performs a swap
        pin_swap_piston.set(false);
        wait(SWAP_SETTLE_MS, msec);

        // Post-flip jog: nudge forward, then kick reverse to settle the piece
        power = POSTFLIP_FWD_POWER;
        wait(POSTFLIP_FWD_MS, msec);
        power = POSTFLIP_REV_POWER;
        wait(POSTFLIP_REV_MS, msec);

        // The reverse jog drags the piece back over the sensors; skip that hit
        ignore_next = true;
      }
      power = DEFAULT_POWER;

      // Don't re-arm until this piece has cleared the color sensors
      while (isNear()) {
        wait(10, msec);
      }
    }
    wait(10, msec);
  }
}

// Ticks the timer used to bound each sort attempt.
static void timerTask() {
  while (true) {
    current_time += 10;
    wait(10, msec);
  }
}

/*
 * watchdogTask
 * THREAD. Retracts the pin-swap piston once post_flip_sensor has seen nothing
 * for TIME_LIMIT_MS. Any detection restarts the timer, so the piston stays
 * extended as long as pieces keep passing through.
 */
static void watchdogTask() {
  int idle = 0;
  while (true) {
    if (post_flip_sensor.objectDistance(mm) < POSTFLIP_TRIGGER_MM) {
      idle = 0;  // saw a piece -> restart the timer
    } else {
      idle += 10;
      if (idle >= TIME_LIMIT_MS) {
        pin_swap_piston.set(true);
      }
    }
    wait(10, msec);
  }
}

void start() {
  // `static thread` initializes exactly once, so repeat calls are no-ops.
  static thread sorter = thread(sortTask);
  static thread timer = thread(timerTask);
  static thread watchdog = thread(watchdogTask);
}

}  // namespace colorsort
