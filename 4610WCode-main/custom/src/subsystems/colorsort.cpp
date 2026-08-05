/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/colorsort.cpp                                                  */
/*                                                                            */
/*  Watches the intake optical sensor and turns around any game piece that     */
/*  arrives the wrong way round.                                              */
/*                                                                            */
/*  Pieces are two-tone -- yellow/blue, yellow/yellow, yellow/red, red/blue -- */
/*  and come in either orientation. Only the end that reaches the sensor       */
/*  FIRST matters: if it is not the color we are keeping, the piece gets       */
/*  flipped. The far end is never consulted, so a yellow/blue piece is kept    */
/*  as-is when blue leads and flipped when yellow leads, with "keep blue" set. */
/*                                                                            */
/*  Timing constants for the flip sequence are all together in the "Flip       */
/*  sequence timing" section below -- that is where to tune if pieces are      */
/*  jamming, flipping twice, or not seating before the swap.                   */
/*                                                                            */
/*  See subsystems/colorsort.h for how this cooperates with the cascade        */
/*  subsystem over the intake motors instead of owning them.                   */
/*                                                                            */
/*  There is a console trace in the "Console logging" section below, on by      */
/*  default. Set LOG false to silence it. Read it when a piece does the wrong  */
/*  thing -- it separates "the sensor never saw it" from "the sensor saw it and */
/*  called it the wrong color" from "the sorter ran the flip but the piston     */
/*  did not move," which all look identical from across the field.             */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "subsystems/colorsort.h"
#include <cstdio>

namespace colorsort {

// ============================================================================
// Hue bands
// ============================================================================

// Hue-band edges in degrees. Pins read roughly red 10, yellow 60, blue 220 on
// the V5 optical. Verify with the live hue on the debug screen and tune here.
// Worth re-checking now that a single sensor reads the piece rather than two
// averaged ones -- an off-center piece no longer has a second reading pulling
// it back toward the middle of its band.
static const double RED_MAX_HUE = 40;     // <= this -> Red
static const double YELLOW_MAX_HUE = 130; // between RED_MAX and this -> Yellow;
                                          // above -> Blue

// Optical sensor integration window, in ms. This is the floor on how briefly a
// piece can cross the sensor and still give a hue worth classifying on: a piece
// in view for less than this returns a reading smeared with whatever else was
// in the window. Compare it against the dur= field in the console trace.
static const int INTEGRATION_MS = 25;

// ============================================================================
// Reading the leading end
// ============================================================================

// Pieces are two-tone -- yellow/blue, yellow/yellow, yellow/red, red/blue --
// and arrive in either orientation. Only the end that enters the sensor FIRST
// decides anything: if it is not the color we are keeping, the piece gets
// flipped so that end goes the other way round. The far end is irrelevant, so
// nothing here tries to identify the piece as a whole.
//
// Reading that leading end takes a settle and a vote rather than one sample.
// The first reading of a crossing is still averaging in the empty intake behind
// the piece, and on a two-tone piece a single sample lands close to a coin
// flip -- which is exactly what the console trace's MULTI-BAND lines showed.

// How long to let the sensor fill with the piece before believing it. Must be
// at least INTEGRATION_MS or the vote is counting smeared entry readings.
static const int LEAD_SETTLE_MS = 30;

// Ceiling on how long to keep sampling for two consecutive readings that agree.
// Not a fixed window -- leadingColor() normally returns well before this. It
// only matters when the sensor is sitting on the join between the two ends and
// cannot make up its mind, in which case the piece is passed through unsorted.
static const int LEAD_SAMPLE_MS = 50;

// ============================================================================
// Flip sequence timing
// ============================================================================

// Creep speeds (pct) while feeding a wrong-color piece up to the swapper.
static const double SLOW_POWER = 70;
static const double SLOWER_POWER = 50;

// post_flip_sensor reading (mm) below which the piece has reached the swapper.
static const double POSTFLIP_TRIGGER_MM = 150;

// How long to hold SLOW_POWER after detection before easing to SLOWER_POWER.
static const int WAIT_TOFLIP_MS = 300;
static const int SLOW_TO_SLOWER_MS = 100;

// Brief reverse to seat the piece once it reaches the swapper, before the flip.
static const double REVERSE_POWER = -75;  // pct
static const int REVERSE_MS = 125;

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
static const int TIME_LIMIT_MS = 2000;

// After a flip, how long a fresh detection is assumed to be the piece that was
// just flipped coming back over the sensor rather than a new piece.
//
// This is a deadline and not a flag on purpose. It used to be a bare bool set
// after every flip and cleared only by the next detection -- but a flipped
// piece does not reliably come back past the sensor at all, so the flag would
// sit armed indefinitely and wave through whatever arrived next, seconds later
// and completely unrelated. A deadline expires on its own.
static const int IGNORE_WINDOW_MS = 600;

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

// Last value commanded to the pin-swap solenoid, so the trace can tell a stroke
// that actually moved the piston from one that re-commanded the state it was
// already in. init() commands true, so start there.
static volatile bool swap_state = true;

// ============================================================================
// Console logging
// ============================================================================

// Set false to silence the console trace. Left on by default while the sorter
// is being debugged: it costs one printf per piece plus a few per flip, which is
// nothing next to a 10 ms loop. Turn it off for competition -- there is no
// reason to spend serial bandwidth in a match.
static const bool LOG = true;

// Every trace line carries the brain timer in ms, which is what lets you line up
// a monitorTask line ("what the sensor saw") against the sortTask lines ("what
// the sorter did about it") for the same piece.
//
// Everything printed here is an integer on purpose. Floating point in printf
// needs the -u_printf_float link flag, which this project only gets when the
// VEXcode app passes PRINTF_FLOAT; without it a %f silently prints nothing and
// the trace would be useless exactly when it is needed. Hue in degrees and
// distance in mm have no use for decimals anyway.
#define CSLOG(fmt, ...)                                                        \
  do {                                                                         \
    if (LOG)                                                                   \
      printf("[cs %7d] " fmt "\n", (int)Brain.timer(msec), ##__VA_ARGS__);     \
  } while (0)

/*
 * setSwap
 * pin_swap.set() with a record of what was last commanded. Returns true if this
 * call actually changed the commanded state.
 *
 * This exists because the flip always commands `false` while watchdogTask is the
 * only thing that commands `true`, and only after post_flip_sensor has been
 * clear for TIME_LIMIT_MS. Two wrong-color pieces arriving inside that window
 * means the second flip commands `false` on an already-`false` solenoid: the
 * sequence runs, the intake slows and reverses on schedule, and the piece comes
 * out unflipped. From the field that is indistinguishable from the sorter never
 * having fired. In the trace it is a "NO CHANGE" on the piston line.
 */
static bool setSwap(bool value) {
  bool changed = (value != swap_state);
  swap_state = value;
  pin_swap.set(value);
  return changed;
}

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

double hue() { return pin_color.hue(); }

bool isNear() { return pin_color.isNearObject(); }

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

bool pieceAtFlip() {
  return post_flip_sensor.objectDistance(mm) < POSTFLIP_TRIGGER_MM;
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

  // LED on at full power so hue readings do not depend on ambient light.
  // A short integration time keeps the reading fresh enough for a piece moving
  // through the intake.
  pin_color.setLight(ledState::on);
  pin_color.setLightPower(100, pct);
  pin_color.integrationTime(INTEGRATION_MS);

  setSwap(true);  // retract the solenoid at start
  // The integration time is echoed because it sets the floor on how short a
  // crossing can be and still produce a trustworthy hue -- read it next to the
  // dur= field on the monitor lines below.
  CSLOG("init: keep=%s bands R<=%d Y<=%d integration=%dms",
        name(expected_color), (int)RED_MAX_HUE, (int)YELLOW_MAX_HUE,
        (int)INTEGRATION_MS);
}

// ============================================================================
// The sensor monitor
// ============================================================================

/*
 * monitorTask
 * THREAD. Read-only. Prints one line per piece that crosses the optical sensor,
 * whatever the sorter decides to do about it. Deliberately independent of
 * sortTask, which stops looking at the sensor for the whole flip sequence -- so
 * this still reports pieces the sorter was too busy to notice.
 *
 * Reading the line:
 *
 *   no line at all       isNear() never tripped. The sorter cannot act on a
 *                        piece it never sees; the fault is proximity, not hue.
 *
 *   n= low, dur= short   The piece crossed in less time than the sensor needs.
 *                        dur= at or under INTEGRATION_MS means the hue is one
 *                        smeared reading of whatever was in that window, not a
 *                        measurement of the piece.
 *
 *   bands= more than     The piece classified into more than one band during a
 *   one letter           single crossing. On a two-tone piece this is expected
 *                        and it is the whole problem: sortTask classifies from
 *                        ONE instantaneous sample at whichever 10 ms tick first
 *                        saw the piece, so which tone happened to be under the
 *                        lens decides the piece's fate. Same piece, same speed,
 *                        opposite outcome run to run.
 *
 *   hue span near 360    Hue wrapped through zero, which reds do. classifyHue()
 *   (e.g. 3..357)        has no wrap handling, so the high samples land in the
 *                        Blue branch.
 */
static void monitorTask() {
  while (true) {
    if (!isNear()) {
      wait(5, msec);
      continue;
    }

    double t0 = Brain.timer(msec);
    double first = hue();
    double lo = first, hi = first;
    int n = 0;
    bool saw_red = false, saw_yellow = false, saw_blue = false;

    // Sample for as long as the piece is in front of the sensor. 5 ms is faster
    // than the sensor integrates on purpose -- n is then a measure of how long
    // the piece was in view, not of how many independent readings we got.
    while (isNear()) {
      double h = hue();
      if (h < lo) lo = h;
      if (h > hi) hi = h;
      switch (classifyHue(h)) {
        case PieceColor::Red:    saw_red = true; break;
        case PieceColor::Yellow: saw_yellow = true; break;
        default:                 saw_blue = true; break;
      }
      n++;
      wait(5, msec);
    }

    char bands[4];
    int i = 0;
    if (saw_red)    bands[i++] = 'R';
    if (saw_yellow) bands[i++] = 'Y';
    if (saw_blue)   bands[i++] = 'B';
    if (i == 0)     bands[i++] = '-';
    bands[i] = '\0';

    CSLOG("saw   n=%3d dur=%4dms hue %3d..%-3d first=%3d bands=%-3s keep=%s%s",
          n, (int)(Brain.timer(msec) - t0), (int)lo, (int)hi, (int)first, bands,
          name(expected_color), (i > 1) ? "   <-- MULTI-BAND" : "");
  }
}

// ============================================================================
// The leading end
// ============================================================================

/*
 * leadingColor
 * Blocks for up to LEAD_SETTLE_MS + LEAD_SAMPLE_MS while the piece is in front
 * of the sensor, and returns the color of the end that entered first.
 *
 * Call it once, immediately after isNear() first goes true, with the intake
 * already slowed -- see sortTask.
 *
 * Returns PieceColor::None if the piece left before the window finished. The
 * caller passes those through: a partial reading of a two-tone piece is worse
 * than no reading, because acting on it flips correctly-oriented pieces.
 */
static PieceColor leadingColor() {
  wait(LEAD_SETTLE_MS, msec);
  if (!isNear()) {
    return PieceColor::None;
  }

  // Take the first band that two consecutive readings agree on, and stop.
  //
  // This replaced a majority vote over a fixed window, which the trace showed
  // was too slow to be safe: on a 147 ms crossing the window ran from 30 ms to
  // 80 ms, which is 20% to 54% of the way along the piece, so it straddled the
  // join between the two ends and split 3-2. Confirming and exiting usually
  // finishes around 20 ms in, which stays inside the leading end even when a
  // piece crosses quickly.
  PieceColor previous = PieceColor::None;
  for (int elapsed = 0; elapsed < LEAD_SAMPLE_MS; elapsed += 10) {
    if (!isNear()) break;
    PieceColor sample = classifyHue(hue());
    if (sample == previous) {
      CSLOG("lead   %s confirmed at +%dms", name(sample),
            LEAD_SETTLE_MS + elapsed);
      return sample;
    }
    previous = sample;
    wait(10, msec);
  }

  // No two consecutive readings agreed, so the sensor was looking at the join
  // the whole time and any answer would be a guess. Say so and let the piece
  // through: a wrong flip puts a correctly-oriented piece the wrong way round,
  // which is worse than leaving one unsorted. A trace full of these means
  // LEAD_SETTLE_MS is landing too far into the piece.
  CSLOG("lead   no two readings agreed within %dms   <-- UNSTABLE",
        LEAD_SAMPLE_MS);
  return PieceColor::None;
}

// ============================================================================
// The sorter
// ============================================================================

/*
 * sortTask
 * THREAD. Reads the leading end of each incoming piece. If that end is the
 * color we are keeping, the piece is already the right way round and passes
 * through at full speed. Otherwise the intake creeps until the piece reaches
 * post_flip_sensor, stops, fires the pin-swap piston to turn it around, and
 * resumes full speed after a short settle. If the piece never reaches the
 * sensor within TIME_LIMIT_MS, full speed resumes anyway.
 *
 * Drives the shared `power`, which cascade::manualControl() applies while R1
 * is held.
 */
static void sortTask() {
  // Brain-timer deadline before which a detection is treated as the piece we
  // just flipped, coming back around. See IGNORE_WINDOW_MS.
  double ignore_until = 0;

  while (true) {
    if (!isNear()) {
      wait(10, msec);
      continue;
    }

    if (Brain.timer(msec) < ignore_until) {
      CSLOG("pass   inside post-flip window, this is the piece we just flipped");
      ignore_until = 0;
      power = DEFAULT_POWER;
      while (isNear()) {
        wait(10, msec);
      }
      continue;
    }

    // Slow down before deciding, not after. The vote below takes about
    // LEAD_SETTLE_MS + LEAD_SAMPLE_MS, and at DEFAULT_POWER the piece would be
    // most of the way to the swapper before it finished. Pieces that turn out
    // to be correctly oriented pay this brief crawl and then resume -- that is
    // the price of reading the leading end properly rather than guessing from
    // a single tick.
    power = SLOW_POWER;
    PieceColor leading = leadingColor();

    if (leading == PieceColor::None) {
      CSLOG("pass   leading end unreadable, piece crossed too fast");
      power = DEFAULT_POWER;
      while (isNear()) {
        wait(10, msec);
      }
      continue;
    }

    if (leading == expected_color) {
      CSLOG("pass   leading end %s, already correct", name(leading));
      power = DEFAULT_POWER;
      while (isNear()) {
        wait(10, msec);
      }
      continue;
    }

    CSLOG("wrong  leading end %s, keeping %s -> flip", name(leading),
          name(expected_color));
    current_time = 0;
    bool arrived = false;
    while (current_time < TIME_LIMIT_MS) {
      // Ease from SLOW_POWER down to SLOWER_POWER after the initial window
      if (current_time >= SLOW_TO_SLOWER_MS) {
        power = SLOWER_POWER;
      }
      if (pieceAtFlip()) {
        arrived = true;
        break;
      }
      wait(10, msec);
    }

    if (arrived) {
      CSLOG("arrive t=%dms dist=%dmm", current_time,
            (int)post_flip_sensor.objectDistance(mm));

      // Back the piece off briefly to seat it before the flip
      power = REVERSE_POWER;
      wait(REVERSE_MS, msec);
      power = 0;
      wait(WAIT_TOFLIP_MS, msec);
      // Either stroke of the solenoid performs a swap, so the flip TOGGLES it
      // rather than always driving it to `false`. Always driving `false` meant
      // that a second flip arriving inside the watchdog's idle window commanded
      // a state the piston was already in: no stroke, no swap, and the piece
      // came out the way it went in. The trace caught exactly that, twice.
      bool moved = setSwap(!swap_state);
      CSLOG("piston -> %s%s", swap_state ? "true" : "false",
            moved ? "" : "   <-- NO CHANGE, piece will not flip");
      wait(SWAP_SETTLE_MS, msec);

      // Post-flip jog: nudge forward, then kick reverse to settle the piece
      power = POSTFLIP_FWD_POWER;
      wait(POSTFLIP_FWD_MS, msec);
      power = POSTFLIP_REV_POWER;
      wait(POSTFLIP_REV_MS, msec);

      // The jog can drag the piece back over the sensor. Suppress re-detection
      // for a bounded window rather than until the next detection, whenever
      // that happens to be -- the piece does not always come back at all.
      ignore_until = Brain.timer(msec) + IGNORE_WINDOW_MS;
    } else {
      CSLOG("TIMEOUT after %dms, last dist=%dmm (needed <%d) -- resuming full "
            "speed, piece passes unflipped",
            current_time, (int)post_flip_sensor.objectDistance(mm),
            (int)POSTFLIP_TRIGGER_MM);
    }
    power = DEFAULT_POWER;

    // Don't re-arm until this piece has cleared the color sensor
    while (isNear()) {
      wait(10, msec);
    }
    CSLOG("done   sensor clear, re-armed");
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
    if (pieceAtFlip()) {
      idle = 0;  // saw a piece -> restart the timer
    } else {
      idle += 10;
      if (idle >= TIME_LIMIT_MS) {
        // Commanded every tick once idle; setSwap only reports the edge, which
        // is the moment the next flip regains a piston stroke to work with.
        if (setSwap(true)) {
          CSLOG("piston true (watchdog retract after %dms idle) -- flips armed "
                "again",
                idle);
        }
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
  static thread monitor = thread(monitorTask);
  CSLOG("start: threads up");
}

}  // namespace colorsort
