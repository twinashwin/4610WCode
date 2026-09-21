/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/colorsort.cpp                                                  */
/*                                                                            */
/*  Watches the intake optical sensor and turns around any pin that arrives    */
/*  the wrong way round.                                                      */
/*                                                                            */
/*  Pins are two-tone and there are exactly four of them -- red/blue,          */
/*  yellow/blue, yellow/red, yellow/yellow -- each of which can come in either */
/*  orientation. BOTH ends are read as the pin crosses the sensor. The pair of */
/*  colors identifies which TYPE of pin this is; the one that arrived first    */
/*  says how it is oriented.                                                   */
/*                                                                            */
/*  The decision is then a table lookup, not a rule: colorsort_policy[] in     */
/*  config/tuning.cpp holds, for each pin type and each sort mode, the end we  */
/*  want LEADING -- or PieceColor::None for "leave this type alone". The pin   */
/*  is flipped only when the end we want is the one at the back.               */
/*                                                                            */
/*  That table is what the old leading-end-only rule could not express. It     */
/*  flipped every pin whose leading end was not our color, including pins with */
/*  no end of our color at all: a yellow/red pin on blue alliance came out     */
/*  non-blue whichever way round it went, so the whole ~1 s flip sequence was  */
/*  spent to change nothing.                                                   */
/*                                                                            */
/*  Every timing constant for the flip sequence is in the "Color sort"         */
/*  section of config/tuning.cpp -- that is where to tune if pieces are        */
/*  jamming, flipping twice, or not seating before the swap.                   */
/*                                                                            */
/*  See subsystems/colorsort.h for how this cooperates with the intake         */
/*  subsystem over the intake motor instead of owning it.                      */
/*                                                                            */
/*  There is a console trace, on by default. Set colorsort_log false in        */
/*  config/tuning.cpp to silence it. Read it when a piece does the wrong       */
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
// Reading the pin
// ============================================================================
//
// Pins are two-tone and arrive in either orientation, so identifying one means
// reading BOTH ends. readPin() stays on the pin for the whole crossing and
// records every color band it can confirm; the SET of those bands is the pin
// type, and the first one confirmed is the leading end.
//
// Taking the type from the set rather than from an ordered pair is deliberate.
// It does not care which end arrived first, and it is self-validating: no real
// pin is one-tone red or one-tone blue, so a crossing that only ever confirms
// red (or only blue) is proof that the far end was missed, and the pin is
// passed through instead of acted on. Only yellow/yellow is legitimately
// one-tone.
//
// Each band takes colorsort_confirm_ticks agreeing samples before it counts.
// The first reading of a crossing is still averaging in the empty intake behind
// the pin, and a single sample taken over the join between the two ends lands
// close to a coin flip -- which is exactly what the trace's MULTI-BAND lines
// showed.
//
// EVERY NUMBER this file works against -- the hue bands, the settle and confirm
// windows, the flip policy table, and the whole flip sequence's speeds and
// dwells -- is in the "Color sort" section of config/tuning.cpp, documented
// there. That is where to tune if pins are jamming, flipping twice, or not
// seating before the swap.

// ============================================================================
// State
// ============================================================================

// Which column of colorsort_policy[] the sorter reads. Named "expected" from
// when it was compared against the leading end directly.
static PieceColor expected_color = PieceColor::Blue;

// Our alliance's color, remembered separately so the driver's R1 override can
// return to it after Y has switched to sorting for yellow.
static PieceColor alliance_color = PieceColor::Blue;

static volatile double power = colorsort_default_power_pct;  // published to intake
static volatile double current_time = 0;       // ticked by timerTask

// Last pin the sorter managed to identify, for the debug screen. Held until the
// next readable pin so the screen shows the last one that crossed rather than
// blanking between pins.
static volatile PinType last_pin = PinType::Unknown;
static volatile PieceColor last_lead = PieceColor::None;

// Last value commanded to the pin-swap solenoid, so the trace can tell a stroke
// that actually moved the piston from one that re-commanded the state it was
// already in. init() commands true, so start there.
static volatile bool swap_state = true;

// ============================================================================
// Console logging
// ============================================================================

// Silenced by setting colorsort_log false in config/tuning.cpp.
//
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
    if (colorsort_log)                                                         \
      printf("[cs %7d] " fmt "\n", (int)Brain.timer(msec), ##__VA_ARGS__);     \
  } while (0)

/*
 * setSwap
 * pin_swap.set() with a record of what was last commanded. Returns true if this
 * call actually changed the commanded state.
 *
 * This exists because the flip always commands `false` while watchdogTask is the
 * only thing that commands `true`, and only after post_flip_sensor has been
 * clear for colorsort_time_limit_msec. Two wrong-color pieces arriving inside that window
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

PinType lastPin() { return last_pin; }

PieceColor lastLead() { return last_lead; }

// ============================================================================
// The flip policy
// ============================================================================

/*
 * desiredLead
 * The end we want LEADING for this pin type, under this sort mode.
 *
 * A linear scan of four rows, run once per pin. Deliberately not cached: the
 * brain's sort-policy screen writes straight into colorsort_policy[], and
 * re-reading here is what makes those edits take effect on the next pin with no
 * reboot. Same reasoning as cascade rebuilding its PID from the globals per
 * move.
 */
PieceColor desiredLead(PieceColor mode, PinType type) {
  for (int i = 0; i < COLORSORT_PIN_TYPES; i++) {
    if (colorsort_policy[i].type != type) {
      continue;
    }
    switch (mode) {
      case PieceColor::Red:  return colorsort_policy[i].red_alliance;
      case PieceColor::Blue: return colorsort_policy[i].blue_alliance;
      // Yellow is the driver's neutral mode. None should not reach here, but
      // the neutral column is the harmless answer if it does.
      default:               return colorsort_policy[i].neutral;
    }
  }
  // No row for this type -- PinType::Unknown, or a row deleted from the table.
  // None means "leave it alone", which is the safe answer either way.
  return PieceColor::None;
}

bool pinHasEnd(PinType type, PieceColor color) {
  switch (type) {
    case PinType::RedBlue:
      return color == PieceColor::Red || color == PieceColor::Blue;
    case PinType::YellowBlue:
      return color == PieceColor::Yellow || color == PieceColor::Blue;
    case PinType::YellowRed:
      return color == PieceColor::Yellow || color == PieceColor::Red;
    case PinType::YellowYellow:
      return color == PieceColor::Yellow;
    default:
      return false;
  }
}

// ============================================================================
// Reading the sensors
// ============================================================================

double hue() { return pin_color.hue(); }

bool isNear() { return pin_color.isNearObject(); }

/*
 * classifyHue
 * One hue sample to one band.
 *
 * RED IS TWO RANGES. Hue is an angle and red sits on the wrap, so the same red
 * end reads 8 on one crossing and 353 on the next. Testing only
 * `<= colorsort_red_max_hue` sent the high half into the Blue branch below --
 * which did not look like a color bug from the field, it looked like the sorter
 * flipping the wrong pins: a Yellow-Red pin whose red end read 353 identified as
 * Yellow-Blue and took that row's policy instead of its own.
 *
 * Both edges are in config/tuning.cpp, with the sizing argument.
 */
PieceColor classifyHue(double hueDeg) {
  if (hueDeg <= colorsort_red_max_hue || hueDeg >= colorsort_red_min_hue) {
    return PieceColor::Red;
  } else if (hueDeg <= colorsort_yellow_max_hue) {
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
  return post_flip_sensor.objectDistance(mm) < colorsort_flip_trigger_mm;
}

const char* name(PieceColor color) {
  switch (color) {
    case PieceColor::Red:    return "Red";
    case PieceColor::Yellow: return "Yellow";
    case PieceColor::Blue:   return "Blue";
    default:                 return "None";
  }
}

const char* name(PinType type) {
  switch (type) {
    case PinType::RedBlue:      return "Red-Blue";
    case PinType::YellowBlue:   return "Yellow-Blue";
    case PinType::YellowRed:    return "Yellow-Red";
    case PinType::YellowYellow: return "Yellow-Yellow";
    default:                    return "Unknown";
  }
}

/*
 * pinTypeFor
 * The pin type implied by a set of confirmed color bands.
 *
 * Only four sets are real pins. Everything else is a failed read and comes back
 * Unknown, which the sorter passes through:
 *
 *   {R} or {B} only   Impossible -- no pin is one-tone red or one-tone blue, so
 *                     the far end never got confirmed. Usually the pin crossed
 *                     faster than the read window; lower colorsort_read_power_pct.
 *   {R,Y,B}           All three bands in one crossing. The sensor sat over the
 *                     join long enough to confirm a phantom middle band; raise
 *                     colorsort_confirm_ticks.
 *   {}                Nothing confirmed at all.
 */
static PinType pinTypeFor(bool saw_red, bool saw_yellow, bool saw_blue) {
  if (saw_red && saw_blue && !saw_yellow) return PinType::RedBlue;
  if (saw_yellow && saw_blue && !saw_red) return PinType::YellowBlue;
  if (saw_yellow && saw_red && !saw_blue) return PinType::YellowRed;
  if (saw_yellow && !saw_red && !saw_blue) return PinType::YellowYellow;
  return PinType::Unknown;
}

// ============================================================================
// Setup
// ============================================================================

void init() {
  power = colorsort_default_power_pct;

  // LED on at full power so hue readings do not depend on ambient light.
  // A short integration time keeps the reading fresh enough for a piece moving
  // through the intake.
  pin_color.setLight(ledState::on);
  pin_color.setLightPower(100, pct);
  pin_color.integrationTime(colorsort_integration_msec);

  setSwap(true);  // retract the solenoid at start
  // The integration time is echoed because it sets the floor on how short a
  // crossing can be and still produce a trustworthy hue -- read it next to the
  // dur= field on the monitor lines below.
  CSLOG("init: keep=%s bands R<=%d|R>=%d Y<=%d integration=%dms",
        name(expected_color), (int)colorsort_red_max_hue, (int)colorsort_red_min_hue,
        (int)colorsort_yellow_max_hue, (int)colorsort_integration_msec);
  // Echo the policy column in force, so a pin that does not get flipped can be
  // traced to the table without guessing what the table currently says.
  for (int i = 0; i < COLORSORT_PIN_TYPES; i++) {
    CSLOG("init: %-13s -> want %s leading",
          name(colorsort_policy[i].type),
          name(desiredLead(expected_color, colorsort_policy[i].type)));
  }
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
 *                        dur= at or under colorsort_integration_msec means the hue is one
 *                        smeared reading of whatever was in that window, not a
 *                        measurement of the piece.
 *
 *   bands=RY, YB, RB     Exactly what a two-tone pin should look like. This is
 *                        the normal line, not a fault -- the sorter needs both
 *                        bands to know which pin it has.
 *
 *   bands=RYB            All three in one crossing. One of them is a phantom,
 *                        read while the lens straddled the join between the two
 *                        ends. raw= will say Unknown and the pin passes through.
 *                        Raise colorsort_confirm_ticks so a band has to hold for
 *                        longer before it counts.
 *
 *   bands=R or bands=B   Only one band, and not yellow. No pin is one-tone red
 *                        or one-tone blue, so the far end was missed entirely.
 *                        Usually the crossing was too short -- compare dur=
 *                        against colorsort_integration_msec.
 *
 *   raw= disagrees with  raw= is inferred from unconfirmed samples, so it sees
 *   the sorter's type    bands the sorter refused to believe. Where the two
 *                        disagree, colorsort_confirm_ticks is the difference.
 *
 *   hue span near 360    Hue wrapped through zero, which reds do. Both sides of
 *   (e.g. 3..357)        the wrap classify as Red -- see classifyHue() and
 *                        colorsort_red_min_hue -- so this is a normal red end,
 *                        not a fault. It IS worth checking that the low and high
 *                        samples sit inside colorsort_red_max_hue and
 *                        colorsort_red_min_hue respectively; anything landing in
 *                        the gap between them reads as blue.
 */
static void monitorTask() {
  while (true) {
    if (!isNear()) {
      wait(colorsort_monitor_tick_msec, msec);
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
      wait(colorsort_monitor_tick_msec, msec);
    }

    char bands[4];
    int i = 0;
    if (saw_red)    bands[i++] = 'R';
    if (saw_yellow) bands[i++] = 'Y';
    if (saw_blue)   bands[i++] = 'B';
    if (i == 0)     bands[i++] = '-';
    bands[i] = '\0';

    // The type here is inferred from RAW samples, with no confirm requirement,
    // so it is noisier than the one sortTask decides on. Where the two disagree
    // for the same pin, colorsort_confirm_ticks is what separates them.
    CSLOG("saw   n=%3d dur=%4dms hue %3d..%-3d first=%3d bands=%-3s raw=%-13s "
          "keep=%s%s",
          n, (int)(Brain.timer(msec) - t0), (int)lo, (int)hi, (int)first, bands,
          name(pinTypeFor(saw_red, saw_yellow, saw_blue)), name(expected_color),
          (i > 1) ? "   <-- MULTI-BAND" : "");
  }
}

// ============================================================================
// Identifying the pin
// ============================================================================

// What one crossing of the optical sensor told us about the pin.
struct PinReading {
  PieceColor lead;   // first band confirmed -- the end that arrived first
  PieceColor trail;  // last band confirmed -- the end at the back
  PinType type;      // from the SET of confirmed bands, so order-independent
  double dur_ms;     // how long the read ran, excluding the settle
  bool cut_short;    // stopped early: the pin reached the flip point
};

/*
 * readPin
 * Blocks while the pin crosses the sensor and reports which type it is and
 * which way round.
 *
 * Call it once, immediately after isNear() first goes true, with the intake
 * already slowed to colorsort_read_power_pct -- see sortTask.
 *
 * Returns type PinType::Unknown when the crossing did not confirm a legal pair
 * of ends. The caller passes those through untouched: a partial reading is
 * worse than no reading, because acting on one turns correctly-oriented pins
 * around.
 *
 * Ends early, with whatever it has, when the pin reaches post_flip_sensor.
 * Past that point there is no runway left to stage a flip, so continuing to
 * read would only delay the decision until it could not be acted on.
 *
 * A pin left parked at post_flip_sensor by intake::loadUntilPiece() will cut
 * every read short at the first tick, so the pin behind it comes back Unknown
 * and passes through unsorted. That is the safe failure -- the alternative is
 * staging a flip against a pin that is not the one we just read -- and the
 * trace calls it out as CUT SHORT.
 */
static PinReading readPin() {
  PinReading r;
  r.lead = PieceColor::None;
  r.trail = PieceColor::None;
  r.type = PinType::Unknown;
  r.dur_ms = 0;
  r.cut_short = false;

  wait(colorsort_lead_settle_msec, msec);
  if (!isNear()) {
    CSLOG("pin    gone before the settle finished   <-- TOO FAST");
    return r;
  }

  bool saw_red = false, saw_yellow = false, saw_blue = false;

  // A band counts only once colorsort_confirm_ticks samples in a row agree on
  // it. `run` is how many consecutive samples the current candidate has, and it
  // is compared with == rather than >= so a long stretch of one color confirms
  // once instead of every tick.
  PieceColor candidate = PieceColor::None;
  int run = 0;

  while (isNear() && r.dur_ms < colorsort_read_max_msec) {
    PieceColor sample = classifyHue(hue());
    run = (sample == candidate) ? run + 1 : 1;
    candidate = sample;

    if (run == colorsort_confirm_ticks) {
      switch (sample) {
        case PieceColor::Red:    saw_red = true; break;
        case PieceColor::Yellow: saw_yellow = true; break;
        default:                 saw_blue = true; break;
      }
      if (r.lead == PieceColor::None) {
        r.lead = sample;
      }
      r.trail = sample;
    }

    if (pieceAtFlip()) {
      r.cut_short = true;
      break;
    }

    wait(colorsort_tick_msec, msec);
    r.dur_ms += colorsort_tick_msec;
  }

  r.type = pinTypeFor(saw_red, saw_yellow, saw_blue);

  CSLOG("pin    lead=%-6s trail=%-6s type=%-13s dur=%4dms%s", name(r.lead),
        name(r.trail), name(r.type), (int)r.dur_ms,
        r.cut_short ? "   <-- CUT SHORT, pin reached the flip point" : "");

  return r;
}

// ============================================================================
// The sorter
// ============================================================================

/*
 * sortTask
 * THREAD. Identifies each incoming pin, looks up which end the policy wants
 * leading, and flips the pin only if that end is currently at the back.
 *
 * Everything that is NOT a flip -- an unreadable pin, a pin type the policy
 * leaves alone, a pin already the right way round -- resumes full speed
 * immediately. For a flip, the intake creeps until the pin reaches
 * post_flip_sensor, stops, fires the pin-swap piston to turn it around, and
 * resumes full speed after a short settle. If the pin never reaches the sensor
 * within colorsort_time_limit_msec, full speed resumes anyway.
 *
 * Drives the shared `power`, which intake::manualControl() applies while R1
 * is held.
 */
static void sortTask() {
  // Brain-timer deadline before which a detection is treated as the piece we
  // just flipped, coming back around. See colorsort_ignore_window_msec.
  double ignore_until = 0;

  while (true) {
    if (!isNear()) {
      wait(colorsort_tick_msec, msec);
      continue;
    }

    if (Brain.timer(msec) < ignore_until) {
      CSLOG("pass   inside post-flip window, this is the piece we just flipped");
      ignore_until = 0;
      power = colorsort_default_power_pct;
      while (isNear()) {
        wait(colorsort_tick_msec, msec);
      }
      continue;
    }

    // Slow down before deciding, not after. readPin() stays on the pin for the
    // whole crossing so it can see both ends, and at colorsort_default_power_pct
    // the pin would be past the swapper before it finished. Pins that turn out
    // to need nothing pay this brief crawl and then resume -- that is the price
    // of identifying the pin properly rather than guessing from a single tick.
    power = colorsort_read_power_pct;
    PinReading pin = readPin();

    // ----- Decide -----
    //
    // Four ways to pass and one to flip. Every pass path is identical below the
    // log line, so the reason is in the message rather than in the control flow.
    PieceColor want = desiredLead(expected_color, pin.type);
    const char* pass_reason = 0;

    if (pin.type == PinType::Unknown) {
      pass_reason = "pin type unreadable";
    } else if (want == PieceColor::None) {
      pass_reason = "policy leaves this type alone";
    } else if (!pinHasEnd(pin.type, want)) {
      // The policy asks for an end this pin does not have, so no flip could
      // ever satisfy it. That is a bad cell in colorsort_policy[], not a bad
      // pin -- fix the table rather than the tuning.
      pass_reason = "policy wants an end this pin does not have"
                    "   <-- POLICY IMPOSSIBLE";
    } else if (want == pin.lead) {
      pass_reason = "already the right way round";
    }

    // Only remember pins we actually identified, so the debug screen keeps
    // showing the last real pin instead of blanking on a bad read.
    if (pin.type != PinType::Unknown) {
      last_pin = pin.type;
      last_lead = pin.lead;
    }

    if (pass_reason != 0) {
      CSLOG("pass   %s lead=%s want=%s: %s", name(pin.type), name(pin.lead),
            name(want), pass_reason);
      power = colorsort_default_power_pct;
      while (isNear()) {
        wait(colorsort_tick_msec, msec);
      }
      continue;
    }

    CSLOG("wrong  %s lead=%s, want %s leading -> flip", name(pin.type),
          name(pin.lead), name(want));
    current_time = 0;
    bool arrived = false;
    // The read left the intake at colorsort_read_power_pct, which is tuned for
    // holding the pin under the lens rather than for covering the last of the
    // run-up. Pick the approach speed back up now that the decision is made.
    power = colorsort_slow_power_pct;
    while (current_time < colorsort_time_limit_msec) {
      // Ease from colorsort_slow_power_pct down to colorsort_slower_power_pct after the initial window
      if (current_time >= colorsort_slow_to_slower_msec) {
        power = colorsort_slower_power_pct;
      }
      if (pieceAtFlip()) {
        arrived = true;
        break;
      }
      wait(colorsort_tick_msec, msec);
    }

    if (arrived) {
      CSLOG("arrive t=%dms dist=%dmm", (int)current_time,
            (int)post_flip_sensor.objectDistance(mm));

      // Back the piece off briefly to seat it before the flip
      power = colorsort_reverse_power_pct;
      wait(colorsort_reverse_msec, msec);
      power = 0;
      wait(colorsort_wait_to_flip_msec, msec);
      // Either stroke of the solenoid performs a swap, so the flip TOGGLES it
      // rather than always driving it to `false`. Always driving `false` meant
      // that a second flip arriving inside the watchdog's idle window commanded
      // a state the piston was already in: no stroke, no swap, and the piece
      // came out the way it went in. The trace caught exactly that, twice.
      bool moved = setSwap(!swap_state);
      CSLOG("piston -> %s%s", swap_state ? "true" : "false",
            moved ? "" : "   <-- NO CHANGE, piece will not flip");
      wait(colorsort_swap_settle_msec, msec);

      // Post-flip jog: nudge forward, then kick reverse to settle the piece
      power = colorsort_postflip_fwd_power_pct;
      wait(colorsort_postflip_fwd_msec, msec);
      power = colorsort_postflip_rev_power_pct;
      wait(colorsort_postflip_rev_msec, msec);

      // The jog can drag the piece back over the sensor. Suppress re-detection
      // for a bounded window rather than until the next detection, whenever
      // that happens to be -- the piece does not always come back at all.
      ignore_until = Brain.timer(msec) + colorsort_ignore_window_msec;
    } else {
      CSLOG("TIMEOUT after %dms, last dist=%dmm (needed <%d) -- resuming full "
            "speed, piece passes unflipped",
            (int)current_time, (int)post_flip_sensor.objectDistance(mm),
            (int)colorsort_flip_trigger_mm);
    }
    power = colorsort_default_power_pct;
    // testing a macro rn
    if (pieceAtFlip()) {
      wait(100, msec);
      power = -25;
      wait(250, msec);
    }
    // Don't re-arm until this piece has cleared the color sensor
    while (isNear()) {
      wait(colorsort_tick_msec, msec);
    }


    
    CSLOG("done   sensor clear, re-armed");
  }
}

// Ticks the timer used to bound each sort attempt.
static void timerTask() {
  while (true) {
    current_time += colorsort_tick_msec;
    wait(colorsort_tick_msec, msec);
  }
}

/*
 * watchdogTask
 * THREAD. Retracts the pin-swap piston once post_flip_sensor has seen nothing
 * for colorsort_time_limit_msec. Any detection restarts the timer, so the piston stays
 * extended as long as pieces keep passing through.
 */
static void watchdogTask() {
  double idle = 0;
  while (true) {
    if (pieceAtFlip()) {
      idle = 0;  // saw a piece -> restart the timer
    } else {
      idle += colorsort_tick_msec;
      if (idle >= colorsort_time_limit_msec) {
        // Commanded every tick once idle; setSwap only reports the edge, which
        // is the moment the next flip regains a piston stroke to work with.
        if (setSwap(true)) {
          CSLOG("piston true (watchdog retract after %dms idle) -- flips armed "
                "again",
                (int)idle);
        }
      }
    }
    wait(colorsort_tick_msec, msec);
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
