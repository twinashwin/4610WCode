/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.cpp                                                    */
/*                                                                            */
/*  The cascade lift: height sensing, the non-blocking height PID and its      */
/*  worker thread, the drop-to-pin routine, and the driver's manual L1/L2      */
/*  loop.                                                                     */
/*                                                                            */
/*  Lift motors only. intake_motor belongs to subsystems/intake.cpp now that   */
/*  the ratchet between them is gone.                                         */
/*                                                                            */
/*  HEIGHT COMES FROM BOTH SENSORS. The encoders carry it -- they never go     */
/*  blind -- and the lidar re-anchors them whenever its reading is one it can  */
/*  be trusted on. Three tests decide that: the sensor reports something, the  */
/*  reading is inside cascade_lidar_min_in..max_in, and it agrees with the     */
/*  encoder to within LIDAR_JUMP_IN. That last one exists because the beam     */
/*  also sees a fixed object at ~5.3" once the cascade is up past ~11", and    */
/*  reports it as perfectly valid -- see the notes at LIDAR_JUMP_IN below.     */
/*                                                                            */
/*  Blocks marked "LIDAR (disabled)" are the older sensor-only implementation, */
/*  kept commented rather than deleted. They are history, not the current      */
/*  design -- syncFromLidar() replaced all of them.                            */
/*                                                                            */
/*  See subsystems/cascade.h for the height convention, the ownership rules,   */
/*  and the public API. Gains live in config/tuning.cpp.                       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "pid.h"
#include "subsystems/cascade.h"
#include <cmath>

namespace cascade {

// ============================================================================
// Limits
// ============================================================================

// Physical travel limit, in the fused height's units. The hard stop is 23.6
// motor revolutions from the floor, which at cascade_in_per_rev and the lidar's
// ~1.3" offset puts it near 33; this sits below that so the PID cannot stall
// the motors at full volts against the stop.
//
// Most of that range is dead-reckoned: the lidar is only trusted below
// cascade_lidar_max_in (13). That is fine for a ceiling -- it only has to be
// approximately right, and being early costs nothing.
static const double MAX_HEIGHT_IN = 50;

// ----- The bottom limit -----
//
// The lift hangs from a string on a winch. Drive down after it is already on
// the ground and the string pays out its slack and re-wraps the other way
// around the spool, which hauls the lift back UP.
//
// THE LIMIT SWITCH IS THE BOTTOM. cascade_bottom closes when the lift lands on it,
// and that is the whole answer -- an unambiguous physical measurement that no
// sensor reading, drift, or offset can argue with.
//
// It replaced a stack of proxies, every one of which failed in a logged run:
// the fused height read 0.43" with the lift 4.96" up and stopped a descent four
// inches short; the encoder's floor reference drifted five revolutions in a
// single cycle; the lidar ranges on an intermediate stage above 13". None of
// that machinery is needed to answer "is it down" any more.

// How long the limit switch must read released before we believe it. Instant on the
// PRESS -- the whole point is to stop the moment it closes -- but a mechanical
// switch bounces, and a bounce read as "released" would let a down command
// through for a tick.
static const double LIMIT_RELEASE_MS = 50;

// Backstop, in raw motor revolutions BELOW the last confirmed floor. Only fires
// if the limit switch did not, so it sits well clear: a stuck-open switch is the one
// failure that would otherwise unspool the string with nothing watching.
//
// Deliberately generous. It must never be the thing that stops a normal
// descent, because a limit that fires before the limit switch is exactly the
// "it stops early" problem the limit switch exists to end.
static const double BOTTOM_BACKSTOP_REV = 0.75;

// ----- Pre-switch bottom -----
//
// What decides the bottom until cascade_limit_installed is set. Both of these
// go away with the flag; they are here so the lift is not left unprotected
// while the switch is still a placeholder.

// The bottom as the LIDAR reads it, which is how it is decided whenever the
// sensor can see the lift. It reads 0.04 with the lift on the ground and tracks
// smoothly up, so this is very nearly a plain height above the floor.
static const double BOTTOM_STOP_LIDAR_IN = 0.75;

// The bottom as the FUSED height reads it. Last resort, used only when the
// lidar is blind, and the least trustworthy of the three: it has read 0.43"
// with the lift sitting 4.96" up and stopped a descent four inches short.
static const double BOTTOM_STOP_IN = 0.5;

// ============================================================================
// SLACK DETECTION (removed)
//
// There used to be a third bottom stop here: watch the motor current while
// descending, and call it slack -- landed, or a stage bound mid-travel -- when
// the load collapsed. The idea was sound and the signal was not. Measured on a
// real descent it drew ~0.45 A while lowering the lift against gravity and
// ~0.68 A holding station, i.e. LESS current carrying the load than not, which
// is the opposite of what the detector assumes. cascade_slack_amps was left at
// 0 (disabled) because no threshold separates those two, so the code never ran.
//
// What is lost with it: a stage binding partway down is no longer detected. The
// limit switch cannot see that -- the lift never reaches it -- so the only thing
// left underneath is BOTTOM_BACKSTOP_REV, which catches the string paying out
// but only 0.75 rev after it starts. If that failure comes back, motor current
// is still the right signal; it needs a sensor that can actually resolve it.
// ============================================================================

// ----- Descending to the floor -----
//
// A target this low means "go to the bottom" rather than "hold this height".
static const double FLOOR_TARGET_IN = 0.5;

// There is deliberately NO approach profile. A descent to the floor is full
// volts until the limit switch closes, then stop -- both for an auton moveTo(0) and
// for the driver holding L1.
//
// This replaced a two-phase profile that decelerated into the last few inches.
// That only ever existed because the stop was a guess at a height, and arriving
// at a guess quickly meant overshooting it. With a physical switch there is
// nothing to overshoot: the lift is stopped by the fact of touching the floor,
// not by an estimate of when it will.
//
// The cost is that it lands at speed -- the lift free-falls at roughly 16 in/s
// and the motors do not slow it much (measured 654 rpm against a 600 rpm free
// speed), so the limit switch takes that impact every descent. If the switch or the
// mounting starts suffering, an approach ramp is the fix, not a softer stop.

// ----- Re-seating after an overshoot -----
//
// Landing at speed means the stop is not instant. The motors are cut the tick
// the switch closes, but the lift and the spool carry on for a moment and can
// push straight past the actuation point -- at which point the switch OPENS
// again. Two things go wrong when it does: the bottom is lost, and the down
// command is no longer refused, so the next tick drives the lift FURTHER past
// it. The overshoot feeds itself.
//
// So a landing is LATCHED, and if the switch is not still closed the lift creeps
// back UP until it closes again. Coming at the actuation point slowly from below
// also makes the stop repeatable: it ends on the switch's own edge rather than
// wherever the momentum happened to leave it, and updateLimit() re-zeroes the
// encoder floor there.

// Creep voltage. "Slowly", but it still has to beat gravity -- holding the lift
// takes ~2.7 V near the bottom, so anything under that just sits there. This is
// deliberately only a little above it.
static const double RESEAT_VOLTS = 4;

// Give up if the switch never comes back. A switch that has broken or come off
// its mount would otherwise have the lift creeping up indefinitely.
static const double RESEAT_TIMEOUT_MS = 1500;

// If the lift is this far above where the switch last fired, it did not
// overshoot -- somebody lifted it, or the string re-wrapped. Creeping further up
// would be exactly the wrong answer, so the landing is dropped instead.
static const double RESEAT_MAX_RISE_REV = 1.0;

// How long the switch has to stay closed before a descent counts as finished.
// This is the window the overshoot happens in: end the move the instant the
// switch first closes and the lift coasts off it with nothing left watching.
static const double LAND_SETTLE_MS = 250;

// ============================================================================
// LIDAR (disabled) -- limits
//
// HISTORY, not current design. These are from when the lidar was the only
// height source, and every one of them exists to guess what the lift was doing
// while the sensor could not see it. The encoders removed the need: the bottom
// limit is now one comparison against BOTTOM_STOP_IN, and a dropout anywhere
// just falls through to dead reckoning.
//
// Note the "~3 inch bottom blind zone" these assume was never measured on this
// robot -- a logged run showed the sensor tracking smoothly from 0.04" up. See
// cascade_lidar_min_in.
// ============================================================================

// // Below this height, an invalid reading means the claw is sitting on top of
// // the lidar (closer than its minimum range), i.e. the cascade is at 0 -- not
// // that the sensor lost its target.
// static const double BOTTOM_BLIND_IN = 3;
//
// // How long the sensor may stay lost, up high, before a PID move gives up
// // rather than drive blind on a stale reading.
// static const double SENSOR_LOST_LIMIT_MS = 1000;
//
// // How long the lidar may stay blind DURING A DESCENT before we call it the
// // bottom. Its only blind spot on the way down is the bottom itself, so a
// // sustained dropout while descending means we are on the floor. The main
// // tunable: too high and the lift over-travels before stopping, too low and
// // one dropped sample latches early.
// static const double BOTTOM_CONFIRM_MS = 150;
//
// // A valid reading above this clears the latch -- comfortably above the ~3"
// // blind zone, so a marginal reading at the floor cannot unlatch us.
// static const double BOTTOM_CLEAR_IN = 4;
//
// // If the height climbs this much above the lowest point of a descent that
// // has already reached the bottom region, the string is re-spooling. A
// // backstop for the case the blind-time test above somehow misses.
// static const double REWIND_RISE_IN = 0.75;
//
// // Only calibrate the encoder off lidar readings above this height: marginal
// // readings from inside the blind zone must not be allowed to set the zero.
// static const double ENC_CAL_MIN_IN = 4;
//
// // How much lidar-visible travel one live in/rev measurement needs. Long
// // enough that sensor noise and one-tick timing skew don't dominate.
// static const double ENC_SCALE_MOVE_IN = 3;
//
// // ----- Manual descent handoff -----
// // Where the ramp handed off to an open-loop crawl. Closed-loop control could
// // not survive the last few inches: below BOTTOM_BLIND_IN height() reported 0
// // and the PID -- seeing no error, plus cascade_kf -- pushed the lift back UP
// // off the floor, at which point a real reading returned and it dived again.
// // That oscillation was the bounce. On encoders there is no blind zone to
// // hand off to, so the ramp simply runs to 0.
// static const double MANUAL_CRAWL_FROM_IN = 4;
// static const double MANUAL_CRAWL_VOLTS = 4;
//
// // A nudge down after a floor move settled inside the PID's tolerance without
// // the bottom latch firing, so "home" always ended latched. Deliberately gone:
// // the bottom is now derived from the encoder rather than latched, and pushing
// // into the floor to prove we are there is exactly what unspools the string.
// static const double FLOOR_SETTLE_MS = 300;
// static const double FLOOR_SETTLE_VOLTS = 2;

// ============================================================================
// Move-command state
//
// The command handoff protocol. A caller writes the target and bumps cmd_gen;
// the worker latches the generation it started on and abandons the move the
// moment cmd_gen changes underneath it or cancelled goes true. `volatile`
// because these cross threads.
// ============================================================================

static volatile double timeout_ms = 3000;
static volatile double max_volts = 12;
static volatile int cmd_gen = 0;          // bumped by each new command
static volatile bool cancelled = false;
static volatile double target_in = 0;
static volatile double last_output = 0;   // telemetry for tuning
static volatile bool pid_active = false;  // true while the PID owns the motors

// ============================================================================
// Reading the lift: two sensors, one height
//
// Neither sensor is good everywhere, and each is good where the other is not.
//
//   LIDAR   absolute, but blind below cascade_lidar_min_in (the claw sits
//           inside its minimum range) and untrustworthy above
//           cascade_lidar_max_in (the cascade bends under its own weight near
//           full extension and the beam wanders off the target).
//   ENCODER never blind, but relative: zeroHeight() sets its origin once at
//           pre-auton, and any slip or over-travel moves it for good.
//
// So the encoder CARRIES the height and the lidar CORRECTS it. height() is
// always the encoder estimate, and syncFromLidar() drags its offset toward what
// the lidar says whenever the lidar reading is inside its good band.
//
// Why not just return the lidar inside the band and the encoder outside it:
// the two never agree perfectly, so switching sources would STEP the height at
// the boundary, and a step is exactly what a kd of 18 turns into a large
// spurious output kick. Correcting the offset instead keeps the signal
// continuous and monotonic through the handoff in both directions.
//
// UNITS: everything here is in LIDAR inches, because that is the scale every
// auton height was written against. cascade_in_per_rev converts encoder
// revolutions into that same scale, so the two agree by construction.
// ============================================================================

// height() == revolutions() * cascade_in_per_rev + enc_offset_in.
static volatile double enc_offset_in = 0;

// True while the last sync had a usable lidar reading -- i.e. the height is
// currently anchored rather than dead-reckoned. Telemetry only.
static volatile bool lidar_anchored = false;

// (manualControl() used to run its own descent PID and had to be tracked here
// so syncFromLidar() would not snap a correction into it. It is open loop now --
// full volts until the limit switch -- so there is no loop left to disturb.)

// Dropout bookkeeping, for diagnosing the sensor rather than the control loop.
static volatile int lidar_dropouts = 0;
static bool lidar_was_valid = false;

// False-target bookkeeping. reject_since_ms is when the current run of
// disagreeing readings started, last_reject_in the previous one, so the run can
// be broken the moment the readings stop agreeing with each other.
static volatile int lidar_rejects = 0;
static double reject_since_ms = -1;
static double last_reject_in = 0;

// Corrections smaller than this are applied at once: they are within the noise
// the two sensors always disagree by, and ramping them would never converge.
static const double SYNC_SNAP_IN = 0.3;

// Ceiling on how fast a larger correction is fed in DURING a move, in inches
// per second. 2 in/s is 0.02" per tick, which is a ~0.36 V kick through
// cascade_kd -- small enough to disappear into the move.
static const double SYNC_RATE_IN_S = 2;

// ----- Rejecting the false target -----
//
// The beam does not only see the lift. Once the cascade is up past ~11" a
// second object comes into view at a FIXED ~5.3" from the sensor, and the
// sensor alternates between the two sample to sample -- reporting both as
// perfectly valid, with det=1 and no dropout at all. Logged: readings flipping
// between 5.28 and 25.08 every 50 ms while the lift sat still.
//
// The encoder is what distinguishes them: it is smooth, and the lift cannot
// teleport between two ticks, so a reading that disagrees with the dead-
// reckoned height by more than LIDAR_JUMP_IN is not a measurement of the lift.
//
// SIZING IT, ROUND ONE: 3" was too loose and got the estimate CAPTURED. A false
// reading only 3.1" off slipped through on one tick, dragged the offset 3"
// toward the wrong target, and from there the wrong target was inside the gate
// and the real one outside it. That was before the signal-strength filter,
// which now rejects those readings on their own.
//
// ROUND TWO: 1.5 was then too tight. The encoder drifts a couple of inches over
// a cycle, and once the fused height was 2" out, GOOD readings -- strong
// returns, right target -- were being thrown away, so nothing could correct it.
// A logged descent spent 11 seconds locked out that way before the resync
// below finally broke the deadlock.
//
// 2.5 sits between the largest honest disagreement seen (~2") and the smallest
// false-target error, and the size filter is the real defence now.
static const double LIDAR_JUMP_IN = 2.5;

// The catch with any such gate: if the ENCODER is the one that is wrong -- a
// slipped string, a bad zero -- it would reject the truth forever and quietly
// lose the absolute reference. So a disagreement that persists this long, with
// the readings staying consistent with EACH OTHER, is taken at face value and
// re-anchors the encoder. The false target cannot fake this, because it keeps
// getting interrupted by the real one.
static const double LIDAR_RESYNC_MS = 3000;
static const double LIDAR_STABLE_IN = 1.0;

// How much lidar-visible travel one live in/rev measurement needs. Long enough
// that sensor noise and one-tick timing skew don't dominate the ratio.
static const double SCALE_WINDOW_IN = 3;

// Rolling window for that measurement, and its result. TUNING ONLY -- nothing
// in the control path reads it. This is how cascade_in_per_rev gets measured in
// lidar inches: the lidar reports the travel, the encoders report the
// revolutions, and this divides one by the other.
static double scale_ref_rev = 0, scale_ref_in = 0;
static bool scale_ref_set = false;
static volatile double measured_in_per_rev = 0;

// Where the floor sits, in motor revolutions. zeroHeight() puts it at 0; a
// confirmed landing moves it, which is the only thing that ever does.
static volatile double rev_floor = 0;

// The debounced bottom limit switch. See updateLimit().
static volatile bool bottom_pressed = false;

// When the switch last closed, for the settle window that outlasts an
// overshoot. -1 = it has not closed since the last release.
static double press_since_ms = -1;

// The landing latch: the switch has closed since the last up command. Tracked
// separately from bottom_pressed because an overshoot re-OPENS the switch, and
// the lift is very much still at the bottom when it does.
static volatile bool landed = false;

// True while creeping back up to re-close the switch after an overshoot.
static volatile bool reseat_active = false;
static double reseat_since_ms = -1;

void zeroHeight() {
  left_cascade.resetPosition();
  right_cascade.resetPosition();
  enc_offset_in = 0;
  rev_floor = 0;
  landed = false;
  reseat_active = false;
  reseat_since_ms = -1;
  press_since_ms = -1;
  lidar_anchored = false;
}

double floorRev() { return rev_floor; }
bool limitPressed() { return bottom_pressed; }
bool reseating() { return reseat_active; }

double motorAmps() {
  return (fabs(left_cascade.current(amp)) + fabs(right_cascade.current(amp))) / 2.0;
}

/*
 * revolutions
 * Cascade motor position in revolutions, counting UP as positive. Raising the
 * lift is spin(reverse) (see the height convention in cascade.h), so the
 * reported position falls as the lift rises -- hence the negation.
 *
 * The two motors are averaged. They are on the same shaft, so they should agree
 * to within backlash; averaging costs nothing and survives one flaky encoder
 * better than trusting either alone.
 *
 * Public because this is the raw number you read off the debug screen to
 * measure cascade_in_per_rev.
 */
double revolutions() {
  double deg = (left_cascade.position(degrees) + right_cascade.position(degrees)) / 2.0;
  return -deg / 360.0;
}

double height() { return revolutions() * cascade_in_per_rev + enc_offset_in; }

bool sensorValid() {
  // The V5 distance sensor reports ~9999 mm when it sees no object, which
  // would look like a 390" error and slam the lift at full volts.
  return cascade_height_sensor.isObjectDetected() &&
         cascade_height_sensor.objectDistance(mm) < 9000;
}

double lidarInches() {
  if (!sensorValid()) return -1;  // sentinel: nothing to report
  return cascade_height_sensor.objectDistance(distanceUnits::in);
}

bool lidarAnchored() { return lidar_anchored; }

/*
 * syncFromLidar
 * Pull the encoder's offset toward the lidar, but only while the lidar is
 * inside its good band. Called once per tick from driveLift(), i.e. whenever
 * anything is commanding the motors -- the only time the reference can drift.
 *
 * Four things have to be true before a reading is believed, because a "valid"
 * reading is not the same as a reading OF THE LIFT:
 *   1. the sensor reports something at all              (sensorValid)
 *   2. it is inside the band we trust                   (cascade_lidar_min/max)
 *   3. the return is strong enough to be the lift       (cascade_lidar_min_size)
 *   4. it is near where the encoder says we are         (LIDAR_JUMP_IN)
 *
 * All four exist because the cascade's own intermediate stage rises into the
 * beam and gets ranged instead -- reported as perfectly valid, at a plausible
 * height, moving at half the right speed. (2) keeps us out of the region where
 * that happens at all, (3) catches it by reflection strength, and (4) catches
 * it by physics. Three checks for one failure is deliberate: (4) alone was
 * tried and a single reading that slipped through captured the estimate for the
 * rest of the run.
 *
 * The rate limit only matters mid-move. With no move running there is no
 * derivative history to upset, so the correction goes in at once and the next
 * move starts from an anchored height.
 */
static void syncFromLidar() {
  if (!sensorValid()) {
    // Count the valid->invalid edges. Sampling the flag from a log thread can
    // miss a dropout shorter than its interval; a counter cannot, so this is
    // what distinguishes "the beam is flickering" from "the reading crossed a
    // band boundary" -- which look identical on the screen.
    if (lidar_was_valid) lidar_dropouts = lidar_dropouts + 1;
    lidar_was_valid = false;
    lidar_anchored = false;
    scale_ref_set = false;  // a dropout breaks the measurement window
    reject_since_ms = -1;   // and it breaks the drift evidence, see below
    return;
  }
  lidar_was_valid = true;
  double raw = cascade_height_sensor.objectDistance(distanceUnits::in);
  if (raw <= cascade_lidar_min_in || raw >= cascade_lidar_max_in) {
    lidar_anchored = false;
    scale_ref_set = false;
    // Reset the drift timer. Only the JUMP test below is evidence that the
    // encoder might be wrong; a reading discarded for being out of band or weak
    // says nothing about the encoder at all. Letting the timer run across those
    // is how a stale one authorized a re-anchor that put the fused height 3"
    // above the floor and let the string unspool.
    reject_since_ms = -1;
    return;
  }

  // Signal strength. A weak return is the beam ranging on the intermediate
  // stage rather than the lift, and unlike the jump gate below this does not
  // depend on the height estimate being right -- so it still holds when the
  // estimate is the thing that has gone wrong. Size -1 means the sensor is not
  // reporting one, which only happens within a couple of inches of it; no false
  // target has ever come back that way, so those readings are let through.
  double size = cascade_height_sensor.objectRawSize();
  if (cascade_lidar_min_size > 0 && size >= 0 && size < cascade_lidar_min_size) {
    lidar_rejects = lidar_rejects + 1;
    lidar_anchored = false;
    scale_ref_set = false;
    reject_since_ms = -1;  // not evidence about the encoder -- see above
    return;
  }
  double rev = revolutions();

  // Is this a reading of the lift, or of the other thing in the beam? The
  // encoder decides: it is continuous, and the lift cannot move 3" between two
  // ticks, so a reading that far from the dead-reckoned height is not the lift.
  double fused = rev * cascade_in_per_rev + enc_offset_in;
  double now = Brain.timer(msec);
  bool stale_encoder = false;

  if (fabs(raw - fused) > LIDAR_JUMP_IN) {
    lidar_rejects = lidar_rejects + 1;

    // A run of rejects only counts if the readings agree with each other. The
    // false target keeps getting interrupted by the real one, so its runs keep
    // breaking; a genuinely drifted encoder produces an unbroken run.
    if (reject_since_ms < 0 || fabs(raw - last_reject_in) > LIDAR_STABLE_IN) {
      reject_since_ms = now;
    }
    last_reject_in = raw;

    if (now - reject_since_ms < LIDAR_RESYNC_MS) {
      lidar_anchored = false;
      scale_ref_set = false;  // a rejected sample breaks the measurement window
      return;
    }
    // Long enough, and steady enough, that the encoder is the one to distrust.
    stale_encoder = true;
  } else {
    reject_since_ms = -1;
  }

  lidar_anchored = true;

  double want = raw - rev * cascade_in_per_rev;
  double diff = want - enc_offset_in;

  if (stale_encoder) {
    // Re-anchoring after a drift. Snap regardless of what is running: the
    // height is already wrong by more than LIDAR_JUMP_IN, so ramping it in at
    // 2 in/s would leave the loop chasing a bad number for seconds.
    enc_offset_in = want;
    reject_since_ms = -1;
    return;
  }

  if (!pid_active || fabs(diff) <= SYNC_SNAP_IN) {
    enc_offset_in = want;
  } else {
    double step = SYNC_RATE_IN_S * 0.010;  // one tick's worth of correction
    enc_offset_in = enc_offset_in + (diff > 0 ? step : -step);
  }

  // Live cascade_in_per_rev measurement, in lidar inches: how far the lidar saw
  // the lift travel, divided by how many revolutions the motors turned over the
  // same stretch. Independent of the current constant, so it stays honest even
  // when the constant is wrong -- which is the whole point of it.
  if (!scale_ref_set) {
    scale_ref_rev = rev;
    scale_ref_in = raw;
    scale_ref_set = true;
  } else if (fabs(raw - scale_ref_in) >= SCALE_WINDOW_IN) {
    double drev = rev - scale_ref_rev;
    if (fabs(drev) > 0.05) measured_in_per_rev = (raw - scale_ref_in) / drev;
    scale_ref_rev = rev;
    scale_ref_in = raw;
  }
}

double measuredInPerRev() { return measured_in_per_rev; }
double encoderOffset() { return enc_offset_in; }
int lidarDropouts() { return lidar_dropouts; }
int lidarRejects() { return lidar_rejects; }

// ============================================================================
// LIDAR (disabled) -- the sensor-only height
//
// The old height(), from before the encoder carried the signal: the raw lidar
// reading, with the bottom blind zone faked to 0 and dropouts up high frozen on
// the last good sample. Superseded -- a dropout now falls through to the
// encoder, which is a real measurement rather than a stale one -- and kept only
// to show what the sensor does on its own.
// ============================================================================

//
// double height() {
//   static double last_valid_in = 0;
//   if (sensorValid()) {
//     last_valid_in = cascade_height_sensor.objectDistance(distanceUnits::in);
//     return last_valid_in;
//   }
//   if (last_valid_in <= BOTTOM_BLIND_IN) {
//     // No reading and we were last near the bottom: the claw is on top of the
//     // lidar, so the cascade is at 0.
//     last_valid_in = 0;
//     return 0;
//   }
//   // No reading while up high: genuine dropout. Hold the last good value so
//   // one bad sample can't corrupt the PID or a relative moveBy() call.
//   return last_valid_in;
// }
//
// The encoder/lidar helpers that used to sit here -- encoderHeight(),
// calibrateEncoder(), controlHeight() -- are gone rather than commented,
// because syncFromLidar() above is the same idea done properly: a two-sided
// trust band instead of a floor, and a rate limit so a correction cannot kick
// a move in progress.

// ============================================================================
// The bottom limit and the one path to the motors
//
// Nothing outside this section may spin left_cascade / right_cascade. Every
// claimant -- the PID worker, dropToPin(), manualControl() -- commands the lift
// through driveLift(), which refuses to drive down at the bottom. Without that
// refusal the string pays out its slack and re-wraps the other way on the
// spool, the lift climbs back up, and the encoder zero is wrong for good.
// ============================================================================

/*
 * updateLimit
 * Read the bottom switch. Called from driveLift() before anything decides what
 * to do with the motors, so a press takes effect on the same tick.
 *
 * Asymmetric on purpose. The PRESS is believed instantly -- stopping the moment
 * the lift touches down is the entire point -- while a RELEASE has to hold for
 * LIMIT_RELEASE_MS, because a mechanical switch bounces on impact and a bounce
 * read as "released" would let a down command through while the lift is already
 * on the floor.
 *
 * A fresh press also re-establishes the encoder floor. This is the only thing
 * that ever corrects it, and it is why the drift that used to accumulate --
 * five revolutions in one cycle, ending with the lift stopping 8.8" high -- now
 * cannot: every landing puts the reference back where the ground actually is.
 */
static void updateLimit() {
  static double released_since_ms = -1;

  if (cascade_bottom.pressing()) {
    released_since_ms = -1;
    if (!bottom_pressed) {
      // Fresh close. Whether this is the first landing or the switch being
      // re-found at the end of a reseat, THIS is where the floor is -- the
      // actuation point, which is the same place every time.
      rev_floor = revolutions();
      press_since_ms = Brain.timer(msec);
      reseat_since_ms = -1;  // the reseat, if there was one, succeeded
    }
    bottom_pressed = true;
    return;
  }

  double now = Brain.timer(msec);
  if (released_since_ms < 0) released_since_ms = now;
  if (now - released_since_ms >= LIMIT_RELEASE_MS) {
    bottom_pressed = false;
    press_since_ms = -1;
  }
}

/*
 * bottomSettled
 * True once the lift has been sitting on the switch long enough to believe it is
 * staying there. This is what ends a descent, NOT the first close: the overshoot
 * happens in the moments right after the switch trips, so a move that finished
 * on the rising edge would hand back the motors and let the lift coast off it
 * with nothing left watching.
 */
static bool bottomSettled() {
  return bottom_pressed && press_since_ms >= 0 &&
         Brain.timer(msec) - press_since_ms >= LAND_SETTLE_MS;
}

/*
 * lidarHeight
 * The sensor's own reading in inches, or -1 when it is not one we can use.
 * THE RAW READING -- no encoder, no offset, nothing that can drift.
 *
 * Only used by the pre-switch bottom below. Near the floor the lidar is at its
 * best: it reads 0.04 with the lift on the ground and tracks smoothly up, so it
 * is a direct height above the floor needing no reference. Deliberately ignores
 * cascade_lidar_min_in, which exists to keep saturated near-floor readings from
 * anchoring the encoder -- here those readings are exactly the evidence wanted.
 */
static double lidarHeight() {
  if (!sensorValid()) return -1;
  double raw = cascade_height_sensor.objectDistance(distanceUnits::in);
  if (raw >= cascade_lidar_max_in) return -1;  // up where it sees the stage
  double size = cascade_height_sensor.objectRawSize();
  if (cascade_lidar_min_size > 0 && size >= 0 && size < cascade_lidar_min_size) {
    return -1;
  }
  return raw;
}

/*
 * atBottom
 * The limit switch, and backstops for the case where it does not answer.
 *
 *   bottom_pressed   the switch. This is the bottom.
 *   landed           the switch closed and an overshoot has since re-opened it.
 *                    Still the bottom -- more so, in fact, since the lift is now
 *                    somewhere BELOW the switch.
 *   revolutions()    a stuck-open switch, caught well below the known floor
 *
 * Until cascade_limit_installed is set, the sensor-based bottom underneath is
 * what actually runs -- an unwired switch reads "not pressed" forever, and the
 * backstop alone would let an inch of string pay out on every descent.
 *
 * The only latch is `landed`, and driveLift() drops it on any up command, so
 * nothing can get stuck on.
 */
bool atBottom() {
  if (bottom_pressed) return true;
  if (landed) return true;
  if (revolutions() <= rev_floor - BOTTOM_BACKSTOP_REV) return true;

  if (cascade_limit_installed) return false;  // the switch is the whole answer

  // ----- Pre-switch bottom. Delete this once the switch is on the robot. -----
  //
  // The lidar decides when it can see the lift, because the fused height has
  // read 0.43" with the lift 4.96" up and stopped a descent four inches short.
  double lh = lidarHeight();
  if (lh >= 0) return lh <= BOTTOM_STOP_LIDAR_IN;
  return height() <= BOTTOM_STOP_IN;  // blind: nothing better to go on
}

/*
 * driveLift
 * The sole path to the cascade motors. Positive volts raise the lift, negative
 * lower it -- the caller does not need to know that up is spin(reverse).
 */
static void driveLift(double volts) {
  updateLimit();   // first: a press has to take effect on this tick
  syncFromLidar();  // re-anchor the encoder while the motors are moving

  // ----- The landing latch -----
  if (bottom_pressed) landed = true;

  // Any up command ends the landing. So does the lift sitting well above where
  // the switch fired: that is somebody lifting it by hand, or the string having
  // re-wrapped -- not an overshoot -- and creeping further up would be the exact
  // wrong response.
  if (volts > 0 || (landed && revolutions() > rev_floor + RESEAT_MAX_RISE_REV)) {
    landed = false;
    reseat_since_ms = -1;
  }

  // ----- Re-seating -----
  //
  // The switch closed on the way down and has since opened again: the lift
  // carried past the actuation point while the motors were being cut. Creep back
  // UP until it closes. Note this deliberately runs in response to a DOWN
  // command -- the driver holding L1, or a floor move still in its settle
  // window -- because "go to the bottom" is the intent, and the bottom is where
  // the switch is, not below it.
  if (volts < 0 && landed && !bottom_pressed) {
    double now = Brain.timer(msec);
    if (reseat_since_ms < 0) reseat_since_ms = now;
    if (now - reseat_since_ms <= RESEAT_TIMEOUT_MS) {
      reseat_active = true;
      left_cascade.spin(reverse, RESEAT_VOLTS, volt);
      right_cascade.spin(reverse, RESEAT_VOLTS, volt);
      return;
    }
    // Timed out -- the switch never came back. Fall through and hold rather
    // than climb any further. reseat_since_ms stays set, so this does not
    // restart on the next tick; only a fresh close or an up command clears it.
  }
  reseat_active = false;

  if (volts < 0 && atBottom()) {
    // At the stop: swallow the down command. stop(hold) every tick is
    // idempotent, so a driver leaning on L1 does not strobe the motors, and
    // holding keeps the string taut instead of letting the lift settle and pay
    // out slack.
    left_cascade.stop(hold);
    right_cascade.stop(hold);
    return;
  }

  // Positive volts = up = reverse. See the height convention in cascade.h.
  left_cascade.spin(reverse, volts, volt);
  right_cascade.spin(reverse, volts, volt);
}

// ============================================================================
// LIDAR (disabled) -- the bottom latch
//
// The bottom used to be a latched flag maintained inside driveLift(), because
// deciding whether we were on the floor took three separate rules, all of them
// reading a sensor that goes blind exactly there. Kept for reference; the
// encoder replaces all of it with `height() <= BOTTOM_STOP_IN`.
// ============================================================================

// static volatile bool at_bottom = false;
//
// // A gap this long without a down command ends the current descent. Every
// // owner commands on a 10 ms tick, so an uninterrupted descent never trips
// // this, while releasing L1 or finishing a move always does -- which is what
// // gave a stale latch a chance to be re-evaluated against a fresh reading.
// static const double DESCENT_GAP_MS = 50;
//
// // Descent bookkeeping, only ever touched from driveLift().
// static double last_down_ms = -DESCENT_GAP_MS;  // last tick a down command came
// static double blind_since_ms = -1;  // when the current dropout began, -1 = none
// static double descent_min_in = 0;   // lowest height seen during this descent
//
// bool atBottom() { return at_bottom; }
//
// static void driveLift(double volts) {
//   double now = Brain.timer(msec);
//   calibrateEncoder();  // keep the encoder's zero fresh while the motors move
//   bool valid = sensorValid();
//   double h = height();
//
//   if (volts < 0) {
//     bool new_descent = (now - last_down_ms > DESCENT_GAP_MS);
//     last_down_ms = now;
//
//     if (new_descent) {
//       // A fresh down command from a height we can actually see starts clean,
//       // so a latch left over from the last trip to the floor cannot block a
//       // legitimate move -- including after somebody lifts the cascade by hand.
//       descent_min_in = h;
//       blind_since_ms = valid ? -1 : now;
//       if (valid && h > BOTTOM_CLEAR_IN) at_bottom = false;
//     }
//
//     if (h < descent_min_in) descent_min_in = h;
//     if (valid) {
//       blind_since_ms = -1;
//     } else if (blind_since_ms < 0) {
//       blind_since_ms = now;
//     }
//
//     // The encoder says we have run out of travel.
//     if (enc_ready && encoderHeight() <= 0) {
//       at_bottom = true;
//     }
//
//     // Blind for a while on the way down: the claw is on top of the lidar, so
//     // we are on the floor. It also catches the case height() cannot: a
//     // dropout whose last good sample was above BOTTOM_BLIND_IN, which freezes
//     // height() at a stale value the PID then chases through the floor.
//     if (blind_since_ms >= 0 && now - blind_since_ms >= BOTTOM_CONFIRM_MS) {
//       // The floor is here, whatever the encoder believed. Re-zero it so it
//       // agrees, and so the disagreement does not survive the next descent.
//       if (!at_bottom) {
//         enc_offset_in = -motorInches();
//         enc_ready = true;
//       }
//       at_bottom = true;
//     }
//     // Climbing while we command down: the string is already re-spooling.
//     // Armed only once this descent has actually reached the bottom region, so
//     // a noisy sample partway down cannot abort a normal descent.
//     if (valid && descent_min_in <= BOTTOM_CLEAR_IN &&
//         h - descent_min_in > REWIND_RISE_IN) {
//       at_bottom = true;
//     }
//
//     // Deliberately no clear-while-descending: once the floor is found,
//     // holding the command down keeps the latch on. Only easing off or driving
//     // up releases it.
//   } else {
//     blind_since_ms = -1;
//     if (volts > 0) {
//       at_bottom = false;  // driving up always releases the latch
//     } else if (valid && h > BOTTOM_CLEAR_IN) {
//       at_bottom = false;
//     }
//   }
//
//   if (at_bottom && volts < 0) {
//     left_cascade.stop(hold);
//     right_cascade.stop(hold);
//     return;
//   }
//
//   left_cascade.spin(reverse, volts, volt);
//   right_cascade.spin(reverse, volts, volt);
// }

// ============================================================================
// Commanding a move
// ============================================================================

void moveTo(double heightIn, double timeLimitMsec, double maxVolts) {
  if (heightIn < 0) heightIn = 0;
  if (heightIn > MAX_HEIGHT_IN) heightIn = MAX_HEIGHT_IN;
  target_in = heightIn;
  timeout_ms = timeLimitMsec;
  max_volts = fabs(maxVolts);
  cancelled = false;
  pid_active = true;  // set before the gen bump so callers can poll right away
  cmd_gen = cmd_gen + 1;
}

void moveBy(double deltaIn, double timeLimitMsec, double maxVolts) {
  moveTo(height() + deltaIn, timeLimitMsec, maxVolts);
}

void cancelMove() {
  // The worker sees the flag within one 10 ms tick and abandons the move
  // without a final motor command -- the canceller owns the motors now.
  cancelled = true;
  pid_active = false;
}

bool isPidActive() { return pid_active; }
double targetHeight() { return target_in; }
double lastOutput() { return last_output; }

// ============================================================================
// The PID worker
// ============================================================================

/*
 * pidTask
 * One persistent thread. Sleeps until a command generation it has not run yet
 * appears, then runs a fresh PID loop to that target and ends with stop(hold)
 * so the lift holds its height.
 *
 * It gives up the motors silently -- no final command -- if cmd_gen changes or
 * cancelled goes true, because in both of those cases somebody else is about
 * to drive the motors and a parting stop() would fight them.
 */
static void pidTask() {
  int run_gen = 0;
  while (true) {
    if (cmd_gen != run_gen && !cancelled) {
      int my_gen = cmd_gen;
      run_gen = my_gen;

      // Fresh PID per move: PID::arrived latches true once reached and
      // setTarget never clears it.
      PID pid = PID(cascade_kp, cascade_ki, cascade_kd);
      pid.setTarget(target_in);
      // The voltage needed to hold the lift grows with extension (~2.7 V low,
      // ~6+ V near the top), so the integral must be allowed to wind up to
      // ~8 V and to accumulate from ~5" out (the up-move stall zone).
      pid.setIntegralMax(8);
      pid.setIntegralRange(5);
      pid.setSmallBigErrorTolerance(0.25, 0.75);  // inches
      pid.setSmallBigErrorDuration(50, 250);      // msec
      pid.setDerivativeTolerance(0.5);

      // A move to the floor is not a PID move at all: full volts down until the
      // limit switch says stop. The same thing the driver's L1 does, so an auton "go
      // home" and a manual one are the same motion. There is nothing for a
      // controller to do -- the target is not a height, it is a physical switch.
      bool floor_move = (target_in <= FLOOR_TARGET_IN);

      double start_time = Brain.timer(msec);
      while (Brain.timer(msec) - start_time <= timeout_ms &&
             cmd_gen == my_gen && !cancelled) {
        double h = height();
        double out;

        if (floor_move) {
          // Arrival is the settle test below, not pid.targetArrived(). Keep
          // commanding down the whole time: driveLift() turns that into a hold
          // once the switch is closed, and into a creep back up if an overshoot
          // opened it again.
          out = -max_volts;
        } else {
          if (pid.targetArrived()) break;
          out = pid.update(h);
          // Gravity feedforward (0 unless tuned in). Not while sitting on the
          // bottom stop -- there is no load to hold, and pushing up would only
          // lift off it.
          if (!atBottom()) out += cascade_kf;
          if (out > max_volts) out = max_volts;
          if (out < -max_volts) out = -max_volts;
        }
        last_output = out;

        driveLift(out);

        if (floor_move) {
          // Finished only once the lift has held the switch for LAND_SETTLE_MS.
          // Ending on the first close instead would hand the motors back during
          // exactly the window the overshoot happens in, and nothing would be
          // left to notice the switch re-opening.
          if (bottomSettled()) break;
          // Stopped by something other than the switch -- the backstop, or the
          // pre-switch sensor bottom while cascade_limit_installed is false.
          // There is no switch close to settle, so waiting for one just burns
          // the timeout at full volts.
          if (!landed && atBottom()) break;

        } else if (atBottom() && target_in <= h + 0.5) {
          // Bottomed out with nowhere lower to go: the move is finished.
          // Without this the PID would push against the stop until the timeout.
          break;
        }

        wait(10, msec);
      }

      if (cmd_gen == my_gen && !cancelled) {
        // Arrived or timed out (not cancelled/superseded): hold height.
        left_cascade.stop(hold);
        right_cascade.stop(hold);
        pid_active = false;
        last_output = 0;
      }
    } else if (cmd_gen != run_gen) {
      run_gen = cmd_gen;  // command was cancelled before pickup
    }
    wait(10, msec);
  }
}

void start() {
  // `static thread` initializes exactly once, so calling this from both
  // autonomous and driver control is safe.
  static thread worker = thread(pidTask);
}

// ============================================================================
// Drop to pin
// ============================================================================

/*
 * dropToPin
 * Lower the claw onto the pin. Blocking.
 *
 * This is now an ordinary height move: the encoder knows exactly where the pin
 * height is, so there is nothing to detect. It used to drive down at a fixed
 * voltage and watch for the lidar height to stop changing, which is the one
 * thing the encoders genuinely cannot do -- when the claw lands, the lift stops
 * but the motors keep turning, paying string off the spool.
 *
 * Follows the same ownership protocol as everything else: it returns early,
 * without a final motor command, if a manual input cancels the move or a newer
 * moveTo supersedes it.
 */
void dropToPin(double heightIn, double timeLimitMsec, double maxVolts) {
  if (heightIn < 0) heightIn = cascade_pin_height_in;

  moveTo(heightIn, timeLimitMsec, maxVolts);
  int my_gen = cmd_gen;

  // The worker enforces timeLimitMsec itself; the wall-clock ceiling here is a
  // safety net so a stuck move cannot hang an auton.
  double start_time = Brain.timer(msec);
  while (pid_active && cmd_gen == my_gen &&
         Brain.timer(msec) - start_time <= timeLimitMsec + 500) {
    wait(10, msec);
  }
}

// ============================================================================
// LIDAR (disabled) -- drop to pin by stall detection
//
// The original: drive down at a fixed voltage until the height stops changing.
// It needs a height signal that reports the LIFT, not the spool, which is
// exactly what the encoders are not -- hence the rewrite above.
// ============================================================================

// void dropToPin(double timeLimitMsec, double dropVolts) {
//   cancelMove();
//   wait(20, msec);  // one worker tick, so it abandons before we take the motors
//   int my_gen = cmd_gen;
//   pid_active = true;  // keeps manualControl()'s idle-stop off the motors
//
//   double start_time = Brain.timer(msec);
//   // Stall detection from the height sensor: the height is checked in
//   // STALL_WINDOW_MS windows (long enough to average out sensor noise); if it
//   // changed less than STALL_MOVE_IN over a window, the cascade has stopped
//   // falling -- it's on the pin.
//   const double STALL_WINDOW_MS = 100;
//   const double STALL_MOVE_IN = 0.15;
//   double window_height = height();
//   double window_time = start_time;
//
//   while (Brain.timer(msec) - start_time <= timeLimitMsec) {
//     if (cmd_gen != my_gen || !pid_active) {
//       return;  // cancelled or superseded: the new owner has the motors
//     }
//     driveLift(-fabs(dropVolts));  // negative = down
//
//     // Missed the pin and reached the floor. driveLift() has already cut the
//     // motors; stop waiting on a stall window that will never come.
//     if (atBottom()) break;
//
//     double now = Brain.timer(msec);
//     // 150 ms grace so the standstill at spin-up doesn't read as the pin
//     if (now - start_time > 150 && now - window_time >= STALL_WINDOW_MS) {
//       double h = height();
//       if (fabs(h - window_height) < STALL_MOVE_IN) break;  // on the pin
//       window_height = h;
//       window_time = now;
//     }
//     wait(10, msec);
//   }
//
//   left_cascade.stop(hold);
//   right_cascade.stop(hold);
//   pid_active = false;
// }

/*
 * manualControl
 * THREAD. Runs the lift off the L1/L2 bumpers.
 *   L2 = cascade up at a fixed 12 V, all the way to the top. There is no
 *        software ceiling on a manual raise and there should not be one --
 *        driveLift() only ever refuses to go DOWN.
 *   L1 = cascade down at a fixed 12 V until the bottom limit switch closes.
 *
 * Both directions are open loop, and neither is a controller. Up, the motors
 * are fighting gravity the whole way and the lift only moves as fast as they
 * pull it. Down, the target is not a height -- it is a physical switch -- so
 * there is nothing to close a loop around. driveLift() cuts the down command
 * the tick the limit switch reads pressed, which is the same thing an auton
 * moveTo(0) does.
 *
 * Manual input beats an active PID move: pressing either bumper cancels it, so
 * the driver can always override an auton-commanded height.
 *
 * L1 goes dead once the lift is on the limit switch -- holding it there would
 * otherwise pay out slack, re-wrap the string, and drive the lift back up.
 *
 * The idle branch only stops the motors when no PID move owns them. Without
 * that guard this 10 ms stop() would strobe against the PID output and the
 * lift would stutter instead of holding.
 */
void manualControl() {
  while (true) {
    if (controller_1.ButtonL2.pressing()) {
      if (pid_active) cancelMove();
      driveLift(12);  // up, all the way to the top

    } else if (controller_1.ButtonL1.pressing()) {
      if (pid_active) cancelMove();
      // Down at full volts. driveLift() swallows it once atBottom(), and holds
      // rather than coasting, so a driver leaning on L1 at the floor does
      // nothing at all.
      driveLift(-12);

    } else if (!pid_active) {
      left_cascade.stop();
      right_cascade.stop();
    }
    wait(10, msec);
  }
}

}  // namespace cascade
