/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.cpp                                                    */
/*                                                                            */
/*  The cascade lift: height sensing, the non-blocking height moves and their  */
/*  worker thread, the drop-to-pin routine, and the driver's manual L1/L2      */
/*  loop.                                                                     */
/*                                                                            */
/*  THE LIDAR IS THE HEIGHT. One sensor, read straight, no fusion, no encoder  */
/*  and no limit switch behind it. sampleHeight() below is the whole of the    */
/*  height signal, and atBottom() is the whole of the bottom.                  */
/*                                                                            */
/*  A height move is BANG-BANG ON THAT READING unless cascade_pid_moves is     */
/*  set: full speed at the target until the sensor says we are there. See      */
/*  pidTask() and cascade_pid_moves in tuning.cpp. The PID is still here,      */
/*  still compiled, one flag away.                                            */
/*                                                                            */
/*  Lift motors only. intake_motor belongs to subsystems/intake.cpp now that   */
/*  the ratchet between them is gone.                                         */
/*                                                                            */
/*  See subsystems/cascade.h for the height convention, what a dropout costs,  */
/*  the ownership rules, and the public API. Every number is in                */
/*  config/tuning.cpp.                                                        */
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
//
// Every number this subsystem works against lives in the "Cascade lift" section
// of config/tuning.cpp, documented there with why it is the value it is:
//
//   cascade_max_height_in     the software ceiling on a height move
//   cascade_bottom_stop_in    the floor, as the lidar reads it
//   cascade_bottom_arrive_in  slack when a move ends on the bottom stop
//   cascade_lidar_max_in      how far up the beam can still see the lift
//   cascade_move_*            the speed and arrival band of a bang-bang move
//   cascade_pin_height_in     where dropToPin() puts the claw

// ============================================================================
// WHAT USED TO BE HERE
//
// Three separate mechanisms for answering "where is the lift" and "is it on the
// floor", all of them gone, all of them for the same reason: the hardware they
// were compensating for was fixed.
//
// THE ENCODERS. The height used to come from the motor encoders, scaled by
// cascade_in_per_rev into lidar inches, with syncFromLidar() dragging their
// offset toward the sensor wherever the sensor could be trusted. Around that
// sat a trust band, a jump gate, a re-sync timer, a stability window, a live
// in/rev estimator, and cascade_encoder_only for running with the lidar off the
// robot. All of it existed because the beam had no one stage it could hold onto:
// past ~13" a DIFFERENT stage of the telescoping cascade crossed it and got
// ranged instead, reported as a perfectly valid reading at a plausible height
// moving at half the right speed. The mount was rebuilt to track the second
// moving stage through the whole travel, and the apparatus went with the
// problem.
//
// THE LIMIT SWITCH. A physical switch at the bottom of travel, which the lift
// landed on at full speed, plus the debounce, landing latch, settle window and
// re-seat creep that a landing at speed needs. It existed because the string on
// the winch could pay out its slack at the floor and re-wrap the other way
// around the spool, hauling the lift back up and taking the height reference
// with it -- a failure no reading could be trusted to catch, so it was answered
// with a contact. THE ANTI-BACKDRIVE STRING PREVENTS THAT RE-SPOOLING NOW. The
// mechanism cannot get into the state the switch was watching for, so the
// bottom is back to being a height, and the lidar reads that height honestly:
// 0.04" with the lift on the ground, tracking smoothly up from there.
//
// SLACK DETECTION. Watch the motor current while descending and call it slack
// when the load collapses. The idea was sound and the signal was not: measured
// on a real descent the lift drew ~0.45 A lowering against gravity and ~0.68 A
// holding station, i.e. LESS current carrying the load than not. No threshold
// separates those, so it never ran.
//
// WHAT IS LEFT is one measurement that cannot drift and needs no zero at
// power-on -- over the few inches of travel the beam can actually see the lift.
// Above that the lift is driven on TIMES (moveFor), which is honest about
// knowing nothing rather than manufacturing a height out of dead reckoning.
// WHAT IT COSTS: a duration is not a position -- see the note on moveFor()
// below for what that buys and what it does not.
// ============================================================================

// ============================================================================
// Move-command state
//
// The command handoff protocol. A caller writes the target and bumps cmd_gen;
// the worker latches the generation it started on and abandons the move the
// moment cmd_gen changes underneath it or cancelled goes true. `volatile`
// because these cross threads.
// ============================================================================

static volatile double timeout_ms = 3000;
static volatile double move_volts = 12;   // how hard the move drives, in volts
static volatile int cmd_gen = 0;          // bumped by each new command
static volatile bool cancelled = false;
static volatile double target_in = 0;

// A TIMED move (moveFor) rather than a height move (moveTo): drive this
// direction, +1 up or -1 down, until timeout_ms is up. target_in is set to
// TIMED_TARGET so the screen and the logs do not report a height that nothing
// is aiming for.
static volatile bool timed_move = false;
static volatile double drive_dir = 1;
static const double TIMED_TARGET = -1;
static volatile double last_output = 0;   // telemetry for tuning
static volatile bool pid_active = false;  // true while a move owns the motors

// ============================================================================
// Reading the lift -- THE SENSOR IS A BOTTOM DETECTOR
//
// The lidar only sees the lift for the first cascade_lidar_max_in (~3") of
// travel. Above that it has nothing to range on, because of where it ended up
// mounted, and it reports nothing at all. That is NORMAL and expected -- it is
// not a dropout, not a failure, and nothing treats it as one.
//
// So the sensor answers exactly one question: IS THE LIFT ON THE FLOOR. That is
// the question worth answering, because the floor is the one place the lift can
// hurt itself by carrying on, and it is also the one place the sensor is at its
// best (0.04" on the ground, tracking smoothly up from there).
//
// EVERYTHING ELSE IS OPEN LOOP. moveFor() drives for a time; there is no height
// feedback above the bottom band and nothing pretends otherwise. moveTo() still
// exists and still closes on this reading, but only inside the band -- above it
// a height move is a timed move wearing a height's name, which is why moveFor()
// was added.
//
// UNITS: LIDAR INCHES. This is a telescopic cascade and the beam is aimed at
// the SECOND moving stage, so a reading is that stage's travel rather than the
// claw's height -- proportional to it (claw ~= 1.5 * lidar + 1.3, measured),
// but not equal. Inside the bottom band that distinction does not matter much;
// what matters is that the number the code compares against is the number the
// sensor reports.
//
// The sensor also reads about 1.3" low -- it shows 0 with the lift about 1.3"
// up, and saturates at 0.04 for the first ~0.7" of travel -- and that offset is
// part of the scale rather than something to correct out.
// ============================================================================

// The last in-band reading, in inches, and whether the current sample is one.
// Written only by sampleHeight().
//
// height_in holding its last value once the lift leaves the band is deliberate
// and harmless: sensor_ok is false there, and every reader that could act on the
// number checks it first. Nothing counts how often the lift leaves the band,
// because it happens on every single cycle -- a counter of that would only be a
// counter of how many times the lift went up.
static volatile double height_in = 0;
static volatile bool sensor_ok = false;

double motorAmps() {
  return (fabs(left_cascade.current(amp)) + fabs(mid_cascade.current(amp)) +
          fabs(right_cascade.current(amp))) / 3.0;
}

/*
 * readLidar
 * One sample, in inches, or -1 for "the lift is not in the sensor's range".
 *
 * Three ways that happens, and none of them is an error:
 *   1. nothing detected, or ~9999 mm, which is the V5 distance sensor's way of
 *      saying it sees nothing (cascade_lidar_invalid_mm). Above the bottom band
 *      this is what the sensor reports on every cycle.
 *   2. the reading is past cascade_lidar_max_in -- the edge of the range the
 *      sensor can actually see the lift over. Beyond it the beam is looking at
 *      whatever is behind the lift, not at the lift.
 *   3. the return is too weak to be the lift (cascade_lidar_min_size). It keys
 *      on the reflection itself rather than on where the lift is supposed to be:
 *      the lift returned 47-62 and every false reading 3-23, with nothing in
 *      between. Readings that report size -1 (unknown, seen only within a couple
 *      of inches of the sensor) are let through; no false target reported one,
 *      and that is exactly the range this now works in.
 */
static double readLidar() {
  if (!cascade_height_sensor.isObjectDetected()) return -1;
  if (cascade_height_sensor.objectDistance(mm) >= cascade_lidar_invalid_mm) return -1;

  double raw = cascade_height_sensor.objectDistance(distanceUnits::in);
  if (raw >= cascade_lidar_max_in) return -1;  // out of the band, not a fault

  double size = cascade_height_sensor.objectRawSize();
  if (cascade_lidar_min_size > 0 && size >= 0 && size < cascade_lidar_min_size) {
    return -1;
  }
  return raw;
}

/*
 * sampleHeight
 * Take one reading and latch it.
 *
 * Called every tick from the worker -- whether or not a move is running, so the
 * screen stays live with the lift parked -- and from driveLift(), so the reading
 * a move acts on was taken on the tick it acts. Both writers write the same
 * freshly-read value, so racing on it is harmless.
 */
static void sampleHeight() {
  double raw = readLidar();
  if (raw >= 0) {
    height_in = raw;
    sensor_ok = true;
  } else {
    sensor_ok = false;  // out of the band: height_in holds, nobody may use it
  }
}

double height() { return height_in; }
bool sensorValid() { return sensor_ok; }

double lidarInches() { return readLidar(); }  // -1 = out of range

// ============================================================================
// The bottom, and the one path to the motors
//
// Nothing outside this section may spin the cascade motors. Every claimant --
// the move worker, dropToPin(), manualControl() -- commands the lift through
// driveLift(), which refuses to drive down at the bottom.
// ============================================================================

/*
 * liftSpin / liftStop
 * The three motors as one. These are the ONLY lines in the subsystem that name
 * a cascade motor: every spin and every stop, on every path, goes through here,
 * so a motor added to or removed from the lift is a change in config/devices
 * and in these two functions and nowhere else.
 *
 * Positive volts = up = reverse. See the height convention in cascade.h.
 */
static void liftSpin(double volts) {
  left_cascade.spin(reverse, volts, volt);
  mid_cascade.spin(reverse, volts, volt);
  right_cascade.spin(reverse, volts, volt);
}

static void liftStop(vex::brakeType mode) {
  left_cascade.stop(mode);
  mid_cascade.stop(mode);
  right_cascade.stop(mode);
}

/*
 * atBottom
 * The lift is on the floor. THE ONE THING THE SENSOR IS FOR.
 *
 * The lidar is at its best exactly here -- 0.04" with the lift on the ground,
 * tracking smoothly up from there -- so cascade_bottom_stop_in is very nearly a
 * plain height above the floor rather than a threshold that needs interpreting.
 *
 * There is no latch and nothing to reset: it is a live reading, so driving up
 * clears it by itself, and it goes false the moment the lift leaves the band.
 * That is correct -- "not near the floor" is exactly what the sensor is saying
 * when it stops reporting.
 *
 * OUT OF THE BAND IS NOT THE BOTTOM. The lift is blind for most of its travel by
 * design, and answering "yes" there would refuse every down command the moment
 * the lift got more than three inches up.
 */
bool atBottom() { return sensor_ok && height_in <= cascade_bottom_stop_in; }

/*
 * driveLift
 * The sole path to the cascade motors. Positive volts raise the lift, negative
 * lower it -- the caller does not need to know that up is spin(reverse).
 *
 * ONE refusal, and only on the way DOWN: the lift is on the floor. Nothing
 * refuses an up command at any height, because nothing up there knows anything.
 *
 * This is not the catastrophe it used to guard. The string on the winch could
 * once pay out its slack at the floor and re-wrap the other way around the
 * spool, hauling the lift back up; the anti-backdrive string prevents that now.
 * What the refusal buys is a lift that stops when it lands instead of grinding
 * into the floor for the rest of a timed move -- which, with every descent now
 * being a duration rather than a target, is the difference between a descent
 * that is deliberately over-long and one that stalls the motors.
 *
 * If the sensor dies outright, atBottom() simply never fires and a descent runs
 * for its full time. Raw mode (cascade_raw_mode) is the deliberate override.
 */
static void driveLift(double volts) {
  sampleHeight();  // the reading everything below acts on has to be this tick's

  if (volts < 0 && atBottom()) {
    // Swallow the down command. stop(hold) every tick is idempotent, so a
    // driver leaning on L1 does not strobe the motors, and holding keeps the
    // string taut rather than letting the lift settle onto it.
    liftStop(hold);
    return;
  }

  liftSpin(volts);
}

/*
 * driveLiftRaw
 * The escape hatch, used only while cascade_raw_mode is set. Volts to the
 * motors, nothing in between. Same sign convention as driveLift(): positive
 * raises.
 *
 * Both of driveLift()'s refusals are gone here. That is the whole point: this
 * is the path that still moves the lift when the sensor those refusals read has
 * failed, and a gate reading a failed sensor is a lift that will not move. See
 * cascade_raw_mode in config/tuning.cpp for what it costs.
 *
 * sampleHeight() still runs, because it cannot stop the motors -- it only keeps
 * the height estimate alive, so the debug screen stays honest while raw mode is
 * on and an auton afterwards starts from a height that tracked the lift.
 */
static void driveLiftRaw(double volts) {
  sampleHeight();
  liftSpin(volts);
}

// ============================================================================
// Commanding a move
// ============================================================================

/*
 * resolveVolts
 * A move's speed is in VOLTS. -1 (the default on every move call) means
 * "whatever cascade_move_volts says", which is 12, i.e. full speed -- the same
 * sentinel dropToPin() uses for its height. Clamped to 12 so a caller cannot ask
 * for volts the battery does not have.
 */
static double resolveVolts(double speedVolts) {
  double v = (speedVolts < 0) ? cascade_move_volts : speedVolts;
  return (v > 12) ? 12 : v;
}

void moveTo(double heightIn, double timeLimitMsec, double speedVolts) {
  if (heightIn < 0) heightIn = 0;
  if (heightIn > cascade_max_height_in) heightIn = cascade_max_height_in;
  target_in = heightIn;
  timeout_ms = timeLimitMsec;
  move_volts = resolveVolts(speedVolts);
  timed_move = false;
  cancelled = false;
  pid_active = true;  // set before the gen bump so callers can poll right away
  cmd_gen = cmd_gen + 1;
}

void moveBy(double deltaIn, double timeLimitMsec, double speedVolts) {
  moveTo(height() + deltaIn, timeLimitMsec, speedVolts);
}

/*
 * moveFor
 * Drive for a time instead of to a height. Positive raises, negative lowers,
 * and the magnitude is how long in milliseconds. Speed is in VOLTS and
 * defaults to full (12). moveFor(0) is a no-op that still supersedes whatever
 * was running.
 *
 * THIS IS THE HONEST MOVE ON THIS ROBOT. The lidar can only see the lift for
 * the first few inches of travel, so above that there is no height to aim at --
 * a height move up there just drives at full volts until its timeout, which is
 * this with the units hidden. Saying it out loud means the number in the auton
 * is the number that decides what happens.
 *
 * WHAT IT COSTS: a duration is not a position. The same 2500 ms buys less travel
 * on a sagging battery than a fresh one, less with a goal in the claw than
 * without, and more going down than up. The two ENDS are still repeatable --
 * over-run a descent and the lift just sits on the floor, over-run a raise and
 * it sits against the hard stop -- so "all the way down" and "all the way up"
 * hold up across a match, while a mid-travel stop is the part that drifts.
 * Prefer to end a cycle at an end, and re-time the mid-travel ones if the lift
 * starts landing in the wrong place late in a match.
 *
 * A descent still stops early on atBottom(), so the down times are deliberately
 * generous: there is nothing to gain from timing them exactly.
 */
void moveFor(double msec, double speedVolts) {
  drive_dir = (msec >= 0) ? 1 : -1;
  timeout_ms = fabs(msec);
  target_in = TIMED_TARGET;
  move_volts = resolveVolts(speedVolts);
  timed_move = true;
  cancelled = false;
  pid_active = true;
  cmd_gen = cmd_gen + 1;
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
// The move worker
// ============================================================================

/*
 * pidTask
 * One persistent thread. Samples the height every tick, and when a command
 * generation it has not run yet appears, runs that move to its target and ends
 * with stop(hold) so the lift holds its height.
 *
 * THREE KINDS OF MOVE, picked per command:
 *
 *   timed       moveFor(). Drive one direction at move_volts until the time is
 *               up. No height in the loop at all -- the only thing that can end
 *               it early is landing on the floor. THIS IS THE ONE AUTONS SHOULD
 *               USE above the sensor's few inches of range.
 *   bang-bang   moveTo(), the default. Drive at move_volts toward the target
 *               until the height is inside cascade_move_tolerance_in or the
 *               error changes sign. Only means anything inside the band.
 *   PID         moveTo() while cascade_pid_moves is set. The original
 *               closed-loop move, unchanged. Same caveat, more machinery.
 *
 * All three stop a descent on atBottom(), which is the whole of what the sensor
 * is for.
 *
 * The name stayed pidTask because the ownership protocol around it did:
 * isPidActive() / cancelMove() / pid_active mean the same thing whichever of
 * the two is running, and every caller and screen already speaks it.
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

      // Latched for the whole move, so neither the flag nor a newer command's
      // kind can change the control law under a running loop.
      bool use_pid = cascade_pid_moves;
      bool timed = timed_move;
      double dir = drive_dir;

      // Fresh PID per move: PID::arrived latches true once reached and
      // setTarget never clears it. Built either way -- it costs one stack
      // object -- so the two paths below stay readable.
      PID pid = PID(cascade_kp, cascade_ki, cascade_kd);
      pid.setTarget(target_in);
      // The voltage needed to hold the lift grows with extension (~2.7 V low,
      // ~6+ V near the top), so the integral must be allowed to wind up to
      // ~8 V and to accumulate from ~5" out (the up-move stall zone).
      pid.setIntegralMax(cascade_integral_max_volts);
      pid.setIntegralRange(cascade_integral_range_in);
      pid.setSmallBigErrorTolerance(cascade_tolerance_in, cascade_big_tolerance_in);
      pid.setSmallBigErrorDuration(cascade_small_settle_msec, cascade_big_settle_msec);
      pid.setSettleRate(cascade_settle_rate_in_s);

      // Which way a HEIGHT move has to go, fixed at the start. A bang-bang move
      // ends when the error changes sign as well as when it lands in the band:
      // at 12 V the lift covers ~0.16" per tick, so a band tight enough to be
      // worth having can be stepped straight over between two samples, and
      // without this the move would drive on past the target until it timed
      // out. Meaningless for a timed move, which has no target.
      double start_err = timed ? 0 : target_in - height();

      double start_time = Brain.timer(msec);
      while (Brain.timer(msec) - start_time <= timeout_ms &&
             cmd_gen == my_gen && !cancelled) {
        double h = height();
        double out;

        if (timed) {
          // ----- Timed -----
          //
          // Full speed in one direction until the loop's own time limit ends
          // it. The elapsed-time test at the top of this loop IS the move: for
          // a timed move that is the intent rather than a failure to arrive.
          out = dir * move_volts;

        } else if (use_pid) {
          if (pid.targetArrived()) break;
          out = pid.update(h);
          // Gravity feedforward (0 unless tuned in). Not while sitting on the
          // bottom stop -- there is no load to hold, and pushing up would only
          // lift off it.
          if (!atBottom()) out += cascade_kf;
          if (out > move_volts) out = move_volts;
          if (out < -move_volts) out = -move_volts;

        } else {
          // ----- Bang-bang -----
          //
          // Full speed at the target, and stop when we are there. There is no
          // approach and no hold voltage: arriving hands the lift to
          // stop(hold), which is what carries it afterwards, the same thing
          // that ended every PID move.
          double err = target_in - h;
          if (fabs(err) <= cascade_move_tolerance_in) break;  // there
          if (err * start_err < 0) break;                     // stepped past it
          out = (err > 0) ? move_volts : -move_volts;
        }
        last_output = out;

        driveLift(out);

        if (timed) {
          // Landed. driveLift() has already cut the down command; ending here
          // as well is what lets every descent be given a deliberately generous
          // duration without stalling against the floor for the remainder.
          if (dir < 0 && atBottom()) break;

        } else if (atBottom() && target_in <= h + cascade_bottom_arrive_in) {
          // On the floor with nowhere lower to go: the move is finished. This
          // is what ends a moveTo(0) -- driveLift() has already cut the down
          // command, and without this the move would sit there pushing at the
          // stop until its timeout.
          break;
        }

        wait(motion_tick_msec, msec);
      }

      if (cmd_gen == my_gen && !cancelled) {
        // Arrived, landed, or ran out of time (not cancelled/superseded): hold
        // height. For a timed move running out of time is the normal ending.
        liftStop(hold);
        pid_active = false;
        last_output = 0;
      }
    } else if (cmd_gen != run_gen) {
      run_gen = cmd_gen;  // command was cancelled before pickup
    }

    // Idle tick. The height is sampled here too, not only inside driveLift(),
    // so height(), the debug screen and the logs stay live with the lift parked
    // and nothing commanding the motors.
    sampleHeight();
    wait(motion_tick_msec, msec);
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
 * An ordinary height move: the lidar knows exactly where the pin height is, so
 * there is nothing to detect. It used to drive down at a fixed voltage and
 * watch for the height to stop changing, which was the right idea for a sensor
 * that measures the LIFT -- when the claw lands the lift stops but the motors
 * keep turning, paying string off the spool. A measured height makes the
 * detection unnecessary rather than impossible.
 *
 * Follows the same ownership protocol as everything else: it returns early,
 * without a final motor command, if a manual input cancels the move or a newer
 * moveTo supersedes it.
 */
void dropToPin(double heightIn, double timeLimitMsec, double speedVolts) {
  if (heightIn < 0) heightIn = cascade_pin_height_in;

  moveTo(heightIn, timeLimitMsec, speedVolts);
  int my_gen = cmd_gen;

  // The worker enforces timeLimitMsec itself; the wall-clock ceiling here is a
  // safety net so a stuck move cannot hang an auton.
  double start_time = Brain.timer(msec);
  while (pid_active && cmd_gen == my_gen &&
         Brain.timer(msec) - start_time <= timeLimitMsec + cascade_drop_grace_msec) {
    wait(motion_tick_msec, msec);
  }
}

// ============================================================================
// Driver control
// ============================================================================

// What the driver's bumpers command. FULL POWER, ALWAYS, and deliberately not a
// tunable: going up the motors fight gravity the whole way, and going down they
// are chasing the floor, so there is nothing to ramp toward and nothing a
// smaller number buys. The per-move speed on moveTo() is for auton moves and
// never reaches here -- pressing a bumper cancels whatever move was running, at
// whatever speed, and takes the motors at 12 V.
static const double MANUAL_VOLTS = 12;

// What one tick of the Y macro decided.
enum SeekResult {
  SEEK_RUNNING,  // still on its way
  SEEK_PARKED,   // arrived: stopped, holding, and DONE
  SEEK_LOST      // no reading to work from; hand the lift back
};

// The macro's state across ticks. Reset by each fresh press of Y.
struct SeekState {
  double blind_msec;  // how long it has driven down without a reading
  double start_err;   // the error it set off with; 0 = no reading yet
};

/*
 * seekTick
 * One tick of the Y macro: drive the lift to heightIn, as the LIDAR reads it,
 * and stop there.
 *
 * ARRIVING ENDS THE MACRO. It stops, holds, returns SEEK_PARKED, and does not
 * run again until Y is pressed again -- the bumpers are what move the lift
 * after that. It does not stay and correct: a loop that keeps re-deciding on a
 * sensor with any jitter in it will twitch the motors forever on a band this
 * narrow, and a height that is done being reached should be done.
 *
 * TWO WAYS TO ARRIVE, AND THE SECOND IS THE IMPORTANT ONE. Inside the band is
 * the obvious one. Having STEPPED PAST the target is the one that actually ends
 * most moves: the band is 0.2" wide and a tick of travel can be most or all of
 * that, so a move that could only finish by landing inside it would sail
 * through, turn around, sail through the other way, and hunt like that forever.
 * That is what the first cut of this did on the field. Comparing the error
 * against the one it set off with catches the crossing whether or not any tick
 * happened to land in the band -- the same test pidTask() ends a bang-bang move
 * on, for the same reason.
 *
 * This is the one driver control that closes a loop on the sensor, and it can
 * only exist because cascade_seek_height_in sits inside the three inches the
 * beam can see. Everything else the driver does is open loop for the reason in
 * the header: above the band there is no reading to aim at.
 *
 * WHY IT STOPS RATHER THAN COASTING. spin() latches -- a tick that issues no
 * command leaves the motors doing whatever they were doing last. So arriving
 * has to be an explicit stop(hold). The hold is what keeps the parked height
 * once the macro is done with it: manualControl()'s idle branch goes on
 * holding, rather than coasting as it does after a bumper, for exactly as long
 * as the lift is parked.
 *
 * FULL VOLTS, THEN A CRAWL. At 12 V the lift moves about 0.16" per tick, more
 * than the whole arrival band. The crossing test above means that no longer
 * costs the macro its ending, but it still costs ACCURACY -- whatever the lift
 * travels in the tick it crosses on is how far past 2.5" it parks. The crawl is
 * what keeps that small: inside cascade_seek_slow_in it backs off to
 * cascade_seek_slow_volts, so the last step is a fraction of a full-speed one.
 * If the lift parks consistently past the target, that is the number to lower.
 *
 * BLIND FROM ABOVE. Started with the lift higher than the beam can see, the
 * macro knows only "not in the band", and the only direction that can get a
 * reading back is down. blind_msec is the caller's, zeroed by a fresh press:
 * it caps that descent so a dead sensor -- indistinguishable from out-of-range
 * here -- cannot drive the lift into the floor. That cap matters more now than
 * it did when Y was a hold, because letting go of the button is no longer what
 * ends the descent.
 *
 * Drives through driveLift(), NOT driveLiftRaw(), in raw mode as well. The
 * bottom stop is what makes the blind descent safe, and a macro that reads the
 * lidar has nothing to gain from a path that exists for when the lidar is gone.
 */
static SeekResult seekTick(double heightIn, SeekState& s) {
  double h = readLidar();  // -1 = out of the band

  if (h < 0) {
    if (s.blind_msec >= cascade_seek_blind_msec) {
      liftStop(hold);
      return SEEK_LOST;  // the sensor is not coming back; give the lift up
    }
    s.blind_msec += motion_tick_msec;
    driveLift(-cascade_seek_slow_volts);  // feel for the band from above
    return SEEK_RUNNING;
  }

  s.blind_msec = 0;  // the sensor has the lift

  double err = heightIn - h;  // + = the target is above us

  // Which way the approach set off, latched on its FIRST READING rather than on
  // the press -- a press from above the band has no reading to take a direction
  // from until the blind descent finds one.
  if (s.start_err == 0) s.start_err = err;

  // There: inside the band, or stepped past the target. See the two-ways-to-
  // arrive block above for why the second test is the one that matters.
  if (fabs(err) <= cascade_seek_band_in || err * s.start_err < 0) {
    liftStop(hold);
    return SEEK_PARKED;
  }

  double volts = (fabs(err) <= cascade_seek_slow_in) ? cascade_seek_slow_volts
                                                     : MANUAL_VOLTS;
  driveLift(err > 0 ? volts : -volts);
  return SEEK_RUNNING;
}

/*
 * idleStop
 * What manualControl() does with the motors when nothing is commanding them.
 *
 * HOLD ONLY IF THE Y MACRO PARKED THE LIFT. Everywhere else this coasts, which
 * is what releasing a bumper has always done and is not changing. But a parked
 * lift coasting is a macro that drives to 2.5" and then lets the lift leave
 * it -- so for as long as the park stands, the idle branch keeps the hold the
 * macro finished on. A bumper, or another press of Y, ends it.
 */
static void idleStop(bool parked) {
  liftStop(parked ? hold : coast);
}

/*
 * manualControl
 * THREAD. Runs the lift off the L1/L2 bumpers.
 *   L2 = cascade up at a fixed 12 V, all the way to the top. There is no
 *        software ceiling on a manual raise and there should not be one --
 *        driveLift() only ever refuses to go DOWN.
 *   L1 = cascade down at a fixed 12 V until the lidar says the lift is on the
 *        floor, which is the same thing an auton moveTo(0) does.
 *
 * Both directions are open loop, and neither is a controller: up the motors are
 * fighting gravity the whole way and the lift only moves as fast as they pull
 * it, and down there is nothing to close a loop around when the intent is
 * simply "all the way".
 *
 * Manual input beats an active move: pressing either bumper cancels it, so the
 * driver can always override an auton-commanded height.
 *
 * L1 goes dead once the lift is at the bottom -- see driveLift().
 *
 * The idle branch only stops the motors when no move owns them. Without that
 * guard this 10 ms stop() would strobe against the move's output and the lift
 * would stutter instead of holding.
 *
 * RAW MODE. With cascade_raw_mode set in config/tuning.cpp, none of the above
 * applies: both bumpers go straight to driveLiftRaw() and there is no bottom
 * stop, no sensor check and no controller. It is a match-day escape hatch for a
 * failed sensor, set before the match and left set -- there is no button for
 * it. Read the block on the flag in tuning.cpp before turning it on.
 */
void manualControl() {
  // The Y macro's state. seeking is the macro owning the lift; it survives the
  // button being released, which is the whole point of a press rather than a
  // hold. parked outlives the macro itself: it is what keeps the idle branch
  // holding 2.5" after the macro has stopped and gone away.
  bool seeking = false;
  bool parked = false;
  SeekState seek = {0, 0};
  bool y_was_down = false;

  while (true) {
    // Y IS A PRESS, NOT A HOLD: a rising edge starts the macro, and the lift
    // goes on seeking 2.5" with the button long since let go.
    //
    // Edge-detected here rather than with the waitForRelease() the wing and
    // claw toggles use, because those threads have nothing to do while they
    // block and this one does -- blocking until release would stop driving the
    // lift for as long as the driver's thumb was down, in the middle of the
    // move the press just asked for.
    bool y_down = controller_1.ButtonY.pressing();
    if (y_down && !y_was_down) {
      // Pressing again while it runs cancels it. A macro that can only be
      // called off by grabbing a bumper is one the driver cannot simply undo.
      // Cancelling does not stop the motors here -- clearing the flag drops
      // through to the idle branch below, which does it on this same tick.
      //
      // A press also ends any park: whether it is starting a fresh approach or
      // calling one off, the lift is no longer sitting on a height the macro
      // finished, so the idle branch goes back to coasting.
      seeking = !seeking;
      parked = false;
      seek.blind_msec = 0;
      seek.start_err = 0;
    }
    y_was_down = y_down;

    if (cascade_raw_mode) {
      // ===== Raw mode =====
      //
      // Bumper to motor, and nothing else. Cancelling every tick rather than
      // once on entry is what makes "no controller" true for the whole match:
      // it costs nothing while idle (cancelMove() is guarded), and it means an
      // auton move still running when driver control starts, or anything that
      // commands a height later, hands the motors back on the next tick
      // instead of fighting the driver for them.
      if (pid_active) cancelMove();

      if (controller_1.ButtonL2.pressing()) {
        seeking = parked = false;  // a bumper always takes the lift back
        driveLiftRaw(MANUAL_VOLTS);
      } else if (controller_1.ButtonL1.pressing()) {
        // Down at full volts with nothing watching for the floor. The driver is
        // the bottom stop here.
        seeking = parked = false;
        driveLiftRaw(-MANUAL_VOLTS);
      } else if (seeking) {
        // The macro reads the lidar, so raw mode does not change it. Raw mode
        // governs the two bumpers; a height this one cannot see is a height it
        // cannot go to either way.
        SeekResult r = seekTick(cascade_seek_height_in, seek);
        if (r != SEEK_RUNNING) {
          seeking = false;
          parked = (r == SEEK_PARKED);  // hold 2.5"; a give-up holds nothing
        }

      } else {
        // No move can own the motors in this mode, so the idle branch does not
        // need the guard the normal one below has.
        idleStop(parked);
      }
      wait(motion_tick_msec, msec);
      continue;
    }

    if (controller_1.ButtonL2.pressing()) {
      seeking = parked = false;  // a bumper always takes the lift back
      if (pid_active) cancelMove();
      driveLift(MANUAL_VOLTS);  // up, all the way to the top

    } else if (controller_1.ButtonL1.pressing()) {
      seeking = parked = false;
      if (pid_active) cancelMove();
      // Down at full volts. driveLift() swallows it once atBottom(), and holds
      // rather than coasting, so a driver leaning on L1 at the floor does
      // nothing at all.
      driveLift(-MANUAL_VOLTS);

    } else if (seeking) {
      // Same as the bumpers: the driver's button beats whatever move owned the
      // motors, or the two would fight for them tick by tick.
      if (pid_active) cancelMove();
      SeekResult r = seekTick(cascade_seek_height_in, seek);
      if (r != SEEK_RUNNING) {
        seeking = false;
        parked = (r == SEEK_PARKED);  // hold 2.5"; a give-up holds nothing
      }

    } else if (!pid_active) {
      idleStop(parked);
    }
    wait(motion_tick_msec, msec);
  }
}

}  // namespace cascade
