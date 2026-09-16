/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/pidtune.cpp                                                         */
/*                                                                            */
/*  The automated PID tune, for all four closed loops on the robot. Read       */
/*  tuner/pidtune.h first -- it explains what is scored, why the window is     */
/*  fixed, and why the noise floor is measured before anything is searched.    */
/*                                                                            */
/*  The structure deliberately mirrors tuner/autotune.cpp, which does the same */
/*  job for the LTV tolerances: save/restore, preflight, noise floor,          */
/*  coordinate descent with multiplicative probes, periodic drift check,       */
/*  paste-ready report. Where that file follows an S-curve and scores          */
/*  cross-track error, this one runs a single movement and scores ITAE.        */
/*                                                                            */
/*  ONE SEARCH, FOUR MODES. The modes differ in which gains are the knobs,     */
/*  what the trial move is, and how the score is read back. Everything else is */
/*  shared, because four copies of a coordinate descent is how four of them    */
/*  drift apart.                                                              */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "telemetry.h"
#include "subsystems/cascade.h"
#include "tuner/pidtune.h"
#include <cmath>
#include <cstdio>

namespace tuner {

// ============================================================================
// Modes
// ============================================================================

enum TrialKind {
  TRIAL_TURN,     // turnToAngle, scored on the heading error it closes
  TRIAL_DRIVE,    // driveTo, scored on the distance error it closes
  TRIAL_HEADING,  // driveTo started off-heading, scored on the STEERING channel
  TRIAL_CASCADE   // cascade::moveTo, sampled independently -- see runCascadeTrial
};

// A gain the search is allowed to move, and the rails it may not leave.
struct Knob {
  const char* name;
  double* value;
  double lo, hi;
};

// At most four: the cascade carries kp/ki/kd AND the gravity feedforward.
static const int MAX_KNOBS = 4;

struct Mode {
  const char* name;
  const char* unit;   // the score's error units, for printing
  TrialKind kind;
  Knob knobs[MAX_KNOBS];
  int knob_n;
};

struct PidTrial {
  double score;        // ITAE over the fixed window -- THE number
  double settle_msec;  // -1 = never settled
  double overshoot;    // error units past the target
  double final_err;
  double elapsed_msec;
  const char* reason;
  bool valid;
};

// ============================================================================
// Scoring
// ============================================================================

/*
 * scoreWindow
 * Turn a finished move into a score.
 *
 * The move's own ITAE covers however long it actually ran. If it ended before
 * the window closed -- which a good one does -- the remainder is charged at the
 * error the move finished on:
 *
 *     tail = final_err * (T^2 - t_end^2) / 2
 *
 * which is exactly the integral of t * |err| from t_end to T with the error
 * held at its final value. That is what stops "arrive early, two inches short"
 * from beating "arrive slightly later, on the target": ending sooner buys
 * nothing if the error is still there, because the window keeps charging for it.
 *
 * A move that RAN OVER the window is not truncated -- it is already worse than
 * anything that fit, and its full ITAE says by how much.
 *
 * `itae` and `final_err` are passed in rather than read off the stats, because
 * the heading mode scores a different channel of the same move.
 */
static double scoreWindow(double itae, double final_err, double elapsed_msec) {
  double window_s = pidtune_window_msec / 1000.0;
  double end_s = elapsed_msec / 1000.0;
  double score = itae;
  if (end_s < window_s) {
    score += final_err * (window_s * window_s - end_s * end_s) / 2.0;
  }
  return score;
}

// ============================================================================
// The trials
// ============================================================================

/*
 * runTurnTrial
 * One scored turn, then an unscored turn back to where it started.
 *
 * The return leg uses the same gains being tested, which is fine -- it is not
 * scored, it only has to end up near enough that the next trial starts from the
 * same place.
 */
static PidTrial runTurnTrial() {
  PidTrial t;
  t.score = 1e9; t.settle_msec = -1; t.overshoot = 0; t.final_err = 0;
  t.elapsed_msec = 0; t.reason = "not run"; t.valid = false;

  telemetry::setSettleBand(pidtune_settle_band_deg);

  double home = getInertialHeading();
  turnToAngle(home + pidtune_turn_deg, pidtune_move_limit_msec);

  const telemetry::MoveStats& st = telemetry::lastMove();
  if (!st.valid) { t.reason = "no ticks recorded"; return t; }
  t.score = scoreWindow(st.itae, st.final_err, st.elapsed_msec);
  t.settle_msec = st.settle_msec;
  t.overshoot = st.peak_overshoot;
  t.final_err = st.final_err;
  t.elapsed_msec = st.elapsed_msec;
  t.reason = st.reason;
  t.valid = true;

  wait(pidtune_settle_pause_msec, msec);
  turnToAngle(home, pidtune_move_limit_msec);
  wait(pidtune_settle_pause_msec, msec);
  return t;
}

/*
 * runDriveTrial
 * One scored drive out, then an unscored drive back.
 *
 * `score_heading` picks which of the move's two loops is graded. A drive runs
 * the distance PID and the heading PID at once, and they are separate tuning
 * problems, so the same trial serves both -- the only difference is which
 * accumulator is read back.
 *
 * When grading the heading loop the robot is deliberately started OFF-HEADING.
 * A drive that begins square gives the heading PID nothing to reject, and every
 * candidate scores the same near-zero number. The turn below rotates the robot,
 * then correct_angle is put back to the original heading -- so driveTo() aims
 * at where the robot WAS pointing, and the heading loop has a real step to
 * close. Without this the mode measures nothing.
 */
static PidTrial runDriveTrial(bool score_heading) {
  PidTrial t;
  t.score = 1e9; t.settle_msec = -1; t.overshoot = 0; t.final_err = 0;
  t.elapsed_msec = 0; t.reason = "not run"; t.valid = false;

  telemetry::setSettleBand(score_heading ? pidtune_settle_band_deg
                                         : pidtune_settle_band_in);

  double home = correct_angle;
  if (score_heading) {
    turnToAngle(home + pidtune_heading_offset_deg, pidtune_move_limit_msec);
    correct_angle = home;  // aim the drive's heading PID back at the start line
    wait(pidtune_settle_pause_msec, msec);
  }

  driveTo(pidtune_drive_in, pidtune_move_limit_msec);

  const telemetry::MoveStats& st = telemetry::lastMove();
  if (!st.valid) { t.reason = "no ticks recorded"; return t; }
  if (score_heading) {
    t.score = scoreWindow(st.itae_heading, st.final_err_heading, st.elapsed_msec);
    t.final_err = st.final_err_heading;
    // settle/overshoot are measured on the PRIMARY channel, which here is
    // distance -- not what this mode is grading. Report nothing rather than
    // something misleading.
    t.settle_msec = -1;
    t.overshoot = 0;
  } else {
    t.score = scoreWindow(st.itae, st.final_err, st.elapsed_msec);
    t.final_err = st.final_err;
    t.settle_msec = st.settle_msec;
    t.overshoot = st.peak_overshoot;
  }
  t.elapsed_msec = st.elapsed_msec;
  t.reason = st.reason;
  t.valid = true;

  // Back down the lane, unscored, and re-square so the next trial starts
  // pointing where this one did.
  wait(pidtune_settle_pause_msec, msec);
  driveTo(-pidtune_drive_in, pidtune_move_limit_msec);
  turnToAngle(home, pidtune_move_limit_msec);
  correct_angle = home;
  wait(pidtune_settle_pause_msec, msec);
  return t;
}

/*
 * runCascadeTrial
 * One scored UP move of the lift, sampled by this function rather than through
 * the MoveStats hook.
 *
 * WHY NOT THE HOOK. cascade::pidTask() does not call telemetry::motion*, and it
 * must not start: cascade moves are NON-BLOCKING and run concurrently with
 * drive moves in real autons, so a single global MoveStats would have a lift
 * move and a drive move overwriting each other's scores. Sampling here keeps
 * the two independent, and costs nothing but this loop.
 *
 * Sampling for the whole window also means no tail term is needed -- the
 * settling is measured rather than extrapolated.
 *
 * The UP move is the one scored: it fights gravity the whole way and covers the
 * stall zone where up-moves are documented to settle short.
 */
static PidTrial runCascadeTrial() {
  PidTrial t;
  t.score = 1e9; t.settle_msec = -1; t.overshoot = 0; t.final_err = 0;
  t.elapsed_msec = 0; t.reason = "not run"; t.valid = false;

  // Get to the bottom of the cycle first, unscored.
  cascade::moveTo(pidtune_cascade_low_in, pidtune_move_limit_msec);
  double wait_start = Brain.timer(msec);
  while (cascade::isPidActive() &&
         Brain.timer(msec) - wait_start < pidtune_move_limit_msec + cascade_drop_grace_msec) {
    wait(motion_tick_msec, msec);
  }
  wait(pidtune_settle_pause_msec, msec);

  // The scored up-move.
  double target = pidtune_cascade_high_in;
  cascade::moveTo(target, pidtune_move_limit_msec);

  double t0 = Brain.timer(msec);
  double prev_t = t0;
  double itae = 0, peak_over = 0, final_err = 0;
  double settle_since = -1;
  bool in_band = false;
  int ticks = 0;

  while (Brain.timer(msec) - t0 < pidtune_window_msec) {
    double now = Brain.timer(msec);
    double dt = (now - prev_t) / 1000.0;
    prev_t = now;
    double elapsed_s = (now - t0) / 1000.0;

    double err = target - cascade::height();
    if (dt > 0 && dt < 0.5) itae += elapsed_s * fabs(err) * dt;

    // The move starts below the target, so the error starts POSITIVE and
    // overshoot is it going negative.
    if (-err > peak_over) peak_over = -err;

    if (fabs(err) <= pidtune_settle_band_in) {
      if (!in_band) { in_band = true; settle_since = now; }
    } else {
      in_band = false;
      settle_since = -1;
    }
    final_err = fabs(err);
    ticks++;
    wait(motion_tick_msec, msec);
  }

  if (ticks == 0) { t.reason = "no samples"; return t; }
  t.score = itae;  // full window sampled -- no tail term needed
  t.settle_msec = (in_band && settle_since >= 0) ? settle_since - t0 : -1;
  t.overshoot = peak_over;
  t.final_err = final_err;
  t.elapsed_msec = Brain.timer(msec) - t0;
  t.reason = "window";
  t.valid = true;
  return t;
}

static PidTrial runTrial(const Mode& m) {
  switch (m.kind) {
    case TRIAL_TURN:    return runTurnTrial();
    case TRIAL_DRIVE:   return runDriveTrial(false);
    case TRIAL_HEADING: return runDriveTrial(true);
    default:            return runCascadeTrial();
  }
}

// ============================================================================
// Reporting
// ============================================================================

/*
 * showResult
 * The finished tune on the brain screen. mono20 gives about eight usable rows
 * on the 480x240 panel, which fits four gains plus the score and the verdict --
 * the console gets the full per-trial table.
 *
 * Left on the screen when the routine returns, deliberately: the whole point of
 * putting it here is that somebody can read it off the robot after it has
 * stopped moving, without a laptop attached.
 */
static void showResult(const Mode& m, bool improved, double start_score,
                       double best_score, double noise, int trials,
                       const double* vals, const char* why) {
  Brain.Screen.clearScreen(black);
  Brain.Screen.setFont(mono20);
  Brain.Screen.setPenColor(improved ? green : yellow);
  Brain.Screen.printAt(10, 22, false, "%s PID: %s", m.name,
                       improved ? "IMPROVED" : "NO CHANGE");

  Brain.Screen.setPenColor(white);
  if (improved) {
    for (int i = 0; i < m.knob_n; i++) {
      Brain.Screen.printAt(10, 50 + 24 * i, false, "%s = %.4f", m.knobs[i].name, vals[i]);
    }
  } else {
    Brain.Screen.printAt(10, 50, false, "keep what you have");
    Brain.Screen.printAt(10, 74, false, "nothing beat the noise");
  }

  Brain.Screen.printAt(10, 165, false, "score %.1f -> %.1f", start_score, best_score);
  Brain.Screen.printAt(10, 189, false, "noise %.1f  trials %d", noise, trials);
  Brain.Screen.setPenColor(improved ? white : yellow);
  Brain.Screen.printAt(10, 213, false, "%s", why);

  // And the same verdict on the controller, so it is readable from the field.
  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("%s %s", m.name, improved ? "IMPROVED" : "NO CHANGE");
  controller_1.Screen.setCursor(2, 1);
  if (improved && m.knob_n >= 3) {
    controller_1.Screen.print("%.3f %.3f %.2f", vals[0], vals[1], vals[2]);
  } else if (improved) {
    controller_1.Screen.print("%.3f", vals[0]);
  } else {
    controller_1.Screen.print("keep current gains");
  }
  controller_1.Screen.setCursor(3, 1);
  controller_1.Screen.print("%.1f->%.1f n%.1f", start_score, best_score, noise);
}

// ============================================================================
// Preflight
// ============================================================================

static bool preflight(const Mode& m) {
  bool ok = true;

  double batt = Brain.Battery.voltage(volt);
  if (batt < 12.0) {
    printf("# REFUSING TO RUN: battery at %.2f V. This is minutes of repeated\n", batt);
    printf("#   full-effort moves and wants a fresh pack (>= 12.0 V). Tuning on\n");
    printf("#   a flat battery fits gains to a robot you will not play a match on.\n");
    ok = false;
  }

  // A zero proportional gain is not a starting point the search can work from:
  // every multiplicative probe of 0 is 0, so the knob can never leave. (ki and
  // kf legitimately start at 0 and are stepped off it -- kp is the one that
  // must already be roughly right.)
  if (fabs(*m.knobs[0].value) < 1e-9) {
    printf("# REFUSING TO RUN: %s is zero. The probes here are MULTIPLICATIVE,\n",
           m.knobs[0].name);
    printf("#   so a gain at zero can never move. Put a rough value in first.\n");
    ok = false;
  }

  if (pidtune_window_msec <= 0 || pidtune_move_limit_msec <= 0) {
    printf("# REFUSING TO RUN: pidtune_window_msec / pidtune_move_limit_msec\n");
    printf("#   must both be positive.\n");
    ok = false;
  }

  if (m.kind == TRIAL_CASCADE) {
    // A "low" target on the bottom stop ends on atBottom() rather than on the
    // controller, so the trial would score the floor instead of the gains.
    double floor_in = cascade_bottom_stop_in + cascade_bottom_arrive_in;
    if (pidtune_cascade_low_in <= floor_in) {
      printf("# REFUSING TO RUN: pidtune_cascade_low_in (%.2f) is at or below\n",
             pidtune_cascade_low_in);
      printf("#   the bottom stop (%.2f), so the move would end on the floor\n",
             floor_in);
      printf("#   rather than on the controller. Raise it.\n");
      ok = false;
    }
    if (pidtune_cascade_high_in >= cascade_lidar_max_in) {
      printf("# REFUSING TO RUN: pidtune_cascade_high_in (%.2f) is at or above\n",
             pidtune_cascade_high_in);
      printf("#   cascade_lidar_max_in (%.2f), where readings are thrown out as\n",
             cascade_lidar_max_in);
      printf("#   implausible -- the lift would go blind there. Lower it.\n");
      ok = false;
    }
    if (!cascade_pid_moves) {
      printf("# REFUSING TO RUN: cascade_pid_moves is false, so a cascade move is\n");
      printf("#   bang-bang on the lidar and the gains this tunes are not read.\n");
      printf("#   Set it true in config/tuning.cpp first.\n");
      ok = false;
    }
  }

  return ok;
}

// ============================================================================
// The search
// ============================================================================

static void tunePid(Mode m) {
  // ---- Save everything we are allowed to touch --------------------------
  double saved[MAX_KNOBS];
  for (int i = 0; i < m.knob_n; i++) saved[i] = *m.knobs[i].value;
  bool saved_log = motion_log;
  bool saved_heading_hold = heading_correction;

  // The per-tick CSV costs enough loop time to move the derivative term -- and
  // the derivative term is one of the things being searched. Scoring runs
  // independently of this flag (see telemetry.h), so turning it off loses
  // nothing the tuner needs.
  motion_log = false;

  // The heading-hold thread drives the chassis whenever no movement owns it,
  // which is precisely the settling window this tune measures.
  //
  // NOTE this does not come back: correctHeading() returns when the flag goes
  // false, and its `static thread` will not respawn. Harmless for a debug
  // routine that ends the autonomous period, but it is why the flag is restored
  // below rather than the thread.
  heading_correction = false;

  printf("\n# ================ %s PID AUTOTUNE ================\n", m.name);
  printf("# Scoring ITAE over a fixed %.0f ms window.\n", pidtune_window_msec);
  switch (m.kind) {
    case TRIAL_TURN:
      printf("# Each trial turns %.0f deg and back. Needs no space beyond the robot.\n",
             pidtune_turn_deg);
      break;
    case TRIAL_DRIVE:
      printf("# Each trial drives %.0f in and back. NEEDS A CLEAR LANE.\n",
             pidtune_drive_in);
      printf("# Tune the TURN and HEADING first -- this move is steered by the\n");
      printf("# heading PID the whole way.\n");
      break;
    case TRIAL_HEADING:
      printf("# Each trial starts %.0f deg off-heading and drives %.0f in, scoring\n",
             pidtune_heading_offset_deg, pidtune_drive_in);
      printf("# how well the heading loop pulls it straight. NEEDS A CLEAR LANE.\n");
      break;
    default:
      printf("# Each trial raises the lift %.1f -> %.1f in. Keep hands clear.\n",
             pidtune_cascade_low_in, pidtune_cascade_high_in);
      break;
  }
  printf("# Press and hold Button B at any trial boundary to abort.\n");

  if (!preflight(m)) {
    printf("# ================================================\n\n");
    motion_log = saved_log;
    heading_correction = saved_heading_hold;
    return;
  }

  printf("# starting gains:");
  for (int i = 0; i < m.knob_n; i++) {
    printf(" %s=%.4f", m.knobs[i].name, *m.knobs[i].value);
  }
  printf("\n");
  controller_1.rumble("---");
  wait(2000, msec);

  if (m.kind == TRIAL_CASCADE) cascade::start();

  int trials = 0;
  bool stop = false;
  const char* stop_why = "finished";

  // ---- Step 1: the noise floor ------------------------------------------
  //
  // Identical runs, back to back. How far apart they land is how much this
  // robot's score moves for reasons that have nothing to do with gains. Every
  // comparison after this is measured against that number, which is the
  // difference between tuning and superstition.
  int n_base = pidtune_baseline_runs;
  if (n_base < 3) n_base = 3;
  if (n_base > 7) n_base = 7;
  double base[7];

  printf("\n# --- step 1/2: noise floor (%d identical runs) ---\n", n_base);
  for (int i = 0; i < n_base; i++) {
    if (controller_1.ButtonB.pressing()) { stop = true; stop_why = "aborted by button B"; break; }
    PidTrial r = runTrial(m);
    trials++;
    printf("#  baseline %d/%d: score=%.1f settle=%.0fms over=%.2f%s final=%.2f%s (%s)%s\n",
           i + 1, n_base, r.score, r.settle_msec, r.overshoot, m.unit,
           r.final_err, m.unit, r.reason, r.valid ? "" : "  <-- REJECTED");
    if (!r.valid) {
      printf("# ABORTING: a baseline run produced no data. Nothing measured after\n");
      printf("#   this would mean anything.\n");
      stop = true;
      stop_why = "baseline rejected";
      break;
    }
    base[i] = r.score;
  }

  if (stop) {
    for (int i = 0; i < m.knob_n; i++) *m.knobs[i].value = saved[i];
    motion_log = saved_log;
    heading_correction = saved_heading_hold;
    stopChassis(vex::hold);
    printf("# %s\n# ================================================\n\n", stop_why);
    return;
  }

  double lo = base[0], hi = base[0], sum = 0;
  for (int i = 0; i < n_base; i++) {
    if (base[i] < lo) lo = base[i];
    if (base[i] > hi) hi = base[i];
    sum += base[i];
  }
  // Range, not a standard deviation: with n this small the range is both the
  // honest statistic and the conservative one.
  double noise = hi - lo;
  // Mean with the extremes dropped, so one unlucky run cannot set a baseline
  // that nothing can beat (nor one lucky run set one nothing can meet).
  double med = (n_base > 2) ? (sum - lo - hi) / (n_base - 2) : sum / n_base;

  double best_score = med;
  double start_score = med;
  printf("#  noise floor = %.2f   (baseline %.2f, spread %.2f..%.2f)\n",
         noise, med, lo, hi);
  if (noise > 0.5 * med) {
    printf("#  WARNING: the noise floor is more than half the score itself. This\n");
    printf("#  robot's run-to-run repeatability is poor enough that the search\n");
    printf("#  below will probably find nothing, and that is a real answer -- it\n");
    printf("#  points at the mechanism or the sensing, not at the gains.\n");
  }

  // ---- Step 2: coordinate descent ----------------------------------------
  //
  // Knob order is set by each mode below, and it matters: kp first because it
  // does most of the work and the rest are corrections to it, kd last because
  // it is the noisiest.
  const double PASS1[] = { 0.5, 2.0 };
  const double PASS2[] = { 0.75, 1.35 };
  int accepted = 0;

  for (int pass = 0; pass < 2 && !stop; pass++) {
    const double* mult = (pass == 0) ? PASS1 : PASS2;
    printf("\n# --- step 2/2: coordinate descent, pass %d of 2 (x%.2f / x%.2f) ---\n",
           pass + 1, mult[0], mult[1]);

    for (int k = 0; k < m.knob_n && !stop; k++) {
      Knob& knob = m.knobs[k];

      // Both probes are measured against the value this knob STARTED the pass
      // at, not against whatever has been accepted since. Compounding them
      // would make the second probe of an accepted first probe land back on the
      // starting value (x0.5 then x2), spending a trial to re-measure something
      // already known.
      double pass_start = *knob.value;
      double incumbent = pass_start;

      for (int p = 0; p < 2 && !stop; p++) {
        double cand = pass_start * mult[p];

        // A gain sitting at exactly zero cannot be probed multiplicatively.
        // ki and the cascade's kf legitimately start there, so step off zero
        // once rather than skipping the knob for the whole run.
        if (fabs(pass_start) < 1e-12) {
          cand = (knob.hi > 0) ? fmin(0.01, knob.hi) : 0.0;
        }

        bool railed = false;
        if (cand < knob.lo) { cand = knob.lo; railed = true; }
        if (cand > knob.hi) { cand = knob.hi; railed = true; }
        if (fabs(cand - *knob.value) < 1e-12) {
          printf("#  %-14s x%.2f -> %.4f: already there or at a rail, skipped\n",
                 knob.name, mult[p], cand);
          continue;
        }

        *knob.value = cand;

        if (controller_1.ButtonB.pressing()) { stop = true; stop_why = "aborted by button B"; break; }
        PidTrial r = runTrial(m);
        trials++;

        bool better = r.valid && (r.score < best_score - noise);
        printf("#  %-14s %8.4f -> score=%7.1f settle=%6.0fms over=%5.2f%s final=%5.2f%s  %s%s\n",
               knob.name, cand, r.score, r.settle_msec, r.overshoot, m.unit,
               r.final_err, m.unit,
               !r.valid ? "REJECTED"
                        : (better ? "ACCEPTED" : "no better than noise"),
               railed ? "  [at rail]" : "");

        if (better) {
          incumbent = cand;
          best_score = r.score;
          accepted++;
        } else {
          *knob.value = incumbent;
        }

        // ---- Drift check -------------------------------------------------
        //
        // Re-run the current best configuration and see whether it still scores
        // what it scored before. If it does not, something physical has moved
        // -- battery sag, debris on a wheel, the robot having walked -- and
        // every comparison from here on is against a different robot.
        if (pidtune_drift_every > 0 && trials % pidtune_drift_every == 0 && !stop) {
          if (controller_1.ButtonB.pressing()) { stop = true; stop_why = "aborted by button B"; break; }
          PidTrial d = runTrial(m);
          trials++;
          double delta = fabs(d.score - best_score);
          printf("#  [drift check] best config re-run: score=%.1f vs %.1f expected"
                 " (delta %.1f, limit %.1f)\n",
                 d.score, best_score, delta, 2.0 * noise);
          if (!d.valid || delta > 2.0 * noise) {
            printf("#  STOPPING: the robot no longer scores what it scored at the\n");
            printf("#  start. Everything after the last clean trial would be\n");
            printf("#  measured against a different machine.\n");
            stop = true;
            stop_why = "drifted mid-run";
          }
        }
      }
    }
  }

  // ---- Report -------------------------------------------------------------
  double found[MAX_KNOBS];
  for (int i = 0; i < m.knob_n; i++) found[i] = *m.knobs[i].value;

  // Restore BEFORE reporting, so that every exit path out of this function
  // leaves the robot exactly as it was found. The numbers above are a
  // recommendation, not an installation.
  for (int i = 0; i < m.knob_n; i++) *m.knobs[i].value = saved[i];
  motion_log = saved_log;
  heading_correction = saved_heading_hold;
  stopChassis(vex::hold);
  prev_left_output = 0;
  prev_right_output = 0;

  double gain = start_score - best_score;
  bool real = (gain > noise);

  printf("\n# ================ %s PID RESULT ================\n", m.name);
  printf("# %s after %d trials.\n", stop_why, trials);
  printf("# noise floor .......... %.2f\n", noise);
  printf("# baseline score ....... %.2f\n", start_score);
  printf("# best score ........... %.2f\n", best_score);
  printf("# improvement .......... %.2f (%.1f%%), %s the noise floor\n",
         gain, (start_score > 0) ? 100.0 * gain / start_score : 0.0,
         real ? "ABOVE" : "below");
  printf("# candidates accepted .. %d\n#\n", accepted);

  if (real) {
    printf("# PASTE INTO config/tuning.cpp:\n");
    for (int i = 0; i < m.knob_n; i++) {
      printf("double %s = %.4f;\n", m.knobs[i].name, found[i]);
    }
    printf("#\n# Nothing was changed on the robot -- the gains above are only a\n");
    printf("# recommendation until you paste them in and rebuild.\n");
  } else {
    printf("# NO CHANGE RECOMMENDED. Nothing the search tried beat the starting\n");
    printf("# gains by more than this robot's own run-to-run spread.\n#\n");
    printf("# This is a legitimate and common result, not a failure. It means the\n");
    printf("# gains are no longer what limits this movement -- look at the\n");
    printf("# mechanism, the battery, or the loop upstream of this one instead.\n");
  }
  printf("# ================================================\n\n");

  showResult(m, real, start_score, best_score, noise, trials, found, stop_why);
  controller_1.rumble(real ? "..-" : "---");
}

// ============================================================================
// The four entry points
// ============================================================================

void tunePidTurn() {
  Mode m;
  m.name = "TURN";
  m.unit = "deg";
  m.kind = TRIAL_TURN;
  m.knob_n = 3;
  m.knobs[0] = Knob{ "turn_kp", &turn_kp, pidtune_kp_lo, pidtune_kp_hi };
  m.knobs[1] = Knob{ "turn_ki", &turn_ki, pidtune_ki_lo, pidtune_ki_hi };
  m.knobs[2] = Knob{ "turn_kd", &turn_kd, pidtune_kd_lo, pidtune_kd_hi };
  tunePid(m);
}

void tunePidHeading() {
  Mode m;
  m.name = "HEADING";
  m.unit = "deg";
  m.kind = TRIAL_HEADING;
  m.knob_n = 3;
  m.knobs[0] = Knob{ "heading_correction_kp", &heading_correction_kp, pidtune_kp_lo, pidtune_kp_hi };
  m.knobs[1] = Knob{ "heading_correction_ki", &heading_correction_ki, pidtune_ki_lo, pidtune_ki_hi };
  m.knobs[2] = Knob{ "heading_correction_kd", &heading_correction_kd, pidtune_kd_lo, pidtune_kd_hi };
  tunePid(m);
}

void tunePidDrive() {
  Mode m;
  m.name = "DRIVE";
  m.unit = "in";
  m.kind = TRIAL_DRIVE;
  m.knob_n = 3;
  m.knobs[0] = Knob{ "distance_kp", &distance_kp, pidtune_kp_lo, pidtune_kp_hi };
  m.knobs[1] = Knob{ "distance_ki", &distance_ki, pidtune_ki_lo, pidtune_ki_hi };
  m.knobs[2] = Knob{ "distance_kd", &distance_kd, pidtune_kd_lo, pidtune_kd_hi };
  tunePid(m);
}

void tunePidCascade() {
  Mode m;
  m.name = "LIFT";
  m.unit = "in";
  m.kind = TRIAL_CASCADE;
  m.knob_n = 4;
  m.knobs[0] = Knob{ "cascade_kp", &cascade_kp, pidtune_kp_lo, pidtune_kp_hi };
  // kf before ki and kd: the lift's standing complaint is up-moves settling
  // short, and a gravity feedforward addresses that directly rather than by
  // waiting for error to accumulate.
  m.knobs[1] = Knob{ "cascade_kf", &cascade_kf, pidtune_kf_lo, pidtune_kf_hi };
  m.knobs[2] = Knob{ "cascade_ki", &cascade_ki, pidtune_ki_lo, pidtune_ki_hi };
  m.knobs[3] = Knob{ "cascade_kd", &cascade_kd, pidtune_kd_lo, pidtune_kd_hi };
  tunePid(m);
}

}  // namespace tuner
