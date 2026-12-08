/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/pidtune.cpp                                                         */
/*                                                                            */
/*  The automated PID tune, for all three closed loops on the robot. Read       */
/*  tuner/pidtune.h first -- it explains what is scored, why the window is     */
/*  fixed, and why the noise floor is measured before anything is searched.    */
/*                                                                            */
/*  The structure deliberately mirrors tuner/autotune.cpp, which does the same */
/*  job for the LTV tolerances: save/restore, preflight, noise floor,          */
/*  coordinate descent with multiplicative probes, periodic drift check,       */
/*  paste-ready report. Where that file follows an S-curve and scores          */
/*  cross-track error, this one runs a single movement and scores ITAE.        */
/*                                                                            */
/*  ONE SEARCH, THREE MODES. The modes differ in which gains are the knobs,     */
/*  what the trial move is, and how the score is read back. Everything else is */
/*  shared, because three copies of a coordinate descent is how four of them    */
/*  drift apart.                                                              */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "telemetry.h"
#include "tuner/pidtune.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace tuner {

// ============================================================================
// Modes
// ============================================================================

enum TrialKind {
  TRIAL_TURN,     // turnToAngle, scored on the heading error it closes
  TRIAL_DRIVE,    // driveTo, scored on the distance error it closes
  TRIAL_HEADING   // driveTo started off-heading, scored on the STEERING channel
};

// A gain the search is allowed to move, and the rails it may not leave.
struct Knob {
  const char* name;
  double* value;
  double lo, hi;
};

// At most four knobs in a mode; the three drive loops each use kp/ki/kd.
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
  int legs;            // scored moves in the trial
  int arrived;         // how many of them ended on the PID's own arrival exit
  int big_path;        // ...of those, how many arrived outside the small tolerance
  double slowest_exit_msec;  // longest a scored move took to return
  char detail[96];     // optional second line under the trial; "" = none
};

static void clearTrial(PidTrial& t, const char* reason) {
  t.score = 1e9; t.settle_msec = -1; t.overshoot = 0; t.final_err = 0;
  t.elapsed_msec = 0; t.reason = reason; t.valid = false;
  t.legs = 0; t.arrived = 0; t.big_path = 0; t.slowest_exit_msec = 0;
  t.detail[0] = '\0';
}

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

/*
 * exitCharge
 * The other half of the turn and drive scores: how long the move took to end
 * on its own "arrived" exit. A move that ended any other way -- timeout,
 * stalled -- is charged the whole pidtune_move_limit_msec, because in an auton
 * that is a move that sits until its time limit and stops wherever it is.
 *
 * Also counts the leg into the trial's arrival tally. An arrival with the
 * final error outside `small_tol` came through the big-tolerance path, which
 * waits turn_big_settle_msec / drive_big_settle_msec before firing; those are
 * counted separately, because a tune full of them is one where the gains
 * cannot get the robot inside the small tolerance and slow enough at once.
 */
static double exitCharge(const telemetry::MoveStats& st, double small_tol,
                         PidTrial& t) {
  t.legs++;
  if (st.elapsed_msec > t.slowest_exit_msec) t.slowest_exit_msec = st.elapsed_msec;
  if (strcmp(st.reason, "arrived") != 0) return pidtune_move_limit_msec;
  t.arrived++;
  if (st.final_err > small_tol) t.big_path++;
  return st.elapsed_msec;
}

// Blend the two halves, each as a percentage of its reference.
static double blendPct(double itae, double itae_ref, double exit_ms,
                       double exit_ref) {
  double w = pidtune_arrival_weight;
  double itae_pct = (itae_ref > 0) ? 100.0 * itae / itae_ref : 100.0;
  double exit_pct = (exit_ref > 0) ? 100.0 * exit_ms / exit_ref : 100.0;
  return (1.0 - w) * itae_pct + w * exit_pct;
}

// ============================================================================
// The trials
// ============================================================================

static const int MAX_TURN_ANGLES =
    sizeof(pidtune_turn_angles_deg) / sizeof(pidtune_turn_angles_deg[0]);

// What each angle scored on the first turn trial of the run, which every later
// trial is measured against -- see runTurnTrial. tunePidTurn() clears it.
static double turn_ref[MAX_TURN_ANGLES];
static double turn_exit_ref[MAX_TURN_ANGLES];
static bool turn_ref_set = false;

// The same for the drive mode: its first trial's ITAE and exit time.
static double drive_ref = 0;
static double drive_exit_ref = 0;
static bool drive_ref_set = false;

// How many angles are in use: the list ends at the first 0.
static int turnAngleCount() {
  int n = 0;
  while (n < MAX_TURN_ANGLES && pidtune_turn_angles_deg[n] > 0) n++;
  return n;
}

/*
 * runTurnTrial
 * Every angle in pidtune_turn_angles_deg, each turned right and then back left,
 * with BOTH legs scored.
 *
 * The return leg used to go unscored. Scoring it costs nothing -- the robot has
 * to come back anyway -- and it is the only thing that tests the other
 * direction; a drive that turns better one way than the other would otherwise
 * be tuned on its good side alone.
 *
 * Both legs name their direction. The shortest-way turnToAngle() cannot do a
 * clean 180: half a degree past it on the way out and the "short" way home is
 * round the same way again.
 *
 * WEIGHTING. Raw ITAE grows much faster than the angle -- a 180 is both larger
 * and longer, and the score charges for both -- so summing raw scores would let
 * the biggest turn outvote the rest, and the search would tune for 180s. Each
 * angle is instead scored as a percentage of what it scored on the first trial
 * of the run, and the trial's score is the mean of those percentages. Every
 * angle gets an equal say, the baseline lands near 100, and lower is better.
 */
static PidTrial runTurnTrial() {
  PidTrial t;
  clearTrial(t, "arrived");

  telemetry::setSettleBand(pidtune_settle_band_deg);

  int n = turnAngleCount();
  double home = getInertialHeading();
  double raw[MAX_TURN_ANGLES];
  double raw_exit[MAX_TURN_ANGLES];
  double worst_over_at = 0;
  bool all_settled = true;

  for (int i = 0; i < n; i++) {
    raw[i] = 0;
    raw_exit[i] = 0;
    for (int leg = 0; leg < 2; leg++) {
      if (leg == 0) {
        turnToAngle(home + pidtune_turn_angles_deg[i], vex::turnType::right,
                    pidtune_move_limit_msec);
      } else {
        turnToAngle(home, vex::turnType::left, pidtune_move_limit_msec);
      }

      const telemetry::MoveStats& st = telemetry::lastMove();
      if (!st.valid) { t.reason = "no ticks recorded"; return t; }
      raw[i] += scoreWindow(st.itae, st.final_err, st.elapsed_msec);
      raw_exit[i] += exitCharge(st, turn_tolerance_deg, t);

      // The worst leg speaks for the trial: one turn that overshoots or never
      // settles is the thing to know about, and a mean would hide it.
      if (st.peak_overshoot > t.overshoot) {
        t.overshoot = st.peak_overshoot;
        worst_over_at = pidtune_turn_angles_deg[i];
      }
      if (st.final_err > t.final_err) t.final_err = st.final_err;
      if (st.settle_msec < 0) all_settled = false;
      else if (st.settle_msec > t.settle_msec) t.settle_msec = st.settle_msec;
      if (strcmp(st.reason, "arrived") != 0) t.reason = st.reason;
      t.elapsed_msec += st.elapsed_msec;

      wait(pidtune_settle_pause_msec, msec);
    }
  }
  if (!all_settled) t.settle_msec = -1;

  if (!turn_ref_set) {
    for (int i = 0; i < n; i++) {
      turn_ref[i] = raw[i];
      turn_exit_ref[i] = raw_exit[i];
    }
    turn_ref_set = true;
  }

  // The per-angle breakdown goes on the line under the trial, so a candidate
  // that helped the 180s by hurting the 20s says so instead of hiding inside
  // the mean.
  double sum = 0;
  int len = snprintf(t.detail, sizeof(t.detail), "%% of first run:");
  for (int i = 0; i < n; i++) {
    double pct = blendPct(raw[i], turn_ref[i], raw_exit[i], turn_exit_ref[i]);
    sum += pct;
    if (len > 0 && len < (int)sizeof(t.detail)) {
      len += snprintf(t.detail + len, sizeof(t.detail) - len, " %.0f=%.0f",
                      pidtune_turn_angles_deg[i], pct);
    }
  }
  if (t.overshoot > 0 && len > 0 && len < (int)sizeof(t.detail)) {
    snprintf(t.detail + len, sizeof(t.detail) - len, "  worst over @%.0f",
             worst_over_at);
  }

  t.score = sum / n;
  t.valid = true;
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
  clearTrial(t, "not run");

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
    // Like the turn: ITAE and exit time, each as a percentage of the first
    // trial of the run, blended by pidtune_arrival_weight.
    double itae = scoreWindow(st.itae, st.final_err, st.elapsed_msec);
    double exit_ms = exitCharge(st, drive_tolerance_in, t);
    if (!drive_ref_set) {
      drive_ref = itae;
      drive_exit_ref = exit_ms;
      drive_ref_set = true;
    }
    t.score = blendPct(itae, drive_ref, exit_ms, drive_exit_ref);
    snprintf(t.detail, sizeof(t.detail), "ITAE %.2f, exit %.0f ms (%s)",
             itae, exit_ms, st.reason);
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

static PidTrial runTrial(const Mode& m) {
  switch (m.kind) {
    case TRIAL_TURN:    return runTurnTrial();
    case TRIAL_DRIVE:   return runDriveTrial(false);
    case TRIAL_HEADING: return runDriveTrial(true);
    default:            return runDriveTrial(true);
  }
}

// ============================================================================
// Reporting
// ============================================================================

// One line per trial on how its moves ENDED -- the half of the score that the
// auton timeouts in the logs were about. Nothing for the heading mode, whose
// moves are scored on the steering, not on when they stop.
static void printArrivals(const PidTrial& r) {
  if (r.legs == 0) return;
  printf("#      arrived %d/%d (%d via the big tolerance), slowest move %.0f ms\n",
         r.arrived, r.legs, r.big_path, r.slowest_exit_msec);
}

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
  // every multiplicative probe of 0 is 0, so the knob can never leave. (ki
  // legitimately starts at 0 and is stepped off it -- kp is the one that
  // must already be roughly right.)
  if (fabs(*m.knobs[0].value) < 1e-9) {
    printf("# REFUSING TO RUN: %s is zero. The probes here are MULTIPLICATIVE,\n",
           m.knobs[0].name);
    printf("#   so a gain at zero can never move. Put a rough value in first.\n");
    ok = false;
  }

  if (m.kind == TRIAL_TURN && turnAngleCount() == 0) {
    printf("# REFUSING TO RUN: pidtune_turn_angles_deg is empty -- its first\n");
    printf("#   entry is 0, and the list ends at the first 0.\n");
    ok = false;
  }

  if (pidtune_arrival_weight < 0 || pidtune_arrival_weight > 1) {
    printf("# REFUSING TO RUN: pidtune_arrival_weight is %.2f; it must be\n",
           pidtune_arrival_weight);
    printf("#   between 0 (ITAE only) and 1 (exit time only).\n");
    ok = false;
  }

  if (pidtune_window_msec <= 0 || pidtune_move_limit_msec <= 0) {
    printf("# REFUSING TO RUN: pidtune_window_msec / pidtune_move_limit_msec\n");
    printf("#   must both be positive.\n");
    ok = false;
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
  printf("# Scoring ITAE over a fixed %.0f ms window", pidtune_window_msec);
  if (m.kind == TRIAL_HEADING) {
    printf(".\n");
  } else {
    printf(", blended %.0f/%.0f with the time\n# until the move's own arrived exit fires"
           " (never arrived = %.0f ms).\n",
           100.0 * (1.0 - pidtune_arrival_weight), 100.0 * pidtune_arrival_weight,
           pidtune_move_limit_msec);
  }
  switch (m.kind) {
    case TRIAL_TURN:
      printf("# Each trial turns");
      for (int i = 0; i < turnAngleCount(); i++) {
        printf(" %.0f", pidtune_turn_angles_deg[i]);
      }
      printf(" deg, each right and back left, all scored.\n");
      printf("# Score = mean over angles of each angle's score as %% of the first\n");
      printf("# run, so the baseline is ~100 and lower is better. Needs no space\n");
      printf("# beyond the robot.\n");
      break;
    case TRIAL_DRIVE:
      printf("# Each trial drives %.0f in and back. NEEDS A CLEAR LANE.\n",
             pidtune_drive_in);
      printf("# Score is %% of the first run: the baseline is ~100, lower is better.\n");
      printf("# Tune the TURN and HEADING first -- this move is steered by the\n");
      printf("# heading PID the whole way.\n");
      break;
    case TRIAL_HEADING:
      printf("# Each trial starts %.0f deg off-heading and drives %.0f in, scoring\n",
             pidtune_heading_offset_deg, pidtune_drive_in);
      printf("# how well the heading loop pulls it straight. NEEDS A CLEAR LANE.\n");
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
    printArrivals(r);
    if (r.detail[0]) printf("#      %s\n", r.detail);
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
        // ki legitimately starts there, so step off zero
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
        if (r.detail[0]) printf("#      %s\n", r.detail);
        printArrivals(r);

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
// The three entry points
// ============================================================================

void tunePidTurn() {
  // A new run measures its own per-angle reference -- see runTurnTrial.
  turn_ref_set = false;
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
  // A new run measures its own reference -- see runDriveTrial.
  drive_ref_set = false;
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

}  // namespace tuner
