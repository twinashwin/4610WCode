/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/autotune.cpp                                                        */
/*                                                                            */
/*  The automated LTV tune, plus the shared trial harness that sweep.cpp also  */
/*  uses. Read tuner/autotune.h first, and docs/ltv-tuning.md before running   */
/*  it on a field.                                                            */
/*                                                                            */
/*  HOW THE SEARCH WORKS -- coordinate descent, not a grid.                    */
/*                                                                            */
/*  A full grid over five tolerances is thousands of trials and the robot's    */
/*  odometry drifts long before it finishes; by trial fifty a grid is scoring  */
/*  its own accumulated error. So instead each knob is probed on its own,      */
/*  around the current best, and the search moves on -- two passes, four       */
/*  knobs, two probes each. Nineteen trials with the baselines, about four     */
/*  minutes, which is short enough that the pose at the end still means        */
/*  something. The drift check at step 5 is what makes that claim testable     */
/*  rather than hopeful.                                                      */
/*                                                                            */
/*  Knob order is deliberate: q_y first because cross-track error is what is   */
/*  being scored and q_y is the term that acts on it directly, then q_theta    */
/*  and r_w which shape how the heading gets there, and q_x last because it    */
/*  governs along-track timing, which the score barely sees.                   */
/*                                                                            */
/*  The probes are MULTIPLICATIVE (x0.5 / x2, then x0.7 / x1.4). These are     */
/*  tolerances -- their meaning is a ratio, not an offset -- so halving one is */
/*  the same size of step whether it started at 2 inches or at 20.            */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "path/trajectory.h"
#include "path/ramsete.h"
#include "path/ltv.h"
#include "path/follower.h"
#include "tuner/autotune.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace tuner {

// ============================================================================
// The scoring path
// ============================================================================
//
// An S-curve, so both signs of curvature are exercised in one run -- a
// controller with a sign error somewhere shows up here and cannot in a
// single-direction arc. 72 in of travel, +/-24 in lateral, comfortably inside
// the +/-70.25 in half-field.

static const path::Waypoint S_CURVE[] = {
  { 0,  -60, 0, 0 },
  { 24, -24, 0, 0 },
  { 0,   12, 0, 0 },
};
static const int S_CURVE_N = 3;

const double trial_start_x = 0;
const double trial_start_y = -60;
const double trial_start_h = 0;

// ============================================================================
// The field protocol
// ============================================================================

void returnToStart() {
  stopChassis(vex::hold);
  prev_left_output = 0;
  prev_right_output = 0;
  wait(500, msec);

  turnToAngle(180, 1500);
  moveToPoint(trial_start_x, trial_start_y, 1, 4000);
  turnToAngle(trial_start_h, 1500);

  // Re-anchor off the walls. This is the whole reason the return leg ends
  // square to one: without it, every trial is scored against a pose that has
  // drifted a little further than the last one, and the search ends up chasing
  // odometry error instead of gains.
  resetPositionBack();
  resetPositionRight();
  // Re-seed the heading through the odom-set protocol so the trackers pick up
  // the corrected pose rather than continuing from their own accumulated one.
  setPos(x_pos, y_pos, trial_start_h);
  wait(300, msec);
}

void placeRobot(double seconds) {
  printf("# PLACE THE ROBOT AT (%.0f, %.0f) FACING +Y (heading 0)"
         " -- resuming in %.0f s\n", trial_start_x, trial_start_y, seconds);
  controller_1.rumble("-.-");
  wait(seconds * 1000.0, msec);
  setPos(trial_start_x, trial_start_y, trial_start_h);
}

TrialResult runFollowTrial() {
  TrialResult r;
  r.rms_cross = 1e9;
  r.max_cross = 0;
  r.final_pos_err = 0;
  r.elapsed_s = 0;
  r.profiled_s = 0;
  r.reason = "not run";
  r.valid = false;

  path::Limits lim = path::defaultLimits();
  lim.v_start = 0;   // every trial starts from rest, whatever the robot last did
  path::Trajectory& tr = path::build(S_CURVE, S_CURVE_N, lim, 1);
  if (!tr.ok) {
    r.reason = tr.err ? tr.err : "build failed";
    return r;
  }
  r.profiled_s = tr.total_t;

  path::follow(tr, tr.total_t * 1000.0 + 2500, true, 12, 0);

  const path::FollowStats& st = path::lastFollow();
  r.rms_cross = st.rms_cross;
  r.max_cross = st.max_cross;
  r.final_pos_err = st.final_pos_err;
  r.elapsed_s = st.elapsed_s;
  r.reason = st.reason;

  // A trial that stalled or timed out never finished the path, and one that ran
  // far over its profiled time did not track it -- it crawled along it, and its
  // cross-track error is flatteringly low precisely because it was going
  // slowly. Neither is allowed to compete.
  if (strcmp(st.reason, "stalled") == 0 || strcmp(st.reason, "timeout") == 0) return r;
  if (st.elapsed_s > 1.4 * tr.total_t) {
    r.reason = "too slow (>1.4x profiled)";
    return r;
  }
  r.valid = true;
  return r;
}

// ============================================================================
// The knobs
// ============================================================================
//
// Bounds are sanity rails, not opinions: they stop a runaway multiply from
// walking a tolerance somewhere the gain solve produces something absurd. A
// search that keeps hitting one of them is telling you the good value is
// outside the range, which is worth knowing and is printed when it happens.

struct Knob {
  const char* name;
  double* value;
  double lo, hi;
};

static Knob KNOBS[] = {
  { "ltv_q_y",     &ltv_q_y,     0.50, 40.0 },  // in
  { "ltv_q_theta", &ltv_q_theta, 0.10, 20.0 },  // rad
  { "ltv_r_w",     &ltv_r_w,     0.25, 20.0 },  // rad/s
  { "ltv_q_x",     &ltv_q_x,     0.50, 40.0 },  // in
};
static const int KNOB_N = 4;

// ============================================================================
// Save / restore
// ============================================================================
//
// The tuner NEVER leaves the robot configured with what it last tried, on any
// exit path -- normal finish, preflight refusal, drift stop or Button B. What
// it produces is a paste-ready block; installing it is a human's decision.

struct Saved {
  double qx, qy, qth, rv, rw;
  Follower follower;
  bool log;
};

static Saved saveConfig() {
  Saved s;
  s.qx = ltv_q_x;
  s.qy = ltv_q_y;
  s.qth = ltv_q_theta;
  s.rv = ltv_r_v;
  s.rw = ltv_r_w;
  s.follower = path_follower;
  s.log = motion_log;
  return s;
}

static void restoreConfig(const Saved& s) {
  ltv_q_x = s.qx;
  ltv_q_y = s.qy;
  ltv_q_theta = s.qth;
  ltv_r_v = s.rv;
  ltv_r_w = s.rw;
  path_follower = s.follower;
  motion_log = s.log;
  path::ltvBuildTable();   // put the table back in sync with the restored values
  stopChassis(vex::hold);
  prev_left_output = 0;
  prev_right_output = 0;
}

// ============================================================================
// Preflight
// ============================================================================
//
// Four minutes of unattended full-speed driving deserves a few seconds of
// checking first. Every one of these has produced a wasted run at some point.

static bool preflight() {
  bool ok = true;

  // A follower cannot fix a feedforward that was never measured. If kV is zero
  // the robot is being driven almost entirely by pose feedback, and what this
  // search would find is the least-bad way to paper over that.
  if (fabs(drive_kV) < 1e-6 || fabs(drive_kS) < 1e-9) {
    printf("# REFUSING TO RUN: drive_kV/drive_kS look unset (kS=%.4f kV=%.4f).\n",
           drive_kS, drive_kV);
    printf("#   Run tuner::characterize() first -- Routine::TuneSysId.\n");
    ok = false;
  }

  // A tune that browns out halfway produces tolerances fitted to a flat
  // battery, which are then wrong for every match played on a full one.
  double batt = Brain.Battery.voltage(volt);
  if (batt < 12.0) {
    printf("# REFUSING TO RUN: battery at %.2f V. This takes four minutes of\n", batt);
    printf("#   full-speed driving and wants a fresh pack (>= 12.0 V).\n");
    ok = false;
  }

  if (!path::ltvBuildTable()) {
    printf("# REFUSING TO RUN: the LTV gain table will not build (%s).\n",
           path::ltvError());
    printf("#   One of the ltv_* values in config/tuning.cpp is bad.\n");
    ok = false;
  }

  return ok;
}

// ============================================================================
// autotune
// ============================================================================

void autotune() {
  Saved saved = saveConfig();

  // The per-tick CSV perturbs the very loop being scored, and over twenty-odd
  // trials its cost is not small.
  motion_log = false;

  // Stand down any routine-level follower override for the duration, so that
  // forcing path_follower below actually decides what drives. A routine
  // override outranks path_follower (path/follower.h), so without this a stale
  // one would quietly run Ramsete through an LTV tune -- which does not fail,
  // it just returns nineteen identical scores and a recommendation built on
  // them. Restored on every exit path, including the abort button.
  path::FollowerScope follower(Follower::Default);

  // Tune LTV whatever the robot is currently set to follow with, and put the
  // setting back at the end. Tuning LTV tolerances while Ramsete is driving
  // would score the same number nineteen times.
  if (path_follower != Follower::LTV) {
    printf("# note: path_follower is Ramsete; forcing LTV for the tune only.\n");
    path_follower = Follower::LTV;
  }

  printf("\n# ================ LTV AUTOTUNE ================\n");
  printf("# Clear the field: this drives an S-curve from (0, -60) to (0, 12),\n");
  printf("# reaching about 24 in either side of the centre line, and drives\n");
  printf("# itself back between trials. About 4 minutes, unattended.\n");
  printf("# Press and hold Button B at any time to abort.\n");

  if (!preflight()) {
    printf("# ==============================================\n\n");
    restoreConfig(saved);
    return;
  }

  printf("# starting values: q_x=%.3f q_y=%.3f q_theta=%.3f r_v=%.3f r_w=%.3f\n",
         ltv_q_x, ltv_q_y, ltv_q_theta, ltv_r_v, ltv_r_w);
  printf("# gain table solved in %.1f ms.\n", path::ltvBuildMsec());
  controller_1.rumble("---");
  placeRobot(8);

  int trials = 0;
  bool stop = false;
  const char* stop_why = "finished";

  // ---- Step 1: the noise floor ------------------------------------------
  //
  // Three runs of the SAME configuration. How far apart they land is how much
  // this robot's score moves for reasons that have nothing to do with gains --
  // odometry noise, battery sag, where exactly the wheels bit. Every
  // comparison after this is measured against that number, which is the
  // difference between tuning and superstition.
  printf("\n# --- step 1/2: measuring the noise floor (3 identical runs) ---\n");
  double base[3];
  for (int i = 0; i < 3; i++) {
    if (i > 0) returnToStart();
    if (controller_1.ButtonB.pressing()) { stop = true; stop_why = "aborted by button B"; break; }
    TrialResult r = runFollowTrial();
    trials++;
    printf("#  baseline %d/3: rms=%.2f in  max=%.2f in  final=%.2f in  t=%.2f s  (%s)%s\n",
           i + 1, r.rms_cross, r.max_cross, r.final_pos_err, r.elapsed_s, r.reason,
           r.valid ? "" : "  <-- REJECTED");
    if (!r.valid) {
      printf("# ABORTING: a baseline run was rejected. The robot cannot drive its\n");
      printf("#   own scoring path cleanly, so nothing measured after this would\n");
      printf("#   mean anything. Check the feedforward and the field.\n");
      stop = true;
      stop_why = "baseline rejected";
      break;
    }
    base[i] = r.rms_cross;
  }

  if (stop) {
    printf("# ==============================================\n\n");
    restoreConfig(saved);
    return;
  }

  // Range of three, not a standard deviation -- with n = 3 the range is the
  // honest statistic and the conservative one.
  double lo = base[0], hi = base[0];
  for (int i = 1; i < 3; i++) {
    if (base[i] < lo) lo = base[i];
    if (base[i] > hi) hi = base[i];
  }
  double noise = hi - lo;

  // Median of three as the incumbent, so one unlucky run does not set a
  // baseline that nothing can beat (or one lucky run set one nothing can meet).
  double med = base[0] + base[1] + base[2] - lo - hi;

  double best_score = med;
  double start_score = med;
  printf("#  noise floor = %.3f in  (runs: %.2f / %.2f / %.2f, median %.2f)\n",
         noise, base[0], base[1], base[2], med);
  if (noise > 0.5 * med) {
    printf("#  WARNING: the noise floor is more than half the score itself. This\n");
    printf("#  robot's run-to-run repeatability is poor enough that the search\n");
    printf("#  below will probably find nothing. That is a real answer -- fix\n");
    printf("#  odometry or the feedforward, do not tune around it.\n");
  }

  // ---- Step 2: coordinate descent ----------------------------------------
  const double PASS1[] = { 0.5, 2.0 };
  const double PASS2[] = { 0.7, 1.4 };
  const int PROBE_N = 2;
  int accepted = 0;

  for (int pass = 0; pass < 2 && !stop; pass++) {
    const double* mult = (pass == 0) ? PASS1 : PASS2;
    printf("\n# --- step 2/2: coordinate descent, pass %d of 2 (x%.1f / x%.1f) ---\n",
           pass + 1, mult[0], mult[1]);

    for (int k = 0; k < KNOB_N && !stop; k++) {
      Knob& knob = KNOBS[k];

      // Both probes are measured against the value this knob STARTED the pass
      // at, not against whatever has been accepted since. Compounding them
      // instead would make the second probe of an accepted first probe land
      // back on the starting value (x0.5 then x2), spending a trial to
      // re-measure something already known.
      double pass_start = *knob.value;
      double incumbent = pass_start;

      for (int m = 0; m < PROBE_N && !stop; m++) {
        double cand = pass_start * mult[m];
        bool railed = false;
        if (cand < knob.lo) { cand = knob.lo; railed = true; }
        if (cand > knob.hi) { cand = knob.hi; railed = true; }
        if (fabs(cand - *knob.value) < 1e-9) {
          printf("#  %s x%.1f -> %.4f: already there or at a rail, skipped\n",
                 knob.name, mult[m], cand);
          continue;
        }

        *knob.value = cand;
        if (!path::ltvBuildTable()) {
          printf("#  %s = %.4f: gain table would not solve (%s), skipped\n",
                 knob.name, cand, path::ltvError());
          *knob.value = incumbent;
          path::ltvBuildTable();
          continue;
        }

        returnToStart();
        if (controller_1.ButtonB.pressing()) { stop = true; stop_why = "aborted by button B"; break; }

        TrialResult r = runFollowTrial();
        trials++;

        bool better = r.valid && (r.rms_cross < best_score - noise);
        printf("#  %-11s %.4f -> rms=%.2f in  max=%.2f  t=%.2f s  (%s)  %s%s\n",
               knob.name, cand, r.rms_cross, r.max_cross, r.elapsed_s, r.reason,
               !r.valid ? "REJECTED"
                        : (better ? "ACCEPTED" : "no better than noise"),
               railed ? "  [at rail]" : "");

        if (better) {
          incumbent = cand;
          best_score = r.rms_cross;
          accepted++;
        } else {
          *knob.value = incumbent;
          path::ltvBuildTable();
        }

        // ---- The drift check, every sixth trial --------------------------
        //
        // Re-run the current best configuration and see whether it still
        // scores what it scored before. If it does not, the pose the robot is
        // being graded against has moved and every comparison from here on is
        // against a different field than the ones before it. There is no way
        // to correct for that after the fact, so the run stops and reports
        // what it had confirmed while the basis was still good.
        if (trials % 6 == 0 && !stop) {
          returnToStart();
          if (controller_1.ButtonB.pressing()) { stop = true; stop_why = "aborted by button B"; break; }
          TrialResult d = runFollowTrial();
          trials++;
          double delta = fabs(d.rms_cross - best_score);
          printf("#  [drift check] best config re-run: rms=%.2f in vs %.2f expected"
                 " (delta %.2f, limit %.2f)\n",
                 d.rms_cross, best_score, delta, 2.0 * noise);
          if (!d.valid || delta > 2.0 * noise) {
            printf("#  STOPPING: odometry has drifted away from the pose these\n");
            printf("#  scores were measured against. Everything below the last\n");
            printf("#  clean trial would be scored against a different field.\n");
            stop = true;
            stop_why = "odometry drift";
          }
        }
      }
    }
  }

  // ---- Report -------------------------------------------------------------
  double q_x = ltv_q_x, q_y = ltv_q_y, q_th = ltv_q_theta, r_v = ltv_r_v, r_w = ltv_r_w;
  restoreConfig(saved);

  double gain = start_score - best_score;
  bool real = (gain > noise);

  printf("\n# ================ AUTOTUNE RESULT ================\n");
  printf("# %s after %d trials.\n", stop_why, trials);
  printf("# noise floor .......... %.3f in\n", noise);
  printf("# baseline score ....... %.3f in\n", start_score);
  printf("# best score ........... %.3f in\n", best_score);
  printf("# improvement .......... %.3f in (%.1f%%), %s the noise floor\n",
         gain, (start_score > 0) ? 100.0 * gain / start_score : 0.0,
         real ? "ABOVE" : "below");
  printf("# candidates accepted .. %d\n", accepted);
  printf("#\n");

  if (real) {
    printf("# PASTE INTO config/tuning.cpp:\n");
    printf("double ltv_q_x = %.4f;\n", q_x);
    printf("double ltv_q_y = %.4f;\n", q_y);
    printf("double ltv_q_theta = %.4f;\n", q_th);
    printf("double ltv_r_v = %.4f;\n", r_v);
    printf("double ltv_r_w = %.4f;\n", r_w);
    printf("#\n# Nothing was changed on the robot -- the values above are only a\n");
    printf("# recommendation until you paste them in and rebuild.\n");
  } else {
    printf("# NO CHANGE RECOMMENDED. Nothing the search tried beat the starting\n");
    printf("# configuration by more than this robot's own run-to-run spread.\n");
    printf("#\n");
    printf("# This is a legitimate and common result, not a failure. It means the\n");
    printf("# follower is no longer what limits path accuracy. The next thing\n");
    printf("# worth time is the feedforward (tuner::characterize) or odometry --\n");
    printf("# see docs/ltv-tuning.md.\n");
  }
  printf("# =================================================\n\n");

  controller_1.rumble(real ? "..-" : "---");
}

}  // namespace tuner
