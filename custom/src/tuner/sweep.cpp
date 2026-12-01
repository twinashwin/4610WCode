/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/sweep.cpp                                                           */
/*                                                                            */
/*  Coarse manual grids over the two followers' gains. Read the expectations   */
/*  warning at the top of tuner/sweep.h before spending field time on either,  */
/*  and prefer tuner::autotune() when there is time for it.                   */
/*                                                                            */
/*  TWO STAGES, SEVEN TRIALS -- not a full grid, and the reason is drift.      */
/*  Odometry error accumulates across trials, so by the end of a twelve-trial  */
/*  grid the robot is being scored against a pose that no longer matches the   */
/*  field: the sweep would be measuring its own drift and calling it a gain.   */
/*  Both controllers are also far less sensitive to their second parameter     */
/*  than their first, so searching them separately loses very little and costs */
/*  half the runs.                                                            */
/*                                                                            */
/*  The scoring path, the trial rules and the drive-back-and-re-anchor         */
/*  protocol all live in tuner/autotune.cpp and are shared with the automated  */
/*  tuner, so a number printed here is comparable with a number printed there. */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "path/trajectory.h"
#include "path/ramsete.h"
#include "path/ltv.h"
#include "path/follower.h"
#include "tuner/sweep.h"
#include "tuner/autotune.h"
#include <cmath>
#include <cstdio>

namespace tuner {

// Runs one trial with whatever gains are currently installed and packages the
// shared harness's result as a SweepResult labelled with the pair being
// searched. Rejection rules live in runFollowTrial(); this only reports them.
static SweepResult runTrial(double p1, double p2, const char* n1, const char* n2) {
  SweepResult r;
  r.p1 = p1;
  r.p2 = p2;
  r.rms_cross_track = 1e9;
  r.max_cross_track = 0;
  r.final_pos_err = 0;
  r.elapsed_s = 0;
  r.valid = false;

  TrialResult t = runFollowTrial();
  r.rms_cross_track = t.rms_cross;
  r.max_cross_track = t.max_cross;
  r.final_pos_err = t.final_pos_err;
  r.elapsed_s = t.elapsed_s;
  r.valid = t.valid;

  if (!t.valid) {
    printf("# trial %s=%.5f %s=%.2f: REJECTED (%s), %.2f s vs %.2f s profiled\n",
           n1, p1, n2, p2, t.reason, t.elapsed_s, t.profiled_s);
    return r;
  }
  printf("# trial %s=%.5f %s=%.2f: rms=%.2f in  max=%.2f in  final=%.2f in  t=%.2f s\n",
         n1, p1, n2, p2, r.rms_cross_track, r.max_cross_track,
         r.final_pos_err, r.elapsed_s);
  return r;
}

// ============================================================================
// sweepRamsete
// ============================================================================

void sweepRamsete() {
  // The per-tick CSV perturbs the very loop being scored, and motionEnd's
  // 150 ms settle adds up over seven trials. Off for the duration.
  bool saved_log = motion_log;
  Follower saved_follower = path_follower;
  double saved_b = ramsete_b, saved_zeta = ramsete_zeta;
  motion_log = false;

  // Sweeping Ramsete's gains while LTV is doing the driving would score the
  // same number seven times. A routine-level override outranks path_follower
  // (path/follower.h), so stand one down for the duration before forcing it --
  // the scope object puts it back on every exit path, abort included.
  path::FollowerScope follower(Follower::Default);
  path_follower = Follower::Ramsete;

  printf("\n# ============ RAMSETE SWEEP ============\n");
  printf("# Run tuner::characterize() FIRST -- this cannot fix a bad feedforward.\n");
  controller_1.rumble("---");
  placeRobot(8);

  // Stage 1: b, at the canonical zeta. The grid is inches-native -- these are
  // roughly 0.9, 2.0, 4.0 and 8.0 m^-2, the range published values live in.
  // See the units warning by ramsete_b in config/tuning.cpp.
  const double B_GRID[] = { 0.0006, 0.0013, 0.0026, 0.0052 };
  const int B_N = 4;

  printf("# --- stage 1: b, zeta fixed at 0.70 ---\n");
  SweepResult best;
  best.valid = false;
  best.rms_cross_track = 1e9;
  best.p1 = saved_b;
  best.p2 = 0.70;
  bool stop = false;

  for (int i = 0; i < B_N && !stop; i++) {
    if (controller_1.ButtonB.pressing()) { printf("# aborted by button B\n"); stop = true; break; }
    ramsete_b = B_GRID[i];
    ramsete_zeta = 0.70;
    SweepResult r = runTrial(B_GRID[i], 0.70, "b", "zeta");
    if (r.valid && r.rms_cross_track < best.rms_cross_track) best = r;
    if (i + 1 < B_N) returnToStart();
  }

  if (!stop && !best.valid) {
    printf("# stage 1 produced no valid trial -- check the feedforward first.\n");
    stop = true;
  }

  // Stage 2: zeta, at the best b. 0.70 was already measured in stage 1, so only
  // the two new values are run.
  if (!stop) {
    const double Z_GRID[] = { 0.50, 0.90 };
    printf("# --- stage 2: zeta, b fixed at %.5f ---\n", best.p1);
    for (int i = 0; i < 2 && !stop; i++) {
      returnToStart();
      // The robot has been driven back and forth several times by now; give the
      // human a chance to square it up before the pose error becomes the score.
      if (i == 0) placeRobot(8);
      if (controller_1.ButtonB.pressing()) { printf("# aborted by button B\n"); stop = true; break; }
      ramsete_b = best.p1;
      ramsete_zeta = Z_GRID[i];
      SweepResult r = runTrial(best.p1, Z_GRID[i], "b", "zeta");
      if (r.valid && r.rms_cross_track < best.rms_cross_track) best = r;
    }
  }

  stopChassis(vex::hold);
  prev_left_output = 0;
  prev_right_output = 0;
  ramsete_b = saved_b;
  ramsete_zeta = saved_zeta;
  path_follower = saved_follower;

  printf("\n# ============ SWEEP RESULT ============\n");
  if (best.valid) {
    printf("# best: b=%.5f  zeta=%.2f  rms_cross=%.2f in  max=%.2f in\n",
           best.p1, best.p2, best.rms_cross_track, best.max_cross_track);
    printf("#\n# PASTE INTO config/tuning.cpp:\n");
    printf("double ramsete_b = %.5f;\n", best.p1);
    printf("double ramsete_zeta = %.2f;\n", best.p2);
    printf("#\n# Before you paste: look at the per-trial lines above. If the best\n");
    printf("# and worst scores are within about 10%% of each other, this sweep\n");
    printf("# measured odometry noise rather than gains -- keep the defaults and\n");
    printf("# put the time into the feedforward instead. tuner::autotune() makes\n");
    printf("# that judgement for you by measuring the noise floor directly.\n");
  } else {
    printf("# no valid trial. Keeping b=%.5f zeta=%.2f.\n", saved_b, saved_zeta);
  }
  printf("# ======================================\n\n");

  motion_log = saved_log;
}

// ============================================================================
// sweepLTV
// ============================================================================
//
// The same shape, over the two LTV tolerances that move the score: q_y, which
// acts directly on the cross-track error being measured, and q_theta, which
// sets how hard the heading is held on the way there. q_x and r_v are left
// alone -- they govern along-track timing, which this score barely sees. The
// full search including those is tuner::autotune().

void sweepLTV() {
  bool saved_log = motion_log;
  Follower saved_follower = path_follower;
  double saved_qy = ltv_q_y, saved_qth = ltv_q_theta;
  motion_log = false;

  // Same reason as sweepRamsete(): the forced controller only takes effect if
  // no routine-level override is sitting above it. See path/follower.h.
  path::FollowerScope follower(Follower::Default);
  path_follower = Follower::LTV;

  printf("\n# ============== LTV SWEEP ==============\n");
  printf("# Run tuner::characterize() FIRST -- this cannot fix a bad feedforward.\n");

  if (!path::ltvBuildTable()) {
    printf("# REFUSING TO RUN: the LTV gain table will not build (%s).\n",
           path::ltvError());
    printf("# =======================================\n\n");
    motion_log = saved_log;
    path_follower = saved_follower;
    return;
  }
  controller_1.rumble("---");
  placeRobot(8);

  // Geometric grid around the 5 in default, because these are tolerances and
  // their meaning is a ratio. 1.25 in is tight enough to ring on this
  // drivetrain and 20 in is loose enough to visibly cut corners, so the useful
  // answer is bracketed rather than sitting at an end of the grid.
  const double QY_GRID[] = { 1.25, 2.5, 5.0, 10.0, 20.0 };
  const int QY_N = 5;

  printf("# --- stage 1: q_y, q_theta fixed at %.2f rad ---\n", ltv_q_theta);
  SweepResult best;
  best.valid = false;
  best.rms_cross_track = 1e9;
  best.p1 = saved_qy;
  best.p2 = saved_qth;
  bool stop = false;

  for (int i = 0; i < QY_N && !stop; i++) {
    if (controller_1.ButtonB.pressing()) { printf("# aborted by button B\n"); stop = true; break; }
    ltv_q_y = QY_GRID[i];
    ltv_q_theta = saved_qth;
    if (!path::ltvBuildTable()) {
      printf("# q_y=%.2f: gain table would not solve (%s), skipped\n",
             QY_GRID[i], path::ltvError());
      continue;
    }
    SweepResult r = runTrial(QY_GRID[i], saved_qth, "q_y", "q_theta");
    if (r.valid && r.rms_cross_track < best.rms_cross_track) best = r;
    if (i + 1 < QY_N) returnToStart();
  }

  if (!stop && !best.valid) {
    printf("# stage 1 produced no valid trial -- check the feedforward first.\n");
    stop = true;
  }

  if (!stop) {
    const double QTH_GRID[] = { 0.5, 8.0 };
    printf("# --- stage 2: q_theta, q_y fixed at %.2f in ---\n", best.p1);
    for (int i = 0; i < 2 && !stop; i++) {
      returnToStart();
      if (i == 0) placeRobot(8);
      if (controller_1.ButtonB.pressing()) { printf("# aborted by button B\n"); stop = true; break; }
      ltv_q_y = best.p1;
      ltv_q_theta = QTH_GRID[i];
      if (!path::ltvBuildTable()) {
        printf("# q_theta=%.2f: gain table would not solve (%s), skipped\n",
               QTH_GRID[i], path::ltvError());
        continue;
      }
      SweepResult r = runTrial(best.p1, QTH_GRID[i], "q_y", "q_theta");
      if (r.valid && r.rms_cross_track < best.rms_cross_track) best = r;
    }
  }

  stopChassis(vex::hold);
  prev_left_output = 0;
  prev_right_output = 0;
  ltv_q_y = saved_qy;
  ltv_q_theta = saved_qth;
  path_follower = saved_follower;
  path::ltvBuildTable();

  printf("\n# ============ SWEEP RESULT ============\n");
  if (best.valid) {
    printf("# best: q_y=%.2f in  q_theta=%.2f rad  rms_cross=%.2f in  max=%.2f in\n",
           best.p1, best.p2, best.rms_cross_track, best.max_cross_track);
    printf("#\n# PASTE INTO config/tuning.cpp:\n");
    printf("double ltv_q_y = %.4f;\n", best.p1);
    printf("double ltv_q_theta = %.4f;\n", best.p2);
    printf("#\n# Before you paste: if the best and worst scores here are within\n");
    printf("# about 10%% of each other, this sweep measured odometry noise rather\n");
    printf("# than gains. tuner::autotune() measures that noise floor explicitly\n");
    printf("# and will tell you outright instead of leaving it to your judgement.\n");
  } else {
    printf("# no valid trial. Keeping q_y=%.2f q_theta=%.2f.\n", saved_qy, saved_qth);
  }
  printf("# ======================================\n\n");

  motion_log = saved_log;
}

}  // namespace tuner
