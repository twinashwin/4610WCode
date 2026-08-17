/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/mcl.cpp                                                            */
/*                                                                            */
/*  Monte Carlo Localization over (x, y). A cloud of candidate positions      */
/*  rides along with odometry; every update each wall distance sensor's       */
/*  reading is scored against what each candidate predicts (a ray-cast to     */
/*  the shared four-wall field model), good candidates multiply, bad ones     */
/*  die, and the live pose is nudged toward the survivors' weighted mean      */
/*  through its own pose-fix channel in the odometry loop.                    */
/*                                                                            */
/*  Heading is deliberately NOT estimated. The IMU owns it, every particle    */
/*  shares it -- which is also why all the trig here happens once per update  */
/*  and the per-particle work is a few multiplies.                            */
/*                                                                            */
/*  The one piece of real bookkeeping is the CORRECTION LEDGER in             */
/*  updateOnce(): the filter's own corrections come back to it inside the     */
/*  odometry delta, and must not be mistaken for robot motion or the          */
/*  estimate would chase itself. See the comment there.                       */
/*                                                                            */
/*  All knobs: the "Monte Carlo Localization" section of config/tuning.cpp.   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "motion/mcl.h"
#include "telemetry.h"
#include <cmath>
#include <stdint.h>
#include <stdio.h>

namespace mcl {

// ============================================================================
// State
// ============================================================================

// The cloud. Fixed static storage, no heap: px/py are positions, pw weights,
// px2/py2 the resampling scratch.
static double px[MCL_MAX_PARTICLES], py[MCL_MAX_PARTICLES];
static double pw[MCL_MAX_PARTICLES];
static double px2[MCL_MAX_PARTICLES], py2[MCL_MAX_PARTICLES];

static volatile bool enabled = false;  // flipped from other threads
static bool seeded = false;

// Odometry pose at the last update, for the motion delta.
static double last_x = 0, last_y = 0;

// The correction ledger: what we posted to mcl_fix_* that has not yet been
// confirmed consumed. Subtracted from the odometry delta exactly once, the
// update after the odom loop clears the pending flag.
static double posted_dx = 0, posted_dy = 0;

// Telemetry mirror, written at the end of each update.
static double est_x = 0, est_y = 0, n_eff = 0;
static int beams_used = 0;

static double last_diverge_mark_ms = -1e9;

// Consecutive updates in which no particle explained the accepted beams --
// the whole cloud stuck at the outlier floor. See mcl_bad_updates_reseed.
static int bad_updates = 0;

// ============================================================================
// RNG -- the project's first. Deterministic on purpose: a FIXED seed means two
// identical runs localize identically, which is how this codebase debugs.
// ============================================================================

static uint32_t rng_state = 0x4610C0DE;

static uint32_t xorshift32() {
  uint32_t x = rng_state;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  return rng_state = x;
}

// Uniform in [0, 1).
static double frand() { return xorshift32() * (1.0 / 4294967296.0); }

// Standard normal via Irwin-Hall: the sum of 12 uniforms minus 6. No log, no
// sqrt, no trig, and the tails clip at +/-6 sigma -- which for a particle
// filter is a feature, not a bug.
static double grand() {
  double s = 0;
  for (int i = 0; i < 12; i++) s += frand();
  return s - 6.0;
}

// ============================================================================
// Seeding
// ============================================================================

static int particleCount() {
  int n = mcl_particles;
  if (n < 1) n = 1;
  if (n > MCL_MAX_PARTICLES) n = MCL_MAX_PARTICLES;
  return n;
}

void initialize(double x, double y, double spread_in) {
  int n = particleCount();
  for (int i = 0; i < n; i++) {
    px[i] = x + spread_in * grand();
    py[i] = y + spread_in * grand();
    pw[i] = 1.0 / n;
  }
  // Start the ledger clean: forget any posted-but-unconsumed correction and
  // measure future motion from the pose as it is right now.
  if (motion::mcl_fix_pending) {
    motion::mcl_fix_pending = false;
    motion::mcl_fix_dx = 0;
    motion::mcl_fix_dy = 0;
  }
  posted_dx = 0;
  posted_dy = 0;
  last_x = x_pos;
  last_y = y_pos;
  est_x = x;
  est_y = y;
  n_eff = n;
  beams_used = 0;
  bad_updates = 0;
  seeded = true;
}

// ============================================================================
// One filter update
// ============================================================================

static void updateOnce(double dt_s) {
  int n = particleCount();

  // ---- Motion update, with the correction ledger --------------------------
  // The odometry delta since last update contains (a) real robot motion,
  // (b) wall-reset corrections, and (c) OUR OWN corrections. The cloud must
  // follow (a) and (b) -- a wall reset the cloud disagrees with is information
  // -- but absorbing (c) would double-apply it and the estimate would slowly
  // chase itself. The mcl_fix_pending flag is the receipt: once the odom loop
  // clears it, our correction is inside x_pos and gets subtracted here,
  // exactly once.
  bool ledger_clear = !motion::mcl_fix_pending;
  double consumed_dx = 0, consumed_dy = 0;
  if (ledger_clear) {
    consumed_dx = posted_dx;
    consumed_dy = posted_dy;
    posted_dx = 0;
    posted_dy = 0;
  }
  double cur_x = x_pos, cur_y = y_pos;

  double motion_dx = cur_x - last_x - consumed_dx;
  double motion_dy = cur_y - last_y - consumed_dy;
  last_x = cur_x;
  last_y = cur_y;

  // A jump no robot can drive is a setPos(): re-seed around it, don't chase it.
  double dist = sqrt(motion_dx * motion_dx + motion_dy * motion_dy);
  if (dist > mcl_reseed_jump_in) {
    initialize(cur_x, cur_y, mcl_seed_spread_in);
    return;
  }

  double rot = fabs(robot_omega_deg_s) * dt_s;
  double noise = mcl_noise_floor_in + mcl_noise_per_in * dist + mcl_noise_per_deg * rot;
  for (int i = 0; i < n; i++) {
    px[i] += motion_dx + noise * grand();
    py[i] += motion_dy + noise * grand();
  }

  // ---- Per-update shared work: one heading, all the trig ------------------
  double h = getInertialHeading();
  double th = degToRad(h);
  double cos_th = cos(th), sin_th = sin(th);

  // Per accepted sensor: where it sits (field-frame offset from robot
  // center), where it looks, the measured perpendicular wall distance, and
  // the precomputed exponent scale.
  double s_off_x[motion::WS_COUNT], s_off_y[motion::WS_COUNT];
  double s_dir_x[motion::WS_COUNT], s_dir_y[motion::WS_COUNT];
  double s_meas_perp[motion::WS_COUNT], s_inv_2sig2[motion::WS_COUNT];
  int n_valid = 0;

  for (int s = 0; s < motion::WS_COUNT; s++) {
    motion::WallSensorConfig c = motion::wallSensorConfig(s);

    // Rotate the mounting offset into the field frame (wall-reset.cpp math).
    double off_x = c.off_x * cos_th + c.off_y * sin_th;
    double off_y = -c.off_x * sin_th + c.off_y * cos_th;
    double beam = degToRad(h + c.angle_offset_deg);
    double dir_x = sin(beam), dir_y = cos(beam);

    // The reading. Same call the wall resets use -- inches, never mm.
    if (!c.dev->isObjectDetected()) continue;
    double r = c.dev->objectDistance(vex::inches);
    if (r <= 0 || r > mcl_max_range_in) continue;

    // Reference ray-cast from the current fused pose: which wall SHOULD this
    // beam see, at what angle, landing where. Gates identical in spirit to
    // the wall resets'.
    motion::WallHit ref = motion::castRayToWall(cur_x + off_x, cur_y + off_y,
                                                dir_x, dir_y, field_half_size);
    if (ref.wall < 0) continue;
    double approach = ref.approach > 1.0 ? 1.0 : ref.approach;
    double incidence_deg = radToDeg(acos(approach));
    if (incidence_deg > mcl_max_incidence_deg) continue;
    if (fabs(ref.along) > field_half_size - mcl_corner_margin_in) continue;

    // Cone model (see wall_reset_cone_half_angle_deg): inside the cone the
    // reading already IS the perpendicular distance; past it, unstretch.
    double effective_deg = incidence_deg - wall_reset_cone_half_angle_deg;
    if (effective_deg < 0) effective_deg = 0;
    double meas_perp = r * cos(degToRad(effective_deg));

    // The asymmetric obstruction gate. An obstruction can only ever SHORTEN
    // a reading -- a beam much shorter than the pose predicts found a stack,
    // a goal or a robot, not the wall. Much longer than predicted is
    // physically odd (noise, a missed wall). Either way: not evidence.
    double expected_perp = ref.t * ref.approach;
    double d = meas_perp - expected_perp;
    if (d < -mcl_gate_short_in || d > mcl_gate_long_in) continue;

    double sigma = mcl_sigma_in + mcl_sigma_slope * meas_perp;
    s_off_x[n_valid] = off_x;
    s_off_y[n_valid] = off_y;
    s_dir_x[n_valid] = dir_x;
    s_dir_y[n_valid] = dir_y;
    s_meas_perp[n_valid] = meas_perp;
    s_inv_2sig2[n_valid] = 1.0 / (2.0 * sigma * sigma);
    n_valid++;
  }
  beams_used = n_valid;

  // No usable beam -- surrounded by stacks, or mid-field. The cloud coasts on
  // odometry, which is the safe answer; the estimate just tracks the pose.
  if (n_valid == 0) {
    est_x = cur_x;
    est_y = cur_y;
    return;
  }

  // ---- Weighting ----------------------------------------------------------
  // Gaussian on the measurement error, mixed with a uniform floor so one
  // corrupted beam costs every particle a constant-ish factor instead of
  // annihilating the truthful ones.
  double mean_w = 0;
  for (int i = 0; i < n; i++) {
    double w = 1.0;
    for (int k = 0; k < n_valid; k++) {
      motion::WallHit hit =
          motion::castRayToWall(px[i] + s_off_x[k], py[i] + s_off_y[k],
                                s_dir_x[k], s_dir_y[k], field_half_size);
      if (hit.wall < 0) {
        w *= mcl_outlier_floor;
        continue;
      }
      double e = s_meas_perp[k] - hit.t * hit.approach;
      w *= (1.0 - mcl_outlier_floor) * exp(-e * e * s_inv_2sig2[k]) + mcl_outlier_floor;
    }
    pw[i] *= w;
    mean_w += w;
  }
  mean_w /= n;

  // The lost-cloud detector (see mcl_bad_updates_reseed in tuning.cpp). If the
  // truth is outside the cloud, every particle scores the floor on every beam,
  // the weights go uniformly terrible, and NOTHING above can fix it -- uniform
  // weights never resample. Detect "everyone at the floor" persisting and
  // re-seed wide; the next few updates collapse the cloud onto the truth.
  double floor_all = 1.0;
  for (int k = 0; k < n_valid; k++) floor_all *= mcl_outlier_floor;
  if (mean_w < 2.0 * floor_all) {
    bad_updates++;
    if (bad_updates >= mcl_bad_updates_reseed) {
      telemetry::motionMark("MCL lost the cloud, re-seeding wide");
      initialize(cur_x, cur_y, mcl_inject_spread_in);
      return;
    }
  } else {
    bad_updates = 0;
  }

  double sum = 0;
  for (int i = 0; i < n; i++) sum += pw[i];
  if (sum < 1e-300) {
    // Total weight collapse: every particle disagrees with every beam. Start
    // over around the pose, wide.
    initialize(cur_x, cur_y, mcl_inject_spread_in);
    return;
  }
  double inv_sum = 1.0 / sum;
  for (int i = 0; i < n; i++) pw[i] *= inv_sum;

  // ---- Estimate -----------------------------------------------------------
  double ex = 0, ey = 0, sq = 0;
  for (int i = 0; i < n; i++) {
    ex += pw[i] * px[i];
    ey += pw[i] * py[i];
    sq += pw[i] * pw[i];
  }
  est_x = ex;
  est_y = ey;
  n_eff = 1.0 / sq;

  // ---- Low-variance (systematic) resample ---------------------------------
  if (n_eff < mcl_resample_neff_frac * n) {
    double step = 1.0 / n;
    double u = frand() * step;
    double c = pw[0];
    int j = 0;
    for (int i = 0; i < n; i++) {
      while (u > c && j < n - 1) c += pw[++j];
      px2[i] = px[j];
      py2[i] = py[j];
      u += step;
    }
    for (int i = 0; i < n; i++) {
      px[i] = px2[i];
      py[i] = py2[i];
      pw[i] = step;
    }
    // Re-scatter a few particles wide around the estimate -- the escape hatch
    // if the cloud has collapsed on the wrong answer.
    int inject = (int)(mcl_inject_frac * n + 0.5);
    for (int i = 0; i < inject; i++) {
      px[i] = est_x + mcl_inject_spread_in * grand();
      py[i] = est_y + mcl_inject_spread_in * grand();
    }
  }

  // ---- Correction ---------------------------------------------------------
  // A fraction of the disagreement, capped, through our own pose-fix channel.
  // Only when the ledger is clear: posting on top of an unaccounted correction
  // would let the old one leak into the next motion delta as phantom motion.
  double err_x = est_x - cur_x;
  double err_y = est_y - cur_y;
  double err = sqrt(err_x * err_x + err_y * err_y);
  if (err > 12.0) {
    double now = Brain.timer(vex::msec);
    if (now - last_diverge_mark_ms > 1000) {
      last_diverge_mark_ms = now;
      char buf[96];
      snprintf(buf, sizeof(buf), "MCL diverged: est (%.1f, %.1f) vs pose (%.1f, %.1f)",
               est_x, est_y, cur_x, cur_y);
      telemetry::motionMark(buf);
    }
  }
  if (ledger_clear && !motion::mcl_fix_pending && mcl_gain > 0) {
    double cx = mcl_gain * err_x;
    double cy = mcl_gain * err_y;
    if (cx > mcl_max_step_in) cx = mcl_max_step_in;
    if (cx < -mcl_max_step_in) cx = -mcl_max_step_in;
    if (cy > mcl_max_step_in) cy = mcl_max_step_in;
    if (cy < -mcl_max_step_in) cy = -mcl_max_step_in;
    if (fabs(cx) > 0.01 || fabs(cy) > 0.01) {
      motion::mcl_fix_dx = cx;
      motion::mcl_fix_dy = cy;
      motion::mcl_fix_pending = true;
      posted_dx = cx;
      posted_dy = cy;
    }
  }
}

// ============================================================================
// The task
// ============================================================================

static void mclTask() {
  double last_ms = Brain.timer(vex::msec);
  while (true) {
    if (!enabled) {
      wait(mcl_update_msec, vex::msec);
      last_ms = Brain.timer(vex::msec);
      continue;
    }
    double t0 = Brain.timer(vex::msec);
    double dt_s = (t0 - last_ms) / 1000.0;
    if (dt_s < 0.001) dt_s = 0.001;
    last_ms = t0;

    updateOnce(dt_s);

    double spent = Brain.timer(vex::msec) - t0;
    if (mcl_log) {
      printf("MCL,%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%d,%.1f\n", t0, x_pos, y_pos,
             est_x, est_y, n_eff, beams_used, spent);
    }
    double remain = mcl_update_msec - spent;
    wait(remain > 5 ? remain : 5, vex::msec);
  }
}

// ============================================================================
// Public API
// ============================================================================

void start() {
  static thread t = thread(mclTask);
  (void)t;
}

void setEnabled(bool on) {
  if (on) {
    start();
    if (!seeded) initialize(x_pos, y_pos, mcl_seed_spread_in);
  }
  enabled = on;
  telemetry::motionMark(on ? "MCL enabled" : "MCL disabled");
}

bool isEnabled() { return enabled; }

double estX() { return est_x; }
double estY() { return est_y; }
double neff() { return n_eff; }
int beamsUsed() { return beams_used; }

}  // namespace mcl
