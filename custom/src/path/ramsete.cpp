/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/ramsete.cpp                                                          */
/*                                                                            */
/*  The Ramsete control law, and follow() -- the loop that drives a trajectory */
/*  with it. Three layers stacked on each other, in order of how much of the   */
/*  work they do:                                                             */
/*                                                                            */
/*    1. FEEDFORWARD -- the characterized kS/kV/kA model predicts the volts    */
/*       the profiled motion needs. On a well-characterized drivetrain this is */
/*       most of the command, and everything else is a correction.            */
/*    2. PER-SIDE VELOCITY FEEDBACK -- absorbs battery sag and whatever the    */
/*       straight-line feedforward model misses.                               */
/*    3. POSE FEEDBACK -- pulling the robot back onto the path. Either Ramsete */
/*       (below) or LTV (path/ltv.cpp), picked per path, per routine or per    */
/*       project by the rule in path/follower.h. That is the ONLY difference   */
/*       between the two; layers 1 and 2 and everything after them in this     */
/*       loop are shared.                                                     */
/*                                                                            */
/*  If the robot does not follow a straight-line trajectory correctly with     */
/*  only layer 1 active, no amount of tuning at layer 3 will fix it -- in      */
/*  either controller. Tune in that order.                                    */
/*                                                                            */
/*  All angles are MATH frame -- see the conventions block in trajectory.h.    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "utils.h"
#include "telemetry.h"
#include "path/trajectory.h"
#include "path/ramsete.h"
#include "path/ltv.h"
#include "path/follower.h"
#include <cmath>
#include <cstdio>

namespace path {

// ============================================================================
// The control law
// ============================================================================
//
//   e_x   =  cos(ptheta)*dx + sin(ptheta)*dy      forward error, in
//   e_y   = -sin(ptheta)*dx + cos(ptheta)*dy      left error, in
//   e_th  =  wrapPi(rtheta - ptheta)              rad
//
//   k = 2*zeta*sqrt(rw^2 + b*rv^2)                1/s
//   v = rv*cos(e_th) + k*e_x
//   w = rw + k*e_th + b*rv*sinc(e_th)*e_y
//
// Reverse needs no special-casing: k is even in rv, and the b*rv*sinc*e_y term
// flips sign with rv, which is right -- a reversing robot steers the opposite
// way to correct the same lateral error.

Command ramsete(double px, double py, double ptheta,
                double rx, double ry, double rtheta,
                double rv, double rw,
                double b, double zeta) {
  double dx = rx - px;
  double dy = ry - py;
  double c = cos(ptheta), s = sin(ptheta);

  double e_x  =  c * dx + s * dy;
  double e_y  = -s * dx + c * dy;
  double e_th = wrapPi(rtheta - ptheta);

  double k = 2.0 * zeta * sqrt(rw * rw + b * rv * rv);

  // The singularity at e_th = 0 is removable, but the naive sin(e)/e returns NaN
  // there -- and e_th = 0 is where a robot following its path well spends
  // essentially all of its time, so the unguarded form fails in the good case.
  double sinc = (fabs(e_th) < 1e-6) ? 1.0 : sin(e_th) / e_th;

  Command cmd;
  cmd.v = rv * cos(e_th) + k * e_x;
  cmd.w = rw + k * e_th + b * rv * sinc * e_y;
  return cmd;
}

// ============================================================================
// Per-side wheel velocity
// ============================================================================
//
// Each side's group encoder average, on the same inches scale driveTo() uses
// (wheel_distance_in per motor revolution). The odometry velocity in
// odometry.cpp is the robot's, not a side's, and this inner loop corrects each
// side on its own.
//
// HISTORY: the previous drive mixed blue and geared-up green cartridges, so the
// group average was not on an inches scale and this read only the blue motors
// by name. The rebuilt drive is all blue on one gearing, so the group average
// is correct and the library accessors are used directly.

static double vl_meas = 0, vr_meas = 0;
static double prev_l_deg = 0, prev_r_deg = 0, prev_wheel_t = 0;

static void wheelVelReset() {
  vl_meas = 0;
  vr_meas = 0;
  prev_l_deg = getLeftRotationDegree();
  prev_r_deg = getRightRotationDegree();
  prev_wheel_t = Brain.timer(msec);
}

static void wheelVelUpdate() {
  double now = Brain.timer(msec);
  double dt = (now - prev_wheel_t) / 1000.0;
  if (dt <= 0.002) return;   // same jitter guard as the odometry velocity
  double l = getLeftRotationDegree();
  double r = getRightRotationDegree();
  double raw_l = ((l - prev_l_deg) / 360.0) * wheel_distance_in / dt;
  double raw_r = ((r - prev_r_deg) / 360.0) * wheel_distance_in / dt;
  vl_meas += vel_filter_alpha * (raw_l - vl_meas);
  vr_meas += vel_filter_alpha * (raw_r - vr_meas);
  prev_l_deg = l;
  prev_r_deg = r;
  prev_wheel_t = now;
}

// The sign function for the static-friction feedforward, ramped through zero
// instead of switching at it.
//
// A bare sgn() chatters whenever the commanded rate hovers around zero, and on
// a straight path cmd.w does exactly that -- so an undeadbanded kS_ang term
// would slam +/-drive_kS_ang volts of differential between the two sides every
// tick, which the robot feels as a shimmy and the log shows as a square wave.
// Below the band the term fades out linearly, which is also the honest model:
// stiction cannot be "overcome" in a direction the robot is not moving.
static double softSgn(double x, double band) {
  if (x >  band) return  1.0;
  if (x < -band) return -1.0;
  return x / band;
}

static FollowStats last_stats = {0, 0, 0, 0, 0, "never run", Follower::Default};

const FollowStats& lastFollow() { return last_stats; }

// ============================================================================
// follow
// ============================================================================

void follow(const Trajectory& tr, double time_limit_msec, bool exit,
            double max_output, double exit_radius, Follower use) {
  if (!tr.ok || tr.n < 2) {
    printf("# follow(): refusing to run, trajectory invalid (%s)\n",
           tr.err ? tr.err : "not built");
    return;
  }

  // Which controller drives this path: what this call asked for, else what the
  // routine asked for, else the project default. See path/follower.h.
  Follower chosen = resolveFollower(use);

  // Solve the LTV gain table if it is not already cached. Normally this is a
  // no-op -- runPreAutonomous() built it at power-on -- but a PathTest run
  // straight off a fresh download would otherwise reach the first tick with no
  // gains. If it cannot be built, say so and fall back to Ramsete rather than
  // driving a trajectory with no pose feedback at all.
  bool use_ltv = (chosen == Follower::LTV);
  if (use_ltv && !ltvBuildTable()) {
    printf("# follow(): LTV table unavailable (%s) -- falling back to Ramsete\n",
           ltvError());
    use_ltv = false;
    chosen = Follower::Ramsete;   // so the stats and the log say what really ran
  }

  stopChassis(vex::brakeType::coast);
  is_turning = true;

  // The same chaining rules the built-in moves use. There is no direction
  // change to reason about inside a trajectory -- a cusp is rejected at build
  // time -- so this only distinguishes "settling at the end" from "handing off".
  double max_slew_fwd = (tr.dir > 0) ? max_slew_accel_fwd : max_slew_decel_rev;
  double max_slew_rev = (tr.dir > 0) ? max_slew_decel_fwd : max_slew_accel_rev;
  bool min_speed = false;
  if (!exit) {
    max_slew_fwd = slew_unlimited;
    max_slew_rev = slew_unlimited;
    min_speed = true;
  }

  double start_time = Brain.timer(msec);
  int cursor = 0;
  const char* exit_reason = nullptr;
  bool completed = false;
  double cross_sum2 = 0, cross_max = 0;
  int cross_n = 0;

  wheelVelReset();
  stallReset();
  motion::stopWhenBegin();
  telemetry::motionBegin("followPath", tr.s[tr.n-1].x, tr.s[tr.n-1].y,
                         mathToCompass(tr.s[tr.n-1].theta), true, tr.dir,
                         max_output, time_limit_msec);

  while (Brain.timer(msec) - start_time <= time_limit_msec) {
    double t = (Brain.timer(msec) - start_time) / 1000.0;
    if (t > tr.total_t) { exit_reason = "path_end"; completed = true; break; }

    Sample ref = at(tr, t, cursor);

    // Early hand-off, measured to the END of the path rather than to the
    // reference point -- the question is "am I close enough to the destination
    // to let the next move take over", not "am I on schedule".
    if (exit_radius > 0 &&
        hypot(tr.s[tr.n-1].x - x_pos, tr.s[tr.n-1].y - y_pos) <= exit_radius) {
      exit_reason = "exit_radius";
      completed = true;
      break;
    }
    // stopNextMoveWhen()'s condition. Not `completed`: the robot can be
    // anywhere along the path, so the tail must not claim the end heading.
    if (motion::stopWhenCheck()) {
      exit_reason = "stop_when";
      break;
    }

    wheelVelUpdate();

    // ---- Pose into the math frame ----------------------------------------
    double ptheta = compassToMath(getInertialHeading());

    // The one line that differs between the two followers. Everything below
    // here -- feedforward, per-side feedback, battery comp, the slew clamps,
    // the cross-track scoring, telemetry -- is shared, which is exactly what
    // makes an A/B between them a fair comparison.
    Command cmd = use_ltv
        ? ltv(x_pos, y_pos, ptheta,
              ref.x, ref.y, ref.theta,
              ref.v, ref.w)
        : ramsete(x_pos, y_pos, ptheta,
                  ref.x, ref.y, ref.theta,
                  ref.v, ref.w,
                  ramsete_b, ramsete_zeta);

    // ---- Feedforward ------------------------------------------------------
    //
    // Split linear + angular rather than per-side, because a tank drive scrubs:
    // turning costs more voltage than a per-side linear kV predicts, and that
    // excess is exactly what the angular characterization measures.
    //
    // The angular acceleration comes from the profile's own w column rather
    // than from differentiating the commanded w, which would be feeding back
    // the controller's own noise multiplied by kA_ang.
    double alpha_ref = 0;
    if (cursor + 1 < tr.n) {
      double dt_ref = tr.s[cursor+1].t - tr.s[cursor].t;
      if (dt_ref > 1e-4) alpha_ref = (tr.s[cursor+1].w - tr.s[cursor].w) / dt_ref;
    }

    // The kS bands are ff_kS_band_* in config/tuning.cpp -- the same thresholds
    // the characterization routine uses to decide a sample's sign is meaningful.
    // Below them it did not measure kS, so below them there is no kS to apply.
    double V_lin = drive_kS * softSgn(cmd.v, ff_kS_band_in_s) + drive_kV * cmd.v + drive_kA * ref.a;
    double V_ang = drive_kS_ang * softSgn(cmd.w, ff_kS_band_rad_s) + drive_kV_ang * cmd.w + drive_kA_ang * alpha_ref;

    double left_output  = V_lin - V_ang;
    double right_output = V_lin + V_ang;

    // ---- Per-side velocity feedback --------------------------------------
    double W = distance_between_wheels;
    double v_l_target = cmd.v - cmd.w * W * 0.5;
    double v_r_target = cmd.v + cmd.w * W * 0.5;
    left_output  += drive_kP_vel * (v_l_target - vl_meas);
    right_output += drive_kP_vel * (v_r_target - vr_meas);

    // ---- Battery compensation --------------------------------------------
    //
    // Applied BEFORE the clamp, so the scaling happens in the same units the
    // clamp is expressed in. Never scales DOWN: on a fresh battery reading over
    // 12 V the motors are still commanded in volts and derating them would make
    // a freshly charged robot slower than a half-flat one.
    double comp = 12.0 / Brain.Battery.voltage(volt);
    if (comp < batt_comp_min) comp = batt_comp_min;
    if (comp > batt_comp_max) comp = batt_comp_max;
    left_output  *= comp;
    right_output *= comp;

    if (min_speed) {
      scaleToMin(left_output, right_output, min_output);
    }

    // NO heading-correction PID here, deliberately. The pose controller above
    // IS the heading controller; the project's heading PID stacked on top would
    // be two controllers fighting over one axis. V_ang goes into the log's `hout`
    // column instead, which preserves that column's meaning -- still "the part
    // of the command that differs between the two sides".

    scaleToMax(left_output, right_output, max_output);

    // The four slew clamps, against the GLOBAL prev_*_output, byte-identical to
    // moveToPoint's. Participating in those globals is what lets a follow()
    // chain with the built-in moves.
    //
    // Note the cost: a follow() entered right after an exit = false move
    // inherits that move's last voltage, so its opening ticks can be clamped
    // away from what the feedforward asked for. With max_slew_* at 24 that is a
    // no-op; if anyone lowers them, the follower's start will lag its profile.
    if (prev_left_output - left_output > max_slew_rev) {
      left_output = prev_left_output - max_slew_rev;
    }
    if (prev_right_output - right_output > max_slew_rev) {
      right_output = prev_right_output - max_slew_rev;
    }
    if (left_output - prev_left_output > max_slew_fwd) {
      left_output = prev_left_output + max_slew_fwd;
    }
    if (right_output - prev_right_output > max_slew_fwd) {
      right_output = prev_right_output + max_slew_fwd;
    }
    prev_left_output = left_output;
    prev_right_output = right_output;

    // Score against the PATH, not against the time-indexed reference. A robot
    // sitting perfectly on the line but 300 ms behind schedule has a large
    // reference error and zero path error, and the fix for being late is kV/kA,
    // not b/zeta.
    double cross = crossTrack(tr, x_pos, y_pos, cursor, 20);
    cross_sum2 += cross * cross;
    if (cross > cross_max) cross_max = cross;
    cross_n++;

    telemetry::motionTick(cross, V_lin, mathToCompass(ref.theta), V_ang,
                          left_output, right_output);
    driveChassis(left_output, right_output);

    // Gated on the reference speed, so the check is armed only where the path
    // genuinely expects motion -- see follow_stall_min_ref_v in config/tuning.cpp.
    if (fabs(ref.v) > follow_stall_min_ref_v && stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(motion_tick_msec, msec);
  }
  if (!exit_reason) exit_reason = "timeout";

  if (exit) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold);
  }
  telemetry::motionEnd(exit_reason, exit);
  motion::stopWhenEnd();

  // Recorded after motionEnd. motionEnd no longer waits for the robot to stop
  // rolling (its 150 ms settle was removed 2026-11-26), so final_pos_err is the
  // miss at the instant the loop broke, not the settled miss.
  last_stats.rms_cross = (cross_n > 0) ? sqrt(cross_sum2 / cross_n) : 0;
  last_stats.max_cross = cross_max;
  last_stats.final_pos_err = hypot(tr.s[tr.n-1].x - x_pos, tr.s[tr.n-1].y - y_pos);
  last_stats.elapsed_s = (Brain.timer(msec) - start_time) / 1000.0;
  last_stats.ticks = cross_n;
  last_stats.reason = exit_reason;
  last_stats.follower = chosen;

  // The follower is named here because these numbers are the ones an A/B gets
  // compared on, and a log that does not say which controller produced them is
  // a log you cannot use a week later.
  if (motion_log && cross_n > 0) {
    printf("# follow: follower=%s  rms_cross=%.2f in  max_cross=%.2f in  ticks=%d  reason=%s\n",
           followerName(chosen), sqrt(cross_sum2 / cross_n), cross_max, cross_n,
           exit_reason);
  }

  // Same defensive rule as boomerang's tail: a follower that timed out or
  // stalled mid-curve can be ninety degrees off the path's end heading, and
  // handing that heading to the next driveTo turns a drive into a spin.
  correct_angle = completed ? mathToCompass(tr.s[tr.n-1].theta) : getInertialHeading();
  is_turning = false;
}

void followWaypoints(const Waypoint* wp, int count, int dir, double time_limit_msec,
                     bool exit, double max_output, double exit_radius,
                     Follower use) {
  Limits lim = defaultLimits();
  Trajectory& tr = build(wp, count, lim, dir);
  if (!tr.ok) {
    printf("# followWaypoints(): build failed (%s) -- not moving\n",
           tr.err ? tr.err : "unknown");
    return;
  }
  follow(tr, time_limit_msec, exit, max_output, exit_radius, use);
}

}  // namespace path
