/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  telemetry.cpp                                                             */
/*                                                                            */
/*  Debug output: pose printing and the motion log. See telemetry.h -- none   */
/*  of this changes robot behavior.                                           */
/*  (The live brain screen is now the DEBUG tab in selector.cpp.)             */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include <cstring>
#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "telemetry.h"
#include "subsystems/cascade.h"
#include <cmath>
#include <iostream>

namespace telemetry {

// The live debug screen used to be here. It is now the DEBUG tab of the
// touchscreen UI -- see drawDebugTab() in selector.cpp -- so it no longer
// needs `debug` = true or a re-download to reach.

// ============================================================================
// Pose printing
// ============================================================================

void printPos() {
  std::cout << "(" << x_pos << ", " << y_pos << ", " << getInertialHeading()
            << ")\n";
}

/*
 * printPosController
 * Prints the pose to the controller screen after a tuning move has settled, so
 * you can read how far the robot actually went without a laptop.
 *
 * The console line underneath compares two ways of turning drive encoders into
 * inches, which is how you tell an odometry problem from a drivetrain problem:
 *   grp = the MOTOR GROUP average, which is what driveTo() uses to decide it
 *         arrived.
 *   one = a single motor per side.
 * On the all-blue drive grp, one and odomY should all agree with each other and
 * with a tape measure. grp short of one means a motor is declared with the
 * wrong cartridge; both off odomY means wheel_distance_in or a tracking-wheel
 * diameter is wrong. (The previous mixed-cartridge drive dragged grp low by
 * design; that is gone.)
 */
void printPosController() {
  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("X:%.1f Y:%.1f", x_pos, y_pos);
  controller_1.Screen.setCursor(2, 1);
  controller_1.Screen.print("H:%.1f", getInertialHeading());
  controller_1.Screen.setCursor(3, 1);
  controller_1.Screen.print("M:%d V:%.0f", (int)left_chassis1.position(degrees),
                            vertical_tracker.position(degrees));

  double grp = (fabs((getLeftRotationDegree() / 360.0) * wheel_distance_in) +
                fabs((getRightRotationDegree() / 360.0) * wheel_distance_in)) / 2.0;
  double one = (fabs((left_chassis1.position(degrees) / 360.0) * wheel_distance_in) +
                fabs((right_chassis1.position(degrees) / 360.0) * wheel_distance_in)) / 2.0;
  std::cout << "grp(driveTo)=" << grp << "  one(full motor)=" << one
            << "  odomY=" << y_pos << "\n";
}

// ============================================================================
// Drive motion log
// ============================================================================
//
// A CSV trace of one drive motion, plus -- the part that actually answers "why
// did it stop there" -- a summary line measuring where the robot ended up
// relative to where it was told to go.
//
// The motion functions in custom/src/motion/ call motionBegin/Tick/End.
// Everything here is a no-op unless `motion_log` is true in config/tuning.cpp.
//
// READING THE SUMMARY. The miss is split into two numbers in the robot's own
// frame at the moment it stopped, because they have different causes:
//
//   along  distance short of (negative) or past (positive) the target, measured
//          along the direction of travel. This is the exit condition and the
//          distance PID: a consistent negative means the move is quitting early
//          or stalling out before it arrives.
//   lat    how far to the right (positive) or left (negative) of the target the
//          robot finished. The distance PID cannot fix this one -- lateral miss
//          comes from heading, so it points at the heading gains, the heading
//          target, or odometry.
//
// A move that is 2" short with lat ~0 is a completely different bug from one
// that is on the plane but 2" to the side, and without the split they look the
// same on a tape measure.
//
// COLUMNS (one line per 50 ms):
//   t      ms since the move started
//   err    the error the main PID is working on -- inches for drives, degrees
//          for turns. For moveToPoint/boomerang this is distance to the target
//          (boomerang measures to its carrot point, so it does not go to zero
//          the way the others do)
//   out    what that PID asked for, in volts, BEFORE clamping and slew
//   herr   heading error in degrees: what the heading PID sees
//   hout   the heading correction in volts, added to one side and subtracted
//          from the other
//   L,R    what was actually commanded to each side, in volts, after everything
//   x,y,h  the odom pose
//   vel    speed in inches/sec, from the pose
//   w      turn rate in degrees/sec
//
// The two comparisons worth making: `out` against `L,R` shows how much of what
// the PID wanted was thrown away by the clamp (if they disagree for most of the
// move, max_output is what is controlling the robot, not the gains); and `err`
// against `vel` at the end shows whether it arrived or stalled -- err flat and
// nonzero with vel at 0 and a couple of volts on L,R is a stall, not an arrival.
// ============================================================================

static bool motion_active = false;
static const char* motion_kind = "";
static double motion_start = 0;
static double motion_tx = 0, motion_ty = 0, motion_ta = 0;
static bool motion_point_target = false;
static int motion_dir = 1;
static int motion_calls = 0;
static int motion_seq = 0;
static double motion_prev_t = 0, motion_prev_x = 0, motion_prev_y = 0,
              motion_prev_h = 0;

// ----- Scoring state -----
//
// Separate from `motion_active`, which gates the CSV. These run whenever a move
// runs, so a tuner can score with the log off -- which it must, because the
// per-tick printf is enough loop time to move the very derivative term being
// scored.
static MoveStats move_stats = {0, 0, 0, 0, -1, 0, 0, 0, 0, "never run", false};
static bool stats_active = false;
// Its own clock, because motion_start is only set when the CSV is on.
static double stats_start = 0;
static double stats_prev_t = 0;
static double stats_settle_band = 0.5;
static double stats_settle_since = -1;   // when |err| last entered the band
static bool stats_in_band = false;
// Sign of the error at the start of the move, so "past the target" is defined
// relative to the direction it was actually going. 0 until the first tick.
static int stats_err_sign = 0;

const MoveStats& lastMove() { return move_stats; }

void setSettleBand(double band) { stats_settle_band = band; }

// Compact mode (motion_log_csv = false): what a move's one summary line needs
// from its start. run_t0 is the run clock's zero, for the T+ stamps.
static double run_t0 = 0;
static double begin_x = 0, begin_y = 0, begin_h = 0, begin_vel = 0;
static double begin_max = 0, begin_limit = 0;

// " !!" on the lines worth reading first: a move that ran out of time or
// stalled ended wherever it happened to be.
static const char* flagFor(const char* reason) {
  return (strncmp(reason, "timeout", 7) == 0 || strcmp(reason, "stalled") == 0)
             ? " !!" : "";
}

void startMotionRun(const char* name) {
  run_t0 = Brain.timer(msec);
  if (!motion_log) return;
  motion_seq = 0;  // move numbers restart per run, so two runs line up
  // Blank line first: the terminal usually has boot chatter in it, and this
  // makes the start of a capture unambiguous when it gets pasted somewhere.
  printf("\n\n#############################################################\n");
  printf("# RUN: %s\n", name);
  // Battery goes in the header because it is the usual explanation for two
  // runs of the same auton landing in different places. At a fixed max_output
  // a tired battery is simply a slower robot.
  printf("# battery=%d%% (%.2fV)\n",
         (int)Brain.Battery.capacity(percentUnits::pct),
         Brain.Battery.voltage(volt));
  printf("# dist kp=%.3f ki=%.3f kd=%.3f | head kp=%.3f ki=%.3f kd=%.3f | "
         "turn kp=%.3f ki=%.3f kd=%.3f\n",
         distance_kp, distance_ki, distance_kd, heading_correction_kp,
         heading_correction_ki, heading_correction_kd, turn_kp, turn_ki,
         turn_kd);
  printf("# chase_power=%.2f min_output=%.1f wheel_in_per_rev=%.4f\n",
         chase_power, min_output, wheel_distance_in);
  if (!motion_log_csv) {
    printf("# one line per move: #n kind T+start used/limit ms reason | "
           "from -> to | target, miss | end speed.  !! = timeout or stall\n");
  }
  printf("#############################################################\n");
}

void motionMark(const char* label) {
  if (!motion_log) return;
  // The pose here is what the NEXT move starts from. A move that lands
  // perfectly out of a mark that was already wrong is not the move's fault --
  // this is how that shows up, and it is why the marks bracket the swings and
  // the claw work, which the motion log does not otherwise see.
  printf("# >> %s @ (%.2f,%.2f,%.1f)\n", label, x_pos, y_pos,
         getInertialHeading());
}

void motionBegin(const char* kind, double tx, double ty, double ta,
                 bool point_target, int dir, double max_output,
                 double time_limit_msec) {
  // Scoring first, and NOT gated on motion_log -- see the MoveStats note in
  // telemetry.h. Everything below the guard is the CSV.
  move_stats.itae = 0;
  move_stats.iae = 0;
  move_stats.itae_heading = 0;
  move_stats.peak_overshoot = 0;
  move_stats.settle_msec = -1;
  move_stats.final_err = 0;
  move_stats.final_err_heading = 0;
  move_stats.elapsed_msec = 0;
  move_stats.ticks = 0;
  move_stats.reason = "running";
  move_stats.valid = false;
  stats_active = true;
  stats_start = Brain.timer(msec);
  stats_prev_t = stats_start;
  stats_settle_since = -1;
  stats_in_band = false;
  stats_err_sign = 0;

  if (!motion_log) return;
  motion_active = true;
  motion_kind = kind;
  motion_start = Brain.timer(msec);
  motion_tx = tx;
  motion_ty = ty;
  motion_ta = ta;
  motion_point_target = point_target;
  motion_dir = dir;
  motion_calls = 0;
  motion_seq++;
  motion_prev_t = motion_start;
  motion_prev_x = x_pos;
  motion_prev_y = y_pos;
  motion_prev_h = getInertialHeading();
  begin_x = x_pos;
  begin_y = y_pos;
  begin_h = motion_prev_h;
  begin_vel = robot_vel_in_s;
  begin_max = max_output;
  begin_limit = time_limit_msec;
  if (!motion_log_csv) return;  // compact: motionEnd prints the one line

  printf("\n# --- move %d: %s ---\n", motion_seq, motion_kind);
  if (point_target) {
    printf("# target=(%.2f,%.2f) angle=%.1f dir=%d max=%.1fV limit=%.0fms\n", tx,
           ty, ta, dir, max_output, time_limit_msec);
  } else {
    printf("# target=%.2f dir=%d max=%.1fV limit=%.0fms\n", tx, dir, max_output,
           time_limit_msec);
  }
  printf("# from=(%.2f,%.2f,%.1f) kp=%.3f ki=%.3f kd=%.3f hkp=%.3f hki=%.3f "
         "hkd=%.3f\n",
         x_pos, y_pos, getInertialHeading(), distance_kp, distance_ki,
         distance_kd, heading_correction_kp, heading_correction_ki,
         heading_correction_kd);
  printf("t,err,out,herr,hout,L,R,x,y,h,vel,w\n");
}

void motionTick(double err, double out, double head_target, double hout,
                double left_v, double right_v) {
  // ---- Scoring: every tick, log or no log --------------------------------
  if (stats_active) {
    double now_s = Brain.timer(msec);
    double dt = (now_s - stats_prev_t) / 1000.0;
    stats_prev_t = now_s;
    // Guard the same way updateVelocity() does: a dt of zero means the brain
    // clock has not ticked, and a huge one means this is the first sample.
    if (dt > 0 && dt < 0.5) {
      double t = (now_s - stats_start) / 1000.0;
      double abs_err = fabs(err);
      move_stats.itae += t * abs_err * dt;
      move_stats.iae += abs_err * dt;
      // The steering channel, scored separately. head_target is what the
      // heading PID is aiming at; the live heading is what it got.
      move_stats.itae_heading +=
          t * fabs(head_target - getInertialHeading()) * dt;
    }
    // Overshoot is error that changed SIGN -- the robot went past the target.
    //
    // Which sign counts as "past" depends on which way the move was going, so
    // it is taken from the FIRST tick's error rather than assumed positive. A
    // turnToAngle() to a heading BELOW the current one reports a negative error
    // that rises to zero; measuring overshoot as "err went negative" would then
    // report the whole approach as overshoot and record the initial error as
    // the peak.
    if (stats_err_sign == 0 && fabs(err) > 1e-9) {
      stats_err_sign = (err > 0) ? 1 : -1;
    }
    double past = -err * stats_err_sign;  // > 0 once the error has flipped
    if (past > move_stats.peak_overshoot) move_stats.peak_overshoot = past;

    // Settle time: the first moment |err| entered the band and never left it
    // again. Tracked as "when the current unbroken stay began", so a config
    // that dips into the band and bounces back out does not get credit for the
    // dip.
    if (fabs(err) <= stats_settle_band) {
      if (!stats_in_band) {
        stats_in_band = true;
        stats_settle_since = Brain.timer(msec);
      }
    } else {
      stats_in_band = false;
      stats_settle_since = -1;
    }
    move_stats.final_err = fabs(err);
    move_stats.final_err_heading = fabs(head_target - getInertialHeading());
    move_stats.ticks++;
  }

  // ---- The CSV: throttled, and only when asked ---------------------------
  if (!motion_log || !motion_log_csv || !motion_active) return;
  // Every fifth call, i.e. 20 lines a second out of a 100 Hz control loop.
  // Printing on every tick costs enough loop time to move the derivative term,
  // which would make the log change the thing it is measuring.
  if (motion_calls++ % 5 != 0) return;

  double now = Brain.timer(msec);
  double h = getInertialHeading();
  double dt = (now - motion_prev_t) / 1000.0;
  double vel = 0, w = 0;
  if (dt > 0) {
    vel = hypot(x_pos - motion_prev_x, y_pos - motion_prev_y) / dt;
    w = (h - motion_prev_h) / dt;
  }
  motion_prev_t = now;
  motion_prev_x = x_pos;
  motion_prev_y = y_pos;
  motion_prev_h = h;

  printf("%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.0f\n",
         now - motion_start, err, out, head_target - h, hout, left_v, right_v,
         x_pos, y_pos, h, vel, w);
}

void motionEnd(const char* reason, bool exit) {
  // Close the scoring record first, before the 150 ms settle wait below -- that
  // wait belongs to the CSV's final-pose reading, and charging it to the move's
  // elapsed time would make every logged move look slower than it was.
  if (stats_active) {
    stats_active = false;
    move_stats.elapsed_msec = Brain.timer(msec) - stats_start;
    move_stats.reason = reason;
    // Settled only if the error was still inside the band when the move ended.
    // stats_settle_since holds when the current unbroken stay began.
    move_stats.settle_msec =
        (stats_in_band && stats_settle_since >= 0)
            ? stats_settle_since - stats_start
            : -1;
    move_stats.valid = (move_stats.ticks > 0);
  }

  if (!motion_log || !motion_active) return;
  motion_active = false;
  double elapsed = Brain.timer(msec) - motion_start;

  // Read the pose AFTER the robot has stopped rolling. Sampling the instant the
  // loop breaks measures where the robot was when it gave up, not where it
  // parked, and the difference is most of what a miss looks like on the field.
  // Only for moves that stop: a chained move is meant to still be moving here,
  // and waiting would inject a pause into the sequence.
  // 2026-11-26: the 150 ms settle wait was removed -- it paused the robot
  // after every stopping move. The pose below is read the instant the move ends.
  // if (exit) wait(150, msec);

  double h = getInertialHeading();
  if (!motion_log_csv) {
    // Compact: the whole move on one line.
    printf("#%d %s T+%.2f %.0f/%.0fms %s%s | (%.1f,%.1f,%.0f)->(%.1f,%.1f,%.0f)",
           motion_seq, motion_kind, (motion_start - run_t0) / 1000.0, elapsed,
           begin_limit, reason, flagFor(reason), begin_x, begin_y, begin_h, x_pos,
           y_pos, h);
    if (motion_point_target) {
      double travel = degToRad(h + (motion_dir > 0 ? 0 : 180));
      double dx = x_pos - motion_tx, dy = y_pos - motion_ty;
      printf(" | tgt (%.1f,%.1f) miss %.1f along %+.1f lat %+.1f", motion_tx,
             motion_ty, hypot(dx, dy), dx * sin(travel) + dy * cos(travel),
             dx * cos(travel) - dy * sin(travel));
    } else {
      printf(" | tgt %.1f", motion_tx);
    }
    printf(" | %.0fV v0 %.0f v1 %.0f in/s\n", begin_max, begin_vel,
           robot_vel_in_s);
    return;
  }
  printf("# %s #%d END reason=%s t=%.0fms pose=(%.2f,%.2f,%.1f)", motion_kind,
         motion_seq, reason, elapsed, x_pos, y_pos, h);

  if (motion_point_target) {
    // Split the miss along and across the direction of travel. Heading + 180
    // when reversing, so "along" always means "in the direction the robot was
    // going" and a negative number always means it stopped short.
    double travel = degToRad(h + (motion_dir > 0 ? 0 : 180));
    double dx = x_pos - motion_tx, dy = y_pos - motion_ty;
    // x is the sine axis and y the cosine axis in this coordinate system, so
    // the unit vector along the heading is (sin, cos) and its right-hand
    // normal is (cos, -sin).
    double along = dx * sin(travel) + dy * cos(travel);
    double lat = dx * cos(travel) - dy * sin(travel);
    printf(" miss=%.2f along=%+.2f lat=%+.2f dh=%+.1f", hypot(dx, dy), along,
           lat, h - motion_ta);
  }
  printf("\n");
}

// ============================================================================
// turnToPoint log
// ============================================================================
//
// Its own capture, because a turnToPoint that ends up not facing the point
// has two very different explanations and the drive columns cannot tell them
// apart:
//
//   THE TURN   the PID went past the target, coasted after the stop, or ran
//              out of time. The heading ends up away from the target it was
//              GIVEN.
//   THE POSE   the turn landed exactly on its target, but odometry computed
//              that target from a pose that was wrong, so it faced the wrong
//              place. The heading matches the target and the robot still
//              misses the point.
//
// The summary splits the final aim error into those two, and the `>>` lines
// at the bottom say which one it was.
//
// COLUMNS (one line per 20 ms -- finer than the drive log's 50 ms, because a
// turn is over in well under a second and a 50 ms trace steps right over the
// overshoot it is meant to show; the peak and the band entries in the summary
// are tracked on EVERY tick regardless):
//   t      ms since the turn started
//   tgt    the heading being aimed at THIS tick. It moves: turnToPoint
//          recomputes it from the pose every tick, so a pose that drifts drags
//          the target with it
//   h      inertial heading
//   err    tgt - h, degrees
//   rate   d(err)/dt, deg/s -- what the arrival gate holds against
//          turn_settle_rate_deg_s
//   P,I,D  the PID's three terms, volts. D is the brake: P still large and D
//          small as h closes on tgt is a turn arriving too fast to stop
//   out    P+I+D, before the clamp
//   cmd    volts actually sent, + = clockwise (left side forward). `out`
//          beyond `cmd` means max_output, not the gains, is driving the turn
//   Lrpm,Rrpm  what the drive motors actually did
//   x,y    odom pose
//   slide  inches odometry thinks the robot center has moved since the turn
//          began. A turn in place should leave this near 0; if it grows while
//          the robot visibly spins on the spot, the tracking-wheel offsets are
//          wrong and they are dragging tgt around
//   w      odometry's turn rate, deg/s
// ============================================================================

static bool tp_active = false;
static double tp_px = 0, tp_py = 0;
static int tp_dir = 1;
static double tp_max_output = 12;
static double tp_t0 = 0, tp_x0 = 0, tp_y0 = 0, tp_h0 = 0, tp_target0 = 0;
static double tp_hdeg0 = 0, tp_vdeg0 = 0;  // raw tracker degrees at the start
static int tp_ticks = 0;
static int tp_clamped_ticks = 0;
static int tp_sign = 0;                    // sign of the first tick's error
static double tp_cross_t = -1;             // first time it went past, -1 never
static double tp_peak_past = 0, tp_peak_t = -1;
static double tp_small_since = -1, tp_big_since = -1;  // current stay in band
static double tp_peak_w = 0;
static double tp_last_tgt = 0, tp_last_rate = 0;

void turnPointBegin(double px, double py, int dir, double target_deg,
                    double max_output, double time_limit_msec) {
  if (!motion_log) return;
  tp_active = true;
  motion_seq++;
  tp_px = px;
  tp_py = py;
  tp_dir = dir;
  tp_max_output = max_output;
  tp_t0 = Brain.timer(msec);
  tp_x0 = x_pos;
  tp_y0 = y_pos;
  tp_h0 = getInertialHeading();
  tp_target0 = target_deg;
  tp_hdeg0 = horizontal_tracker.position(degrees);
  tp_vdeg0 = vertical_tracker.position(degrees);
  tp_ticks = 0;
  tp_clamped_ticks = 0;
  tp_sign = 0;
  tp_cross_t = -1;
  tp_peak_past = 0;
  tp_peak_t = -1;
  tp_small_since = -1;
  tp_big_since = -1;
  tp_peak_w = 0;
  tp_last_tgt = target_deg;
  tp_last_rate = 0;

  begin_vel = robot_vel_in_s;
  begin_limit = time_limit_msec;
  if (!motion_log_csv) return;  // compact: turnPointEnd prints the one line

  double dist = hypot(px - x_pos, py - y_pos);
  printf("\n# --- move %d: turnToPoint ---\n", motion_seq);
  printf("# point=(%.2f,%.2f) dir=%d (%s faces it) max=%.1fV limit=%.0fms\n",
         px, py, dir, dir == -1 ? "back" : "front", max_output,
         time_limit_msec);
  // How sensitive the aim is to the pose from here: the closer the point, the
  // more degrees an inch of odometry error is worth.
  printf("# from=(%.2f,%.2f,%.1f) dist=%.1fin target=%.1f err=%+.1f | 1 in of "
         "pose error here = %.1f deg of aim\n",
         x_pos, y_pos, tp_h0, dist, target_deg, target_deg - tp_h0,
         radToDeg(atan2(1.0, dist)));
  // Still rolling from the last move means the pose -- and so the target --
  // keeps moving through the turn. The lift height is rotational inertia.
  printf("# at start: moving %.1f in/s, turning %.0f deg/s | lift=%.1fin | "
         "battery=%d%% (%.2fV)\n",
         robot_vel_in_s, robot_omega_deg_s, cascade::height(),
         (int)Brain.Battery.capacity(percentUnits::pct),
         Brain.Battery.voltage(volt));
  printf("# turn kp=%.3f ki=%.3f kd=%.3f | arrives at |err|<=%.1f for %.0fms "
         "or <=%.1f for %.0fms, with |rate|<=%.0f deg/s | I inside %.1f deg, "
         "max %.1fV\n",
         turn_kp, turn_ki, turn_kd, turn_tolerance_deg,
         turn_point_small_settle_msec,
         turn_tolerance_deg * turn_big_tolerance_scale,
         turn_point_big_settle_msec, turn_settle_rate_deg_s,
         turn_integral_range_deg, turn_integral_max_volts);
  printf("t,tgt,h,err,rate,P,I,D,out,cmd,Lrpm,Rrpm,x,y,slide,w\n");
}

void turnPointTick(double target_deg, double heading, double err_rate,
                   double p, double i, double d, double out, double cmd) {
  if (!tp_active) return;
  double t = Brain.timer(msec) - tp_t0;
  double err = target_deg - heading;

  // Every tick, not just the printed ones: the peak and the moments it entered
  // each band are exactly what a 20 ms trace can step over.
  if (tp_sign == 0 && fabs(err) > 1e-9) tp_sign = (err > 0) ? 1 : -1;
  double past = -err * tp_sign;  // > 0 once it has gone beyond the target
  if (past > 0 && tp_cross_t < 0) tp_cross_t = t;
  if (past > tp_peak_past) {
    tp_peak_past = past;
    tp_peak_t = t;
  }
  double small_tol = turn_tolerance_deg;
  double big_tol = turn_tolerance_deg * turn_big_tolerance_scale;
  if (fabs(err) <= small_tol) {
    if (tp_small_since < 0) tp_small_since = t;
  } else {
    tp_small_since = -1;
  }
  if (fabs(err) <= big_tol) {
    if (tp_big_since < 0) tp_big_since = t;
  } else {
    tp_big_since = -1;
  }
  if (fabs(out) > tp_max_output) tp_clamped_ticks++;
  if (fabs(robot_omega_deg_s) > tp_peak_w) tp_peak_w = fabs(robot_omega_deg_s);
  tp_last_tgt = target_deg;
  tp_last_rate = err_rate;

  if (tp_ticks++ % 2 != 0 || !motion_log_csv) return;
  printf("%.0f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.2f,"
         "%.2f,%.2f,%.0f\n",
         t, target_deg, heading, err, err_rate, p, i, d, out, cmd,
         left_chassis.velocity(rpm), right_chassis.velocity(rpm), x_pos, y_pos,
         hypot(x_pos - tp_x0, y_pos - tp_y0), robot_omega_deg_s);
}

void turnPointEnd(const char* reason) {
  if (!tp_active) return;
  tp_active = false;
  double exit_t = Brain.timer(msec) - tp_t0;
  double exit_h = getInertialHeading();
  double exit_w = robot_omega_deg_s;

  // Watch the robot stop. The caller still holds is_turning, so the heading
  // hold is not driving and anything the heading does now is pure coast.
  // 2026-11-26: 150 ms wait removed (it paused the robot after every turn).
  // wait(150, msec);

  double h = getInertialHeading();
  double tgt = normalizeTarget(
      radToDeg(atan2(tp_px - x_pos, tp_py - y_pos)) + (tp_dir == -1 ? 180 : 0));
  double dist = hypot(tp_px - x_pos, tp_py - y_pos);

  // The final aim error, and the two places it can come from:
  //   turn_miss  how far the heading ended from the target the PID was last
  //              given -- the exit error plus the coast after the stop
  //   tgt_shift  how far the target itself moved during the turn, because the
  //              pose moved. Real if the robot really slid; odometry error if
  //              it spun on the spot.
  double aim = h - tgt;  // + = clockwise of the point
  double exit_miss = exit_h - tp_last_tgt;
  double coast = h - exit_h;
  double turn_miss = h - tp_last_tgt;
  // The two targets were unwrapped against different headings; bring the
  // difference back into +/-180 so a near-180 turn cannot report a 360 jump.
  double tgt_shift = tgt - tp_target0;
  while (tgt_shift > 180) tgt_shift -= 360;
  while (tgt_shift < -180) tgt_shift += 360;
  double slide_x = x_pos - tp_x0, slide_y = y_pos - tp_y0;
  double slide = hypot(slide_x, slide_y);

  if (!motion_log_csv) {
    // Compact: the whole turn on one line. `slid` is how far the pose moved
    // during the turn; `aim` is how far off the point it ended up facing.
    printf("#%d turnToPoint T+%.2f %.0f/%.0fms %s%s | (%.1f,%.1f,%.0f)->"
           "(%.1f,%.1f,%.0f) | pt (%.1f,%.1f) aim %+.1f deg | slid %.1f in | "
           "over %.1f deg | v0 %.0f in/s\n",
           motion_seq, (tp_t0 - run_t0) / 1000.0, exit_t, begin_limit, reason,
           flagFor(reason), tp_x0, tp_y0, tp_h0, x_pos, y_pos, h, tp_px, tp_py,
           aim, slide, tp_peak_past, begin_vel);
    return;
  }
  printf("# turnToPoint #%d END reason=%s t=%.0fms | clamped on %d/%d ticks | "
         "peak turn rate %.0f deg/s\n",
         motion_seq, reason, exit_t, tp_clamped_ticks, tp_ticks, tp_peak_w);
  printf("#   aim:       facing %.1f, point is at %.1f from the settled pose "
         "-> %+.1f deg (%s of it) = %.2f in sideways at %.1f in\n",
         h, tgt, aim, aim >= 0 ? "clockwise" : "counter-clockwise",
         dist * sin(degToRad(fabs(aim))), dist);
  printf("#   the turn:  stopped %+.1f deg from its last target (at exit %+.1f "
         "off, error rate %.0f deg/s, turning %.0f deg/s; then coasted %+.1f)\n",
         turn_miss, exit_miss, tp_last_rate, exit_w, coast);
  if (tp_cross_t >= 0) {
    printf("#   overshoot: went past the target at %.0fms, peak %.1f deg past "
           "at %.0fms\n",
           tp_cross_t, tp_peak_past, tp_peak_t);
  } else {
    printf("#   overshoot: never went past the target\n");
  }
  // When the error entered each arrival band and stayed there to the end.
  char small_s[32], big_s[32];
  if (tp_small_since >= 0) {
    snprintf(small_s, sizeof(small_s), "from %.0fms on", tp_small_since);
  } else {
    snprintf(small_s, sizeof(small_s), "NOT at the end");
  }
  if (tp_big_since >= 0) {
    snprintf(big_s, sizeof(big_s), "from %.0fms on", tp_big_since);
  } else {
    snprintf(big_s, sizeof(big_s), "NOT at the end");
  }
  printf("#   settle:    inside %.1f deg %s | inside %.1f deg %s\n",
         turn_tolerance_deg, small_s,
         turn_tolerance_deg * turn_big_tolerance_scale, big_s);
  printf("#   the pose:  odometry slid %.2f in during the turn (dx %+.2f, dy "
         "%+.2f), moving the target %+.1f deg (%.1f -> %.1f)\n",
         slide, slide_x, slide_y, tgt_shift, tp_target0, tgt);

  // What the tracking wheels say about their own offsets, the same sum Tune:
  // Odom does: a wheel d from the center of rotation rolls d * theta. Rough --
  // any real slide gets folded in -- but a big disagreement with the config is
  // worth a proper Tune: Odom run.
  double turned = h - tp_h0;
  double h_in = (horizontal_tracker.position(degrees) - tp_hdeg0) *
                horizontal_tracker_diameter * M_PI / 360.0;
  double v_in = (vertical_tracker.position(degrees) - tp_vdeg0) *
                vertical_tracker_diameter * M_PI / 360.0;
  if (fabs(turned) >= 20) {
    double th = degToRad(turned);
    printf("#   trackers:  horizontal rolled %+.2f in, vertical %+.2f in over "
           "%+.1f deg -> implied offsets h %+.2f, v %+.2f (config %+.2f, "
           "%+.2f)\n",
           h_in, v_in, turned, -h_in / th, -v_in / th,
           horizontal_tracker_dist_from_center,
           vertical_tracker_dist_from_center);
  } else {
    printf("#   trackers:  horizontal rolled %+.2f in, vertical %+.2f in over "
           "%+.1f deg (too small a turn to estimate offsets)\n",
           h_in, v_in, turned);
  }

  // The verdict. Two separate questions, so up to two lines.
  if (strcmp(reason, "timeout") == 0 || fabs(turn_miss) > turn_tolerance_deg) {
    printf("# >> TURN: it stopped %+.1f deg off the target it was given (%s). "
           "The heading did not reach where odometry was aiming.\n",
           turn_miss, reason);
  } else {
    printf("# >> TURN OK: it stopped within %.1f deg of its target. If the "
           "robot visibly misses the point anyway, odometry was wrong -- "
           "measure the robot against the from= pose above.\n",
           fabs(turn_miss));
  }
  if (slide > 0.5) {
    printf("# >> POSE MOVED %.2f in during the turn and dragged the aim %+.1f "
           "deg. If the robot spun on the spot, that slide is odometry error "
           "(tracker offsets).\n",
           slide, tgt_shift);
  }
}

}  // namespace telemetry
