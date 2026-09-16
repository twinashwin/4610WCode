/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  telemetry.cpp                                                             */
/*                                                                            */
/*  Debug output: pose printing, the motion/cascade logs, and the cascade PID  */
/*  move watcher. See telemetry.h -- none of this changes robot behavior.      */
/*  (The live brain screen is now the DEBUG tab in selector.cpp.)              */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "telemetry.h"
#include "selector.h"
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
 * The console line underneath compares the two ways of turning drive encoders
 * into inches, which is how you tell an odometry problem from a drivetrain
 * problem:
 *   grp = the MOTOR GROUP average, which is what driveTo() uses to decide it
 *         arrived. Because the middle motors are geared up ~2.25x, their output
 *         shafts spin far slower per inch and drag the group average LOW.
 *   one = a single full-geared motor, which should agree with odometry and
 *         with a tape measure.
 * Expect grp to read short of odomY. If they agree, the gearing assumption
 * above no longer holds.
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
// Full cascade sensor log
//
// For checking THE BOTTOM DETECTOR. The lift is driven on times, not heights,
// so there is no control loop here to diagnose -- what this capture is for is
// the one thing the sensor still does: notice the floor.
//
// The columns that answer that:
//   det/valid  det is isObjectDetected(); valid is what the subsystem accepted
//              (the ~9999 mm filter, the cascade_lidar_max_in range and the
//              signal-strength gate). BOTH GO 0 A FEW INCHES UP AND THAT IS
//              CORRECT -- the beam only sees the lift near the floor.
//   lift/btm   the in-band reading, and whether it counts as the bottom. btm
//              should go 1 as the lift lands and 0 as it leaves, cleanly, every
//              cycle. A landing that does not set btm=1 is the failure worth
//              finding: a timed descent would then run its whole duration.
//   size       raw signal strength inside the band.
// ============================================================================

static void cascadeLogTask() {
  // Blank line first: the terminal usually has boot chatter in it, and this
  // makes the start of a capture unambiguous when it gets pasted somewhere.
  printf("\n# cascade log -- drive the lift up and down on L1/L2, then copy all of this\n");
  printf("# lidar: range=%.1f min_size=%.0f bottom=%.2f (bottom detector only)\n",
         cascade_lidar_max_in, cascade_lidar_min_size, cascade_bottom_stop_in);
  printf("t,lift,tgt,out,lidar_in,raw_mm,det,valid,size,btm,amps\n");

  double start = Brain.timer(msec);
  while (true) {
    // Read the sensor directly here, deliberately: this is the one place that
    // wants the raw truth rather than what cascade::height() made of it. A
    // difference between raw_in and lift is the subsystem holding its last good
    // reading through a dropout.
    bool det = cascade_height_sensor.isObjectDetected();
    double raw_mm = cascade_height_sensor.objectDistance(mm);
    double raw_in = cascade_height_sensor.objectDistance(distanceUnits::in);

    printf("%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%d,%d,%d,%d,%.2f\n",
           Brain.timer(msec) - start, cascade::height(), cascade::targetHeight(),
           cascade::lastOutput(), raw_in, raw_mm, det ? 1 : 0,
           cascade::sensorValid() ? 1 : 0,
           (int)cascade_height_sensor.objectRawSize(),
           cascade::atBottom() ? 1 : 0, cascade::motorAmps());

    wait(50, msec);
  }
}

void startCascadeLog() {
  if (!debug) return;
  // `static thread` initializes exactly once, so repeat calls are no-ops.
  static thread logger = thread(cascadeLogTask);
}

// ============================================================================
// Cascade move watcher
// ============================================================================

void watchCascadeMove(const char* label) {
  double start = Brain.timer(msec);

  // The 10 s ceiling is a safety net: if a move somehow never clears
  // isPidActive(), this still returns instead of hanging the tuning routine.
  while (cascade::isPidActive() && Brain.timer(msec) - start < 10000) {
    double height = cascade::height();
    double error = cascade::targetHeight() - height;

    Brain.Screen.setCursor(1, 1);
    Brain.Screen.clearLine(1);
    Brain.Screen.print("tgt %.2f  ht %.2f", cascade::targetHeight(), height);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.clearLine(2);
    Brain.Screen.print("err %.2f  out %.1fV", error, cascade::lastOutput());

    // tgt = -1 means a timed move, which has no height target at all. lidar is
    // the sensor read again right here, -1 once the lift leaves its range --
    // which for anything but a move near the floor is most of the trace.
    printf("%s t=%.0f tgt=%.2f ht=%.2f err=%.2f out=%.2f lidar=%.2f\n",
           label, Brain.timer(msec) - start, cascade::targetHeight(), height,
           error, cascade::lastOutput(), cascade::lidarInches());
    wait(50, msec);
  }

  wait(1, sec);  // settle on the brake-hold before reading the final error
  printf("%s FINAL tgt=%.2f ht=%.2f err=%.2f lidar=%.2f btm=%s\n",
         label, cascade::targetHeight(), cascade::height(),
         cascade::targetHeight() - cascade::height(), cascade::lidarInches(),
         cascade::atBottom() ? "yes" : "no");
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

void startMotionRun(const char* name) {
  if (!motion_log) return;
  motion_seq = 0;  // move numbers restart per run, so two runs line up
  // Blank line first: the terminal usually has boot chatter in it, and this
  // makes the start of a capture unambiguous when it gets pasted somewhere.
  printf("\n\n#############################################################\n");
  printf("# RUN: %s\n", name);
  // Battery goes in the header because it is the usual explanation for two
  // runs of the same auton landing in different places. At a fixed max_output
  // a tired battery is simply a slower robot.
  printf("# battery=%d%% (%.2fV) alliance=%s\n",
         (int)Brain.Battery.capacity(percentUnits::pct),
         Brain.Battery.voltage(volt),
         selector::alliance() == Alliance::Blue ? "blue" : "red");
  printf("# dist kp=%.3f ki=%.3f kd=%.3f | head kp=%.3f ki=%.3f kd=%.3f | "
         "turn kp=%.3f ki=%.3f kd=%.3f\n",
         distance_kp, distance_ki, distance_kd, heading_correction_kp,
         heading_correction_ki, heading_correction_kd, turn_kp, turn_ki,
         turn_kd);
  printf("# chase_power=%.2f min_output=%.1f wheel_in_per_rev=%.4f\n",
         chase_power, min_output, wheel_distance_in);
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
  if (!motion_log || !motion_active) return;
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
  if (exit) wait(150, msec);

  double h = getInertialHeading();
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

}  // namespace telemetry
