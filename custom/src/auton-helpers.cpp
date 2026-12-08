/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  auton-helpers.cpp                                                         */
/*                                                                            */
/*  The routines' shared building blocks. See auton-helpers.h.                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "auton-helpers.h"
#include "subsystems/cascade.h"
#include "subsystems/claw.h"
#include "motion/internal.h"
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace autons {

// ============================================================================
// Drive-through grab
//
// The close is armed through stopNextMoveWhen(): closeOnCup() runs every tick
// of the drive, acts on the claw and the lift, and always returns false, so
// the drive itself is never cut short.
// ============================================================================

static double grab_early_in = 3.0;  // set per call by driveThroughGrab's early_in
static double grab_lift_in = 8.0;   // lift this high once the claw is shut, so
                                    // the cup doesn't drag on the ground

static double grab_end_x = 0, grab_end_y = 0;  // where the robot slows to a stop
static double grab_past_in = 0;                // how far past the cup that is
static bool grab_closed = false;   // claw told to close (intake) yet?
static volatile bool grab_lifted = false;  // lift started yet? (also read and
                                           // set by liftWhenShutWorker)

// Once the claw REPORTS shut, start the lift up (not blocking). Checking "not
// Closing" instead would lift at once: on the tick intake() is called the
// state still reads Open. Intaking = shut with the rollers running.
static void liftIfShut() {
  if (!grab_closed || grab_lifted) return;
  claw::State st = claw::state();
  if (st != claw::State::Intaking && st != claw::State::Closed) return;
  cascade::moveTo(grab_lift_in, 1000);
  grab_lifted = true;
  printf("# drive-through grab: claw shut, lifting to %.1f in @ (%.1f, %.1f)\n",
         grab_lift_in, x_pos, y_pos);
}

// The per-tick hook. The cup is grab_past_in before the stopping point, so
// the distance left dropping to grab_past_in (+ early_in) means the robot is
// level with it.
static bool closeOnCup() {
  if (!grab_closed) {
    bool at_cup = hypot(grab_end_x - x_pos, grab_end_y - y_pos) <= grab_past_in + grab_early_in;

    if (at_cup) {
      claw::intake();
      grab_closed = true;
      printf("# drive-through grab: intake @ (%.1f, %.1f)\n", x_pos, y_pos);
    }
  }
  liftIfShut();
  return false;
}

// Wait for the claw to REPORT shut, 800 ms at most.
static void waitForShut() {
  double t0 = Brain.timer(msec);
  while (Brain.timer(msec) - t0 < 800) {
    claw::State st = claw::state();
    if (st == claw::State::Intaking || st == claw::State::Closed) break;
    wait(10, msec);
  }
}

// Chained grabs: the same wait-then-lift as a stopping grab, on its own thread
// so the next move starts at once. `p` is cascade::commandCount() as the drive
// ended. If the lift has been commanded since -- the routine's own
// cascade::moveTo() after the turn -- that command wins and this does nothing.
static void liftWhenShutWorker(void* p) {
  int count_at_end = (int)(intptr_t)p;
  waitForShut();
  if (grab_lifted || cascade::commandCount() != count_at_end) return;
  cascade::moveTo(grab_lift_in, 1000);
  grab_lifted = true;
  printf("# drive-through grab: claw shut after the drive, lifting to %.1f in\n",
         grab_lift_in);
}

void driveThroughGrab(double cup_x, double cup_y, double past_in,
                      double max_volts, double time_limit_msec,
                      double early_in, bool exit) {
  grab_early_in = early_in;
  claw::open();
  double dx = cup_x - x_pos, dy = cup_y - y_pos;
  double dist = hypot(dx, dy);
  if (dist < 0.1) dist = 0.1;
  grab_end_x = cup_x + dx / dist * past_in;
  grab_end_y = cup_y + dy / dist * past_in;
  grab_past_in = past_in;
  grab_closed = false;
  grab_lifted = false;

  stopNextMoveWhen(closeOnCup);
  moveToPoint(grab_end_x, grab_end_y, 1, time_limit_msec, exit, max_volts);

  if (!grab_closed) {  // ran out of time before reaching the cup
    claw::intake();
    grab_closed = true;
    printf("# drive-through grab: move ended before the cup, intaking anyway\n");
  }
  if (!exit) {
    if (!grab_lifted) {
      new thread(liftWhenShutWorker, (void*)(intptr_t)cascade::commandCount());
    }
    return;
  }
  waitForShut();
  // ...and until the robot has stopped (300 ms cap). The claw usually takes
  // longer than the stop does, but when it is already shut the next turn
  // would start mid-skid, and a turn made while skidding at 40 in/s shifts
  // odometry by 1-2.5 in (2026-12-02).
  double t_stop = Brain.timer(msec);
  while (fabs(robot_vel_in_s) > 3 && Brain.timer(msec) - t_stop < 300) {
    wait(10, msec);
  }
  if (!grab_lifted) {
    cascade::moveTo(grab_lift_in, 1000);
    grab_lifted = true;
  }
}

// ============================================================================
// Driving onto something
// ============================================================================

static bool contact_moved = false;        // been above 5 in/s forward yet?
static double contact_still_since = -1;   // when it dropped under 2 in/s
static double contact_still_ms = 150;     // how long it has to stay there

// The per-tick condition for stopNextMoveWhen(). The drive often starts while
// the robot is still rolling backward out of a swing, so nothing counts until
// it has been above 5 in/s FORWARD. After that, stopped means not moving
// either way AND not turning: a robot that has touched the goal off its line
// stands still while it pivots onto the line, and ending the move there
// leaves it off to one side (delivery 6, 2026-12-02: 1.7 in right).
static bool stoppedAfterMoving() {
  if (!contact_moved) {
    if (robot_vel_in_s > 5) contact_moved = true;
    return false;
  }
  double now = Brain.timer(msec);
  if (fabs(robot_vel_in_s) < 2 && fabs(robot_omega_deg_s) < 10) {
    if (contact_still_since < 0) contact_still_since = now;
    return now - contact_still_since >= contact_still_ms;
  }
  contact_still_since = -1;
  return false;
}

void endNextMoveOnContact(double still_ms) {
  contact_moved = false;
  contact_still_since = -1;
  contact_still_ms = still_ms;
  stopNextMoveWhen(stoppedAfterMoving);
}

void waitUntilStill(double max_ms) {
  double t0 = Brain.timer(msec);
  while ((fabs(robot_vel_in_s) > 2 || fabs(robot_omega_deg_s) > 10) &&
         Brain.timer(msec) - t0 < max_ms) {
    wait(10, msec);
  }
}

void driveOntoGoal(double x, double y, double slow_in, double slow_volts,
                   double time_limit_msec) {
  endNextMoveOnContact();
  moveToPoint(x, y, 1, time_limit_msec, true, 12, false, 0, slow_in, slow_volts);
}

// How far past the goal's center the drive aims. The robot stops about 4 in
// short of the center, so this is about 13 in past where it stops: the
// distance loop asks for more than slow_volts all the way to the goal,
// whatever x has drifted to.
static const double goal_past_in = 9;

void driveOntoGoalCenter(double cx, double cy, double slow_in,
                         double slow_volts, double time_limit_msec) {
  double dx = cx - x_pos, dy = cy - y_pos;
  double d = hypot(dx, dy);
  if (d < 1) {  // already on the center: straight ahead
    double h = getInertialHeading() * M_PI / 180.0;
    dx = sin(h); dy = cos(h); d = 1;
  }
  endNextMoveOnContact(120);
  moveToPoint(cx + dx / d * goal_past_in, cy + dy / d * goal_past_in, 1,
              time_limit_msec, true, 12, false, 0, slow_in + goal_past_in,
              slow_volts);
}

// The loader drive aims at x = loader_past_x, about 9 in past where the robot
// stops in the loader (x about -60.5), and is capped at loader_slow_volts
// inside loader_slow_x, and at most loader_max_volts before that.
// 2026-12-06, user: slow everything into the loader "just a little bit"
// (were 12 V, 5 V from x = -55).
static const double loader_past_x = -69.5;
static const double loader_slow_x = -54;
static const double loader_slow_volts = 4.5;
static const double loader_max_volts = 10;

void driveIntoLoader(double y, double time_limit_msec) {
  endNextMoveOnContact(80);
  moveToPoint(loader_past_x, y, 1, time_limit_msec, true, loader_max_volts, false, 0,
              loader_slow_x - loader_past_x, loader_slow_volts);
}

void waitUntilSteady(double max_ms, double max_rate_deg_s) {
  double t0 = Brain.timer(msec), calm_since = -1, rate = 0;
  while (Brain.timer(msec) - t0 < max_ms) {
    rate = fmax(fabs(inertial_sensor.gyroRate(xaxis, dps)),
                fabs(inertial_sensor.gyroRate(yaxis, dps)));
    double now = Brain.timer(msec);
    if (rate < max_rate_deg_s) {
      if (calm_since < 0) calm_since = now;
      if (now - calm_since >= 40) return;
    } else {
      calm_since = -1;
    }
    wait(10, msec);
  }
  printf("# steady: still rocking %.0f deg/s after %.0f ms\n", rate, max_ms);
}

// Robot center to goal center with the robot stopped against a goal, its
// base in the front opening. 6.3 is from three SAWP runs on 2026-12-05: on
// delivery 2 the robot stood 6.2, 6.4 and 6.2 in from goal A's center by
// odometry, and with 4.8 here every reset moved it 1.4-1.8 in toward the goal.
// (4.8 came from skills' goal B drives.) If the "# goal reset" lines move the
// robot the same way every run, this number is off by about that much.
static const double goal_seat_in = 6.3;

bool resetOnGoal(double cx, double cy, double max_in) {
  waitUntilStill(200);
  double h = getInertialHeading() * M_PI / 180.0;
  double nx = cx - goal_seat_in * sin(h), ny = cy - goal_seat_in * cos(h);
  double dx = nx - x_pos, dy = ny - y_pos, moved = hypot(dx, dy);
  if (moved > max_in) {
    printf("# goal reset: SKIPPED, would move %.1f in from (%.1f, %.1f) -- not on "
           "the goal?\n", moved, x_pos, y_pos);
    return false;
  }
  printf("# goal reset: (%.1f, %.1f) -> (%.1f, %.1f), moved %.1f in\n", x_pos,
         y_pos, nx, ny, moved);
  motion::pose_fix_dx = dx;
  motion::pose_fix_dy = dy;
  motion::pose_fix_pending = true;
  double t0 = Brain.timer(msec);
  while (motion::pose_fix_pending && Brain.timer(msec) - t0 < 100) wait(5, msec);
  if (motion::pose_fix_pending) {
    x_pos += dx;
    y_pos += dy;
    motion::pose_fix_dx = 0;
    motion::pose_fix_dy = 0;
    motion::pose_fix_pending = false;
  }
  return true;
}

void useTrackerOffsets(bool skills_tuned) {
  static bool saved = false;
  static double measured_h = 0, measured_v = 0;
  if (!saved) {
    measured_h = horizontal_tracker_dist_from_center;
    measured_v = vertical_tracker_dist_from_center;
    saved = true;
  }
  horizontal_tracker_dist_from_center =
      skills_tuned ? skills_horizontal_tracker_dist_from_center : measured_h;
  vertical_tracker_dist_from_center =
      skills_tuned ? skills_vertical_tracker_dist_from_center : measured_v;
  printf("# tracker offsets: %s (horizontal %.4f, vertical %.4f)\n",
         skills_tuned ? "SKILLS (old)" : "measured",
         horizontal_tracker_dist_from_center, vertical_tracker_dist_from_center);
}

// How long past the lift's own time limit the push may run. The lift worker
// ends the move at its limit; this only covers that worker never answering.
static const double lower_push_grace_ms = 500;

void lowerLiftPushing(double height_in, double time_limit_msec,
                      double lift_volts, double push_volts) {
  double t0 = Brain.timer(msec);
  double x0 = x_pos, y0 = y_pos, lift0 = cascade::height();
  cascade::moveTo(height_in, time_limit_msec, lift_volts);
  int my_move = cascade::commandCount();
  while (cascade::isMoving() && cascade::commandCount() == my_move &&
         Brain.timer(msec) - t0 <= time_limit_msec + lower_push_grace_ms) {
    driveChassis(push_volts, push_volts);
    wait(10, msec);
  }
  prev_left_output = 0;
  prev_right_output = 0;
  stopChassis(vex::hold);
  double h = getInertialHeading() * M_PI / 180.0;
  double fwd_in = (x_pos - x0) * sin(h) + (y_pos - y0) * cos(h);
  printf("# lower pushing: lift %.1f -> %.1f in | %g V forward for %.0f ms | "
         "robot moved %+.1f in\n",
         lift0, cascade::height(), push_volts, Brain.timer(msec) - t0, fwd_in);
}

// ============================================================================
// Lift in the background
// ============================================================================

void zeroLiftInBackground() {
  cascade::zeroAtBottom();
}

// Each call gets its own copy of the numbers, and the thread object is never
// destroyed, so calls can overlap safely. (A few bytes per call.)
struct LiftDelayedArgs { double height, wait_ms, timeout_ms; };

static void moveLiftDelayedWorker(void* p) {
  LiftDelayedArgs* a = (LiftDelayedArgs*)p;
  wait(a->wait_ms, msec);
  cascade::moveTo(a->height, a->timeout_ms);
  delete a;
}

void moveLiftDelayed(double height, double wait_ms, double timeout_ms) {
  new thread(moveLiftDelayedWorker, new LiftDelayedArgs{height, wait_ms, timeout_ms});
}

// ============================================================================
// Headings and squaring up
// ============================================================================

// How far the heading is from `target`, -180..180 (+ = clockwise of it).
static double headingOff(double target) {
  double e = fmod(getInertialHeading() - target, 360.0);
  if (e > 180) e -= 360;
  if (e < -180) e += 360;
  return e;
}

double swingDownTo(double target) {
  double h = getInertialHeading();
  double down = fmod(h - target, 360.0);
  if (down < 0) down += 360.0;
  if (down > 179.5) down = 179.5;
  return h - down;
}

void swingDown(double target, vex::turnType side, double dir,
               double time_limit_msec, bool exit, double max_volts,
               double reverse_ratio) {
  double h = getInertialHeading();
  double down = fmod(h - target, 360.0);
  if (down < 0) down += 360.0;
  if (down <= 185 || down >= 240) {
    swing(swingDownTo(target), side, dir, time_limit_msec, exit, max_volts,
          reverse_ratio);
    return;
  }
  // Too far for one swing() (it would take the short way round), so two
  // chained halves, each turning the heading down.
  printf("# swingDown: %.0f deg, in two halves\n", down);
  // Each half gets the whole time limit: with half each, the first half of a
  // 205 deg swing ran out 42 deg short (2026-12-02, 23:33 build).
  swing(h - down / 2, side, dir, time_limit_msec, false, max_volts,
        reverse_ratio);
  swing(h - down, side, dir, time_limit_msec, exit, max_volts, reverse_ratio);
}

void swingDownBrake(double target, vex::turnType side, double dir,
                    double time_limit_msec, double max_volts,
                    double reverse_ratio) {
  swingDown(target, side, dir, time_limit_msec, false, max_volts,
            reverse_ratio);
  stopChassis(vex::hold);
  waitUntilStill(200);
}

void squareUp(double heading, double time_limit_msec, double min_error_deg,
              double max_volts) {
  double err = fmod(heading - getInertialHeading(), 360.0);
  if (err > 180) err -= 360;
  if (err < -180) err += 360;
  if (fabs(err) < min_error_deg) return;
  swing(heading, err > 0 ? left : right, 1, time_limit_msec, true, max_volts);
}

// ============================================================================
// Wall resets
// ============================================================================

bool resetLeftWhenStill(double max_ms) {
  double t0 = Brain.timer(msec);
  while (!resetPositionLeft()) {
    if (Brain.timer(msec) - t0 >= max_ms) return false;
    wait(60, msec);
  }
  return true;
}

// More than this far off square, a wall read is not taken at all. Every read
// taken 13-36 deg off on 2026-12-02 came with a pickup that had already
// failed, and several moved the pose by 2-7 in the wrong way.
static const double read_max_off_deg = 12;

// One log line per loader visit: the two raw readings, the angle, and whether
// that looks like a robot that is fully in: front read up to 10.5 in, left
// read 6-9.5 in, within 10 deg of 270. From the 2026-12-02 logs, the visits
// whose load was picked up read left 6.4-9.2 in and front 8.7-10.0 in (one
// loaded at 9.8 / 10.9), 0-7 deg off. A hint for reading the log afterwards;
// it changes nothing.
static void loaderReport() {
  double l = left_sensor.isObjectDetected() ? left_sensor.objectDistance(inches) : -1;
  double f = front_sensor.isObjectDetected() ? front_sensor.objectDistance(inches) : -1;
  double off = headingOff(270);
  bool in = f > 0 && f <= 10.5 && l >= 6.0 && l <= 9.5 && fabs(off) <= 10;
  printf("# loader: left %.1f front %.1f in, %+.0f deg | %s\n", l, f, off,
         in ? "in" : "NOT fully in");
}

void loaderReset(double min_ms) {
  double t0 = Brain.timer(msec);
  double off = headingOff(270);
  if (fabs(off) <= read_max_off_deg) {
    bool y_fixed = resetPositionLeft();
    resetPositionFront();
    // The left read comes first, while the robot may still be settling
    // against the loader. If it was rejected, take it again now: without it y
    // stays on odometry for another whole cycle (2026-12-02: rejected on
    // delivery 11, "turning, 28 deg/s", and delivery 12 reached the loader
    // 5.65 in off).
    if (!y_fixed) {
      printf("# loader reset: left read again\n");
      resetPositionLeft();
    }
  } else {
    printf("# loader reset: skipped, %+.0f deg off square\n", off);
  }
  loaderReport();
  double left_ms = min_ms - (Brain.timer(msec) - t0);
  if (left_ms > 0) wait(left_ms, msec);
}

void goalBReset() {
  double off = headingOff(90);
  if (fabs(off) > read_max_off_deg) {
    printf("# goal B reset: skipped, %+.0f deg off square\n", off);
    return;
  }
  resetPositionBack();
}

}  // namespace autons
