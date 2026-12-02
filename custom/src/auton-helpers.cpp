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
  if (!grab_lifted) {
    cascade::moveTo(grab_lift_in, 1000);
    grab_lifted = true;
  }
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

double swingDownTo(double target) {
  double h = getInertialHeading();
  double down = fmod(h - target, 360.0);
  if (down < 0) down += 360.0;
  if (down > 179.5) down = 179.5;
  return h - down;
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

void loaderReset(double min_ms, double fallback_x) {
  double t0 = Brain.timer(msec);
  resetPositionLeft();
  // The front sensor sometimes reads nothing usable as the load drops past it;
  // one more try 100 ms later usually gets the wall.
  if (!resetPositionFront()) {
    wait(100, msec);
    if (!resetPositionFront() && !std::isnan(fallback_x)) {
      printf("# loader reset: no front reading, assuming x = %.1f (was %.1f)\n",
             fallback_x, x_pos);
      setPos(fallback_x, y_pos, getInertialHeading());
    }
  }
  double left_ms = min_ms - (Brain.timer(msec) - t0);
  if (left_ms > 0) wait(left_ms, msec);
}

void goalBReset() {
  resetPositionBack();
  resetPositionRight();
}

}  // namespace autons
