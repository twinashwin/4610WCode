/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/stall.cpp                                                          */
/*                                                                            */
/*  The stall watchdog. Every motion primitive arms it with stallReset() and    */
/*  calls stallCheck() once per tick with the volts it just commanded.         */
/*                                                                            */
/*  A move that is commanding real voltage and not moving is not going to      */
/*  arrive, and every millisecond it spends discovering that is auton time     */
/*  spent pushing on a wall. This watches the POSE rather than motor current,  */
/*  because from the motors' side a robot pinned against a field wall, a robot */
/*  whose target is inside that wall, and a robot wedged on a goal all look    */
/*  the same -- and all three want the same answer, which is to give up and    */
/*  hand over to the next movement.                                           */
/*                                                                            */
/*  Rotation counts as moving. A point move that starts badly out of line      */
/*  spends its first stretch turning on the spot with almost no linear         */
/*  velocity, and that is the algorithm working, not a stall.                 */
/*                                                                            */
/*  Set stall_timeout_msec to 0 in config/tuning.cpp to switch this off. The   */
/*  thresholds it works against live there too.                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include <cmath>

static double stall_prev_x = 0, stall_prev_y = 0, stall_prev_h = 0,
              stall_prev_t = 0, stall_still_since = -1;

/*
 * stallReset
 * Arms the watchdog at the start of a movement.
 */
void stallReset() {
  stall_prev_x = x_pos;
  stall_prev_y = y_pos;
  stall_prev_h = getInertialHeading();
  stall_prev_t = Brain.timer(msec);
  stall_still_since = -1;
}

/*
 * stallCheck
 * Call once per control tick with the volts just commanded. Returns true when
 * the robot has been asked to move but has not, for stall_timeout_msec.
 */
bool stallCheck(double left_v, double right_v) {
  if (stall_timeout_msec <= 0) return false;
  double now = Brain.timer(msec);
  double dt = now - stall_prev_t;
  // Measure over a window rather than a single 10 ms tick: over one tick the
  // pose barely changes even at speed, and encoder quantization is most of it.
  if (dt < stall_window_msec) return false;

  double h = getInertialHeading();
  double vel = hypot(x_pos - stall_prev_x, y_pos - stall_prev_y) / (dt / 1000.0);
  double omega = fabs(h - stall_prev_h) / (dt / 1000.0);
  stall_prev_x = x_pos;
  stall_prev_y = y_pos;
  stall_prev_h = h;
  stall_prev_t = now;

  bool asking = fabs(left_v) > stall_min_volts || fabs(right_v) > stall_min_volts;
  if (asking && vel < stall_min_vel_in_s && omega < stall_min_omega_deg_s) {
    if (stall_still_since < 0) stall_still_since = now;
    return now - stall_still_since >= stall_timeout_msec;
  }
  stall_still_since = -1;
  return false;
}
