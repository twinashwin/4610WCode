/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/curve.cpp                                                          */
/*                                                                            */
/*  curveCircle() -- drive a constant-radius arc to a field heading.           */
/*                                                                            */
/*  See docs/curve-circle.md for the geometry and for how to pick a radius.    */
/*  Tuned by distance_kp/ki/kd (the arc length) and heading_correction_kp/ki/kd */
/*  (staying on the circle).                                                   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "pid.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "telemetry.h"
#include <cmath>

/*
 * curveCircle
 * Drives a constant-radius circular arc, ending on a given field heading.
 *
 * The robot traces a circle whose center sits `center_radius` inches off to one
 * side. Both sides of the drive run the whole way at a fixed ratio -- the inner
 * wheel travels the shorter arc -- with the inertial correcting heading against
 * where along the arc the robot ought to be pointing by now. The arc LENGTH is
 * what the distance PID closes on, measured off the outer wheel; the heading is
 * a correction laid on top, exactly as in driveTo.
 *
 * - result_angle_deg: field heading to finish on, degrees, 0 = +Y, clockwise
 *   positive. NOT wrapped to +/-180: the arc sweeps in the direction implied by
 *   center_radius and dir, so an arc past a half circle is simply a further
 *   target. Ask for more than one full circle by passing a delta over 360.
 *   Asking for the heading already held is a no-op, not a lap.
 * - center_radius: inches from the center of the circle to the center of the
 *   robot. THE SIGN IS WHICH SIDE THE CENTER IS ON, not which way the robot
 *   turns: positive = center to the robot's right, negative = to its left. A
 *   robot REVERSING around a center on its right turns left.
 *   Below distance_between_wheels / 2 the inner wheel counter-rotates; at 0
 *   this degenerates into a point turn.
 * - dir: 1 drives forward around the circle, -1 backs around it.
 * - time_limit_msec: give up after this long.
 * - exit: true settles and holds at the end; false chains into the next
 *   movement without stopping (see the min_output / slew notes in driveTo).
 * - max_output: volts, the cap on the faster (outer) side.
 */
void curveCircle(double result_angle_deg, double center_radius, int dir, double time_limit_msec, bool exit, double max_output) {
  stopChassis(vex::brakeType::coast);
  is_turning = true;
  dir = dir >= 0 ? 1 : -1;

  // --- Arc geometry, all of it fixed for the whole movement -----------------
  //
  // Which way the heading runs takes BOTH inputs: backing around a right-hand
  // circle turns the robot left.
  int turn_sign = (center_radius > 0 ? 1 : -1) * dir;
  double start_angle = correct_angle;
  double sweep = result_angle_deg - start_angle;

  // Asking for the heading already held is a no-op. This has to be checked
  // BEFORE the unwrap below, which would otherwise read a zero delta as "sweep
  // round to here the long way" and drive a complete lap. It is also what keeps
  // out_arc away from zero, which would divide into the heading feedforward and
  // hand the drive NaN volts.
  if (fabs(sweep) < curve_min_sweep_deg) {
    if (exit) {
      prev_left_output = 0;
      prev_right_output = 0;
      stopChassis(vex::hold);
    }
    correct_angle = result_angle_deg;
    is_turning = false;
    return;
  }

  // Unwrap into the commanded rotation direction rather than calling
  // normalizeTarget(), which clamps to +/-180 and would make every arc past a
  // half circle unreachable. A delta already over 360 is left alone -- that is
  // a caller explicitly asking for a multi-turn arc.
  if (fabs(sweep) <= 360.0) {
    sweep = fmod(sweep, 360.0);
    if (sweep * turn_sign <= 0) sweep += 360.0 * turn_sign;
  }

  // SIGNED inner radius. Taking fabs() here -- as this function used to -- is
  // wrong inside half a track width, where the inner wheel has to counter-
  // rotate to hold the circle: a positive ratio drives both sides the same way
  // and the robot leaves the arc. Working from the two radii rather than the
  // two arc lengths also keeps the ratio defined at any sweep.
  double out_radius = fabs(center_radius) + distance_between_wheels / 2;
  double in_radius = fabs(center_radius) - distance_between_wheels / 2;
  double ratio = in_radius / out_radius;  // in (-1, 1]
  double out_arc = out_radius * fabs(sweep) * M_PI / 180.0;

  // The outer wheel is the one on the far side from the circle's center,
  // whichever way round the robot is travelling.
  bool left_is_outer = center_radius > 0;
  double start_left = getLeftRotationDegree(), start_right = getRightRotationDegree();

  // --- Slew and chaining, same derivation as driveTo ------------------------
  double max_slew_fwd, max_slew_rev;
  bool min_speed;
  motion::resolveSlew(dir, exit, max_slew_fwd, max_slew_rev, min_speed);

  // --- PIDs, configured as driveTo's pair -----------------------------------
  PID pid_arc = PID(distance_kp, distance_ki, distance_kd);
  PID pid_turn = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  pid_arc.setTarget(out_arc);
  // Nonzero, because distance_ki is not zero and 0 here means NO integral.
  pid_arc.setIntegralMax(drive_integral_max_volts);
  pid_arc.setIntegralRange(drive_integral_range_in);
  pid_arc.setSmallBigErrorTolerance(curve_tolerance_in, curve_big_tolerance_in);
  pid_arc.setSmallBigErrorDuration(drive_small_settle_msec, drive_big_settle_msec);
  pid_arc.setSettleRate(drive_settle_rate_in_s);

  pid_turn.setTarget(normalizeTarget(start_angle));
  pid_turn.setIntegralMax(0);
  pid_turn.setIntegralRange(heading_integral_range_deg);
  pid_turn.setSmallBigErrorTolerance(0, 0);
  pid_turn.setSmallBigErrorDuration(0, 0);
  pid_turn.setSettleRate(0);
  pid_turn.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0;
  double outer_travel = 0, head_target = start_angle;
  const char* exit_reason = nullptr;  // set by whichever break fires
  stallReset();

  // Where a perfect arc would finish, so the log can report the miss the same
  // way it does for point moves. Headings are clockwise-positive off +Y, so the
  // robot's right-hand unit vector is (cos h, -sin h), and carrying the start
  // point round the center by the sweep is a clockwise rotation.
  double center_x = x_pos + center_radius * cos(degToRad(start_angle));
  double center_y = y_pos - center_radius * sin(degToRad(start_angle));
  double sweep_rad = degToRad(sweep);
  double end_x = center_x + (x_pos - center_x) * cos(sweep_rad) + (y_pos - center_y) * sin(sweep_rad);
  double end_y = center_y - (x_pos - center_x) * sin(sweep_rad) + (y_pos - center_y) * cos(sweep_rad);
  telemetry::motionBegin("curveCircle", end_x, end_y, start_angle + sweep, true,
                         dir, max_output, time_limit_msec);

  // Main control loop. One loop for all four cases: the only things that ever
  // differed between them were which encoder reads the outer wheel and which
  // test ends the movement, and both are now values rather than branches.
  while (Brain.timer(msec) - start_time <= time_limit_msec) {
    // SIGNED travel, flipped by dir so it counts up either way round. Taking
    // fabs() per side would let a pure rotation read as progress along the arc
    // -- see the longer note in driveTo.
    double outer_now = left_is_outer ? getLeftRotationDegree() - start_left
                                     : getRightRotationDegree() - start_right;
    outer_travel = (outer_now / 360.0) * wheel_distance_in * dir;

    // A chained arc hands over on distance, a settling one on PID arrival.
    if (exit ? pid_arc.targetArrived() : outer_travel >= out_arc) {
      exit_reason = exit ? "arrived" : "distance";
      break;
    }

    // Heading feedforward: how far round the circle the outer wheel says we
    // are, mapped onto the sweep. Clamped so a wheel that runs past the target
    // cannot drag the heading target past the end of the arc with it.
    double frac = fmin(fmax(outer_travel / out_arc, 0.0), 1.0);
    head_target = start_angle + frac * sweep;
    pid_turn.setTarget(normalizeTarget(head_target));

    double outer_output = pid_arc.update(outer_travel) * dir;
    double inner_output = outer_output * ratio;
    double logged_out = outer_output;  // what the arc PID asked for, pre-clamp
    left_output = left_is_outer ? outer_output : inner_output;
    right_output = left_is_outer ? inner_output : outer_output;

    correction_output = pid_turn.update(getInertialHeading());

    // Minimum Output Check. Only meaningful while both sides pull the same
    // way: inside half a track width the inner side is counter-rotating, and
    // scaleToMin() scaling one side off the other's sign would flip the outer
    // wheel round.
    if(min_speed && ratio > 0) {
      scaleToMin(left_output, right_output, min_output);
    }

    left_output += correction_output;
    right_output -= correction_output;

    // Max Output Check
    scaleToMax(left_output, right_output, max_output);

    // Max Acceleration/Deceleration Check
    motion::applySlew(left_output, right_output, max_slew_fwd, max_slew_rev);

    telemetry::motionTick(out_arc - outer_travel, logged_out, head_target,
                          correction_output, left_output, right_output);
    driveChassis(left_output, right_output);
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(motion_tick_msec, msec);
  }
  if(!exit_reason) exit_reason = "timeout";
  if(exit) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold);
  }
  telemetry::motionEnd(exit_reason, exit);
  // The commanded end heading, unnormalized -- as turnToAngle leaves it.
  // normalizeTarget() rewraps it against the inertial on next use.
  correct_angle = start_angle + sweep;
  is_turning = false;
}
