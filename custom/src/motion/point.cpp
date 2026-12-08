/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/point.cpp                                                          */
/*                                                                            */
/*  The two odometry-driven movements, which go to a COORDINATE rather than a  */
/*  distance:                                                                  */
/*    moveToPoint()  drive to (x, y), arriving on whatever heading it takes    */
/*    boomerang()    drive to (x, y) AND arrive on a commanded heading, by     */
/*                   chasing a carrot point that slides onto the target        */
/*                                                                            */
/*  Both steer off x_pos/y_pos, so both are only as good as odometry is. If a  */
/*  point move lands somewhere odd, check the pose before the gains.           */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "pid.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "telemetry.h"
#include <cmath>

// How far outside moveToPoint()'s slow zone the cap starts coming down, inches.
static const double move_slow_blend_in = 3;

/*
 * moveToPoint
 * Moves the robot to a specific point in the field, adjusting heading as needed.
 * - x, y: Coordinates of the target point.
 * - dir: Direction to move in (1 for forward, -1 for backward).
 * - time_limit_msec: Maximum time allowed for the move (in milliseconds).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 * - overturn: If true, allows overturning for sharp turns.
 * - exit_radius: If > 0, stop as soon as the robot is within this many inches
 *   of the target, from ANY direction. 0 disables. Distinct from
 *   move_exit_tolerance_in, which shifts the perpendicular plane and so is an
 *   along-track offset that can only fire once the robot has driven far enough
 *   forward; this one is a plain radius.
 * - slow_dist, slow_output: a SLOW ZONE for arriving at something gently.
 *   Inside slow_dist inches of the target the cap is slow_output volts
 *   instead of max_output, blended in over the move_slow_blend_in inches
 *   before that so the command does not step. 0 disables. Unlike boomerang's
 *   pair this is a flat cap, not a ramp down to the target: the drive's speed
 *   trails its voltage by about 0.4 s, so the cap has to drop well before the
 *   target for the robot to have slowed by the time it gets there.
 */
void moveToPoint(double x, double y, int dir, double time_limit_msec, bool exit, double max_output, bool overturn, double exit_radius, double slow_dist, double slow_output) {
  stopChassis(vex::brakeType::coast); // Stop chassis before moving
  is_turning = true;                  // Set turning state
  int add = dir > 0 ? 0 : 180;

  double max_slew_fwd, max_slew_rev;
  bool min_speed;
  motion::resolveSlew(dir, exit, max_slew_fwd, max_slew_rev, min_speed);

  PID pid_distance = PID(distance_kp, distance_ki, point_distance_kd);
  PID pid_heading = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  // Set PID targets for distance and heading.
  //
  // The distance loop is driven at a FIXED target of zero, with the remaining
  // distance fed in as the measurement (negated, so the error keeps its old
  // sign). It used to run the other way round -- the distance in the target and
  // a literal 0 as the input -- which produced the same error but left the D
  // term dead, because pid.cpp differentiates the MEASUREMENT and the
  // measurement never changed. distance_kd was contributing exactly nothing.
  pid_distance.setTarget(0);
  // Integrate only inside the last few inches, and cap what it can contribute
  // to drive_integral_max_volts. 0 here would mean no integral at all.
  pid_distance.setIntegralMax(drive_integral_max_volts);
  pid_distance.setIntegralRange(drive_integral_range_in);
  pid_distance.setSmallBigErrorTolerance(drive_tolerance_in,
                                         drive_tolerance_in * drive_big_tolerance_scale);
  pid_distance.setSmallBigErrorDuration(drive_small_settle_msec, drive_big_settle_msec);
  pid_distance.setSettleRate(drive_settle_rate_in_s);

  pid_heading.setTarget(normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add));
  pid_heading.setIntegralMax(0);
  pid_heading.setIntegralRange(heading_integral_range_deg);
  pid_heading.setSmallBigErrorTolerance(0, 0);
  pid_heading.setSmallBigErrorDuration(0, 0);
  pid_heading.setSettleRate(0);
  pid_heading.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0;
  bool perpendicular_line = false, prev_perpendicular_line = true;

  double current_angle = 0, overturn_value = 0;
  double head_target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
  const char* exit_reason = nullptr;  // set by whichever break fires
  stallReset();
  motion::stopWhenBegin();
  telemetry::motionBegin("moveToPoint", x, y, head_target, true, dir, max_output, time_limit_msec);

  // Main PID loop for moving to point
  while ((!pid_distance.targetArrived()) && Brain.timer(msec) - start_time <= time_limit_msec) {
    // One hypot per tick instead of the five this loop used to take -- the pose
    // does not change inside an iteration, so they were all the same number.
    double dist_to_target = hypot(x - x_pos, y - y_pos);
    // Early hand-off, checked before anything else so a move already inside the
    // radius commands nothing at all.
    if(exit_radius > 0 && dist_to_target <= exit_radius) {
      exit_reason = "exit_radius";
      break;
    }
    // stopNextMoveWhen()'s condition, e.g. driveThroughGrab()'s closeOnCup().
    if(motion::stopWhenCheck()) {
      exit_reason = "stop_when";
      break;
    }
    // Continuously update targets as robot moves. Inside move_close_radius_in
    // the bearing to the target swings wildly (and is meaningless once the robot
    // is sitting on the point), so the heading target stops following it and
    // latches at the last good bearing.
    if(dist_to_target > move_close_radius_in) {
      head_target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
      pid_heading.setTarget(head_target);
    }
    current_angle = getInertialHeading();
    // Calculate drive output based on heading and distance. Target is a fixed
    // 0 (set before the loop) and the distance arrives as the measurement, so
    // error == dist_to_target as before but the derivative now sees the robot
    // actually closing on the point.
    left_output = pid_distance.update(-dist_to_target) * cos(degToRad(atan2(x - x_pos, y - y_pos) * 180 / M_PI + add - current_angle)) * dir;
    right_output = left_output;
    double logged_out = left_output;  // what the distance PID asked for, pre-clamp
    // Check if robot has crossed the perpendicular line to the target
    perpendicular_line = ((y_pos - y) * -cos(degToRad(normalizeTarget(current_angle + add))) <= (x_pos - x) * sin(degToRad(normalizeTarget(current_angle + add))) + move_exit_tolerance_in);
    // Only trusted near the target: far out, the robot's distance to the plane
    // is odometry noise and one wobble across it reads as an arrival. The
    // transition is still tracked every tick, so only the break is gated.
    if(perpendicular_line && !prev_perpendicular_line && dist_to_target < move_cross_check_radius_in) {
      exit_reason = "crossed_line";
      break;
    }
    prev_perpendicular_line = perpendicular_line;

    // Heading correction stays on all the way in, against the latched target
    // set above. Switching it off near the target would leave the last stretch
    // steered open-loop, and whatever heading error the robot carried into it
    // becomes lateral error at the point.
    correction_output = pid_heading.update(current_angle);

    // Minimum Output Check
    if(min_speed) {
      scaleToMin(left_output, right_output, min_output);
    }

    // The cap for this tick: max_output, or less inside the slow zone.
    double cap = max_output;
    if(slow_dist > 0 && slow_output < max_output &&
       dist_to_target < slow_dist + move_slow_blend_in) {
      double blend = (dist_to_target - slow_dist) / move_slow_blend_in;
      if(blend < 0) blend = 0;
      cap = slow_output + (max_output - slow_output) * blend;
    }

    // Overturn logic for sharp turns
    overturn_value = fabs(left_output) + fabs(correction_output) - cap;
    if(overturn_value > 0 && overturn) {
      if(left_output > 0) {
        left_output -= overturn_value;
      }
      else {
        left_output += overturn_value;
      }
    }
    right_output = left_output;
    left_output = left_output + correction_output;
    right_output = right_output - correction_output;

    // Max Output Check
    scaleToMax(left_output, right_output, cap);

    // Max Acceleration/Deceleration Check
    motion::applySlew(left_output, right_output, max_slew_fwd, max_slew_rev);

    telemetry::motionTick(dist_to_target, logged_out, head_target,
                          correction_output, left_output, right_output);
    driveChassis(left_output, right_output); // Apply output to chassis
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(motion_tick_msec, msec);
  }
  if(!exit_reason) exit_reason = pid_distance.targetArrived() ? "arrived" : "timeout";
  if(exit == true) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold); // Stop at end if required
  }
  telemetry::motionEnd(exit_reason, exit);
  motion::stopWhenEnd();
  correct_angle = getInertialHeading(); // Update global heading
  is_turning = false;                   // Reset turning state
}

/*
 * boomerang
 * Drives the robot in a boomerang-shaped path to a target point.
 * - x, y: Coordinates of the target point.
 * - a: Final angle of the robot to target (in degrees).
 * - dlead: How far to lead the target, as a FRACTION of the distance still to
 *   go -- the carrot sits hypotenuse*dlead behind the target, so it is
 *   dimensionless, not inches. Higher is curvier; don't set above 0.6.
 * - time_limit_msec: Maximum time allowed for the maneuver (in milliseconds).
 * - dir: Direction to move in (1 for forward, -1 for backward).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 * - overturn: If true, allows overturning for sharp turns.
 * - slow_dist: Distance from target (in inches) at which to start slowing down (0 disables).
 * - slow_output: Voltage cap when at the target; ramps linearly from max_output at slow_dist.
 * - exit_radius: If > 0, stop as soon as the robot is within this many inches
 *   of the target, from ANY direction. 0 disables. Independent of
 *   boom_arrive_radius_in, which is the final-heading phase's settling
 *   tolerance and only applies once that phase has been entered.
 */
void boomerang(double x, double y, int dir, double a, double dlead, double time_limit_msec, bool exit, double max_output, bool overturn, double slow_dist, double slow_output, double exit_radius) {
  stopChassis(vex::brakeType::coast); // Stop chassis before moving
  is_turning = true;                  // Set turning state
  int add = dir > 0 ? 0 : 180;

  double max_slew_fwd, max_slew_rev;
  bool min_speed;
  motion::resolveSlew(dir, exit, max_slew_fwd, max_slew_rev, min_speed);

  PID pid_distance = PID(distance_kp, distance_ki, point_distance_kd);
  PID pid_heading = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  // Fixed target of zero; the (signed) distance to the carrot is fed in as the
  // measurement each tick. See the longer note in moveToPoint -- carrying the
  // signal in the target instead left distance_kd inert, because pid.cpp
  // differentiates the measurement and the measurement was a constant 0.
  // Derivative-on-measurement is doubly right here: the carrot moves every
  // tick, and this way those steps never reach the D term.
  pid_distance.setTarget(0);
  pid_distance.setIntegralMax(drive_integral_max_volts);
  // Only integrate inside the last few inches -- see the note in driveTo.
  pid_distance.setIntegralRange(drive_integral_range_in);
  pid_distance.setSmallBigErrorTolerance(drive_tolerance_in,
                                         drive_tolerance_in * drive_big_tolerance_scale);
  pid_distance.setSmallBigErrorDuration(drive_small_settle_msec, drive_big_settle_msec);
  pid_distance.setSettleRate(drive_settle_rate_in_s);

  pid_heading.setTarget(normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos))));
  pid_heading.setIntegralMax(0);
  pid_heading.setIntegralRange(heading_integral_range_deg);
  pid_heading.setSmallBigErrorTolerance(0, 0);
  pid_heading.setSmallBigErrorDuration(0, 0);
  pid_heading.setSettleRate(0);
  pid_heading.setArrive(false);

  double start_time = Brain.timer(msec);
  double left_output = 0, right_output = 0, correction_output = 0, slip_speed = 0, overturn_value = 0;
  bool perpendicular_line = false, prev_perpendicular_line = true;
  double current_angle = 0, hypotenuse = 0, carrot_x = 0, carrot_y = 0;
  double head_target = 0;
  const char* exit_reason = nullptr;  // set by whichever break fires
  bool reached_target = false;        // did it actually get there
  stallReset();
  motion::stopWhenBegin();
  telemetry::motionBegin("boomerang", x, y, a, true, dir, max_output, time_limit_msec);

  // Main PID loop for boomerang path
  while ((!pid_distance.targetArrived()) && Brain.timer(msec) - start_time <= time_limit_msec) {
    hypotenuse = hypot(x_pos - x, y_pos - y); // Distance to target
    // Early hand-off, ungated -- unlike boom_arrive_radius_in this applies in
    // every heading phase.
    if(exit_radius > 0 && hypotenuse <= exit_radius) {
      exit_reason = "exit_radius";
      // Deliberately NOT reached_target. A move that stops 6 inches out
      // mid-curve is nowhere near heading `a`, and setting reached_target would
      // make the tail below write correct_angle = a -- handing the next driveTo
      // a heading the robot is tens of degrees away from.
      break;
    }
    // stopNextMoveWhen()'s condition. Not reached_target either, for the same
    // reason.
    if(motion::stopWhenCheck()) {
      exit_reason = "stop_when";
      break;
    }
    // Calculate carrot point for path leading
    carrot_x = x - hypotenuse * sin(degToRad(a + add)) * dlead;
    carrot_y = y - hypotenuse * cos(degToRad(a + add)) * dlead;
    double carrot_dist = hypot(carrot_x - x_pos, carrot_y - y_pos);
    double carrot_bearing = radToDeg(atan2(carrot_x - x_pos, carrot_y - y_pos));
    current_angle = getInertialHeading();
    // Calculate drive output based on carrot point. Target is a fixed 0, so the
    // error is the signed carrot distance exactly as before.
    left_output = pid_distance.update(-carrot_dist * dir) * cos(degToRad(carrot_bearing + add - current_angle));
    right_output = left_output;
    double logged_out = left_output;  // what the distance PID asked for, pre-clamp
    // Check if robot has crossed the perpendicular line to the target.
    // The line is measured along the direction of travel (a + add), not the
    // final heading, so it triggers on reverse moves too -- on those the robot
    // approaches the plane from the other side.
    perpendicular_line = ((y_pos - y) * -cos(degToRad(normalizeTarget(a + add))) <= (x_pos - x) * sin(degToRad(normalizeTarget(a + add))) + boom_exit_tolerance_in);
    // The crossing only means "I have passed the target" when the robot is
    // actually near it. Far out -- and especially when the approach runs nearly
    // parallel to the plane, which is exactly what happens when the robot has
    // to loop around onto its final heading -- its distance to that plane is a
    // fraction of an inch of odometry noise, and one wobble across reads as an
    // arrival. Logged doing that 13.65 inches out, 119 degrees off heading.
    //
    // The transition is still tracked every tick; only the break is gated, so
    // coming into range already past the plane cannot fire it spuriously.
    if(perpendicular_line && !prev_perpendicular_line && hypotenuse < boom_cross_check_radius_in) {
      exit_reason = "crossed_line";
      reached_target = true;
      break;
    }
    prev_perpendicular_line = perpendicular_line;

    // Minimum Output Check
    if(min_speed) {
      scaleToMin(left_output, right_output, min_output);
    }

    // Heading correction: a continuous blend from "aim at the carrot" to "hold
    // the final angle", weighted by how close the robot is to the target.
    //
    // This replaces three discrete sources (carrot bearing, then target
    // bearing inside 8 inches, then the raw final angle inside 6) which were
    // guarded by hysteresis and a derivative reset. Those guards softened the
    // step -- it was logged at 113 V of correction on one flip and 230 V on
    // another -- but the real cost was what the last source DID: pinning the
    // heading target to a constant `a` throws away the boomerang. Residual
    // heading error stops being turned into path curvature and gets handed to a
    // stationary heading loop instead, so the robot arrives at the point facing
    // the wrong way and then rotates on the spot to fix it. Worse, the cos()
    // factor above collapses toward zero as that rotation proceeds, so the
    // linear term vanishes while the correction does not, and the drive ends up
    // commanding +max/-max against itself until the time limit.
    //
    // The blend has no such phase. The two bearings converge on their own -- the
    // carrot sits hypotenuse*dlead behind the target along a+add, so as the
    // robot closes, the carrot bearing (+add) approaches `a` -- which means the
    // blend is continuous by construction and does less work the better the
    // curve was tracked.
    double blended_head = normalizeTarget(carrot_bearing + add);
    // 0 at boom_blend_start_in and beyond, 1 at the target. Squared so the
    // robot commits to the carrot for most of the approach and the handover
    // happens over the last few inches. `hypotenuse` is the distance to the
    // target, computed once at the top of the tick.
    double blend = 1.0 - hypotenuse / boom_blend_start_in;
    if(blend < 0) { blend = 0; }
    if(blend > 1) { blend = 1; }
    blend *= blend;
    if(blend > 0) {
      // Shortest way round. normalizeTarget() wraps against the inertial, which
      // is not the same thing as a signed delta between two angles.
      double head_delta = normalizeTarget(a) - blended_head;
      while(head_delta > 180) { head_delta -= 360; }
      while(head_delta < -180) { head_delta += 360; }
      blended_head += blend * head_delta;
    }
    head_target = blended_head;
    pid_heading.setTarget(head_target);
    correction_output = pid_heading.update(current_angle);
    // Ungated now. This used to fire only in the third heading phase, so a move
    // that never entered it could sit inside the radius and keep driving.
    if(exit && hypotenuse < boom_arrive_radius_in) {
      exit_reason = "arrive_radius";
      reached_target = true;
      break;
    }

    // Limit slip speed for smoother curves
    slip_speed = sqrt(chase_power * getRadius(x_pos, y_pos, carrot_x, carrot_y, current_angle) * 9.8);
    if(left_output > slip_speed) {
      left_output = slip_speed;
    } else if(left_output < -slip_speed) {
      left_output = -slip_speed;
    }

    // Ramp the voltage cap down from max_output to slow_output inside slow_dist
    double effective_max = max_output;
    if(slow_dist > 0 && hypotenuse < slow_dist) {
      effective_max = slow_output + (max_output - slow_output) * (hypotenuse / slow_dist);
    }

    // Overturn logic for sharp turns
    overturn_value = fabs(left_output) + fabs(correction_output) - effective_max;
    if(overturn_value > 0 && overturn) {
      if(left_output > 0) {
        left_output -= overturn_value;
      }
      else {
        left_output += overturn_value;
      }
    }
    right_output = left_output;
    left_output = left_output + correction_output;
    right_output = right_output - correction_output;

    // Max Output Check
    scaleToMax(left_output, right_output, effective_max);

    // Max Acceleration/Deceleration Check
    motion::applySlew(left_output, right_output, max_slew_fwd, max_slew_rev);

    telemetry::motionTick(carrot_dist * dir, logged_out, head_target,
                          correction_output, left_output, right_output);
    driveChassis(left_output, right_output); // Apply output to chassis
    if(stallCheck(left_output, right_output)) {
      exit_reason = "stalled";
      break;
    }
    wait(motion_tick_msec, msec);
  }
  if(!exit_reason) {
    reached_target = pid_distance.targetArrived();
    exit_reason = reached_target ? "arrived" : "timeout";
  }
  if(exit) {
    prev_left_output = 0;
    prev_right_output = 0;
    stopChassis(vex::hold); // Stop at end if required
  }
  telemetry::motionEnd(exit_reason, exit);
  motion::stopWhenEnd();
  // Only claim the commanded heading if the move actually got there. A move
  // that stalled or ran out of clock can be a long way off `a`, and leaving
  // correct_angle at a heading the robot is 110 degrees away from hands the
  // next driveTo a spin instead of a drive -- which is how a single failed
  // boomerang takes the rest of the routine with it.
  // normalizeTarget: `a` is a compass heading (0-360) but the inertial is a
  // running total (can read 357 or 717). Unwrapped, a = 0 with the robot at
  // 357 made the heading hold spin ~357 deg the long way -- on the goal,
  // dragging the stack (2026-11-27, delivery 4).
  correct_angle = reached_target ? normalizeTarget(a) : getInertialHeading();
  is_turning = false;     // Reset turning state
}
