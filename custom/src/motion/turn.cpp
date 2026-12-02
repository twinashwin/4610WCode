/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/turn.cpp                                                           */
/*                                                                            */
/*  Everything that changes the robot's heading without trying to go anywhere: */
/*    turnToAngle()   turn in place to a field heading                        */
/*    swing()         turn around one side of the drive, the other held       */
/*    turnToPoint()   turn in place until facing a coordinate                 */
/*    swingToPoint()  swing about one side until facing a coordinate          */
/*    correctHeading() THREAD: hold correct_angle whenever nothing else owns   */
/*                    the chassis                                             */
/*                                                                            */
/*  Also the brain-screen heading graph these all draw, which is declared in   */
/*  motion/internal.h and used nowhere else.                                   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "pid.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "telemetry.h"
#include <cmath>

namespace motion {

// ============================================================================
// THE LIVE HEADING GRAPH
// ============================================================================

double graphBegin(double target_angle) {
  double scale = graph_span_px / fabs(target_angle);
  Brain.Screen.clearScreen(black);
  Brain.Screen.setPenColor(green);
  Brain.Screen.drawLine(0, fabs(target_angle) * scale, 600,
                        fabs(target_angle) * scale);
  Brain.Screen.setPenColor(red);
  return scale;
}

void graphTick(int index, double prev_heading, double current_heading,
               double scale) {
  // Throttled: the per-iteration screen write is the main source of loop-period
  // jitter, which perturbs the (dt-less) derivative term. Drawing less keeps the
  // turn D term steadier.
  if (index % graph_draw_stride != 0) return;
  Brain.Screen.drawLine(index * 3, fabs(prev_heading) * scale, (index + 1) * 3,
                        fabs(current_heading * scale));
}

}  // namespace motion

// ============================================================================
// TURN IN PLACE
// ============================================================================

/*
 * The turn itself, shared by both turnToAngle() overloads. turn_angle must
 * already be unwrapped against the inertial -- which way it was unwrapped is
 * which way the robot turns.
 */
static void turnToUnwrapped(double turn_angle, double time_limit_msec, bool exit, double max_output) {
  // Prepare for turn
  stopChassis(vex::brakeType::coast);
  is_turning = true;
  PID pid = PID(turn_kp, turn_ki, turn_kd);

  pid.setTarget(turn_angle);
  pid.setIntegralMax(turn_integral_max_volts);
  pid.setIntegralRange(turn_integral_range_deg);
  pid.setSmallBigErrorTolerance(turn_tolerance_deg,
                                turn_tolerance_deg * turn_big_tolerance_scale);
  pid.setSmallBigErrorDuration(turn_small_settle_msec, turn_big_settle_msec);
  pid.setSettleRate(turn_settle_rate_deg_s);

  double scale = motion::graphBegin(turn_angle);

  // PID loop for turning
  double start_time = Brain.timer(msec);
  double output, raw_output = 0;
  double current_heading = getInertialHeading();
  double previous_heading = 0;
  int index = 1;
  telemetry::motionBegin("turnToAngle", turn_angle, 0, turn_angle, false, 1, max_output, time_limit_msec);

  // Which way a CHAINED turn sweeps, off the LIVE heading rather than
  // correct_angle. turn_angle was normalized against the inertial a few lines
  // up, so `heading < target` is a well-defined "turn right"; correct_angle is
  // just where the previous movement claimed to finish and is not normalized
  // against anything. When the two disagreed -- a move that timed out short, or
  // a curveCircle that left correct_angle unwrapped past 360 -- this picked one
  // branch while the loop inside it tested the other condition, and the loop
  // exited on its first iteration having commanded nothing.
  bool sweeping_right = (getInertialHeading() < turn_angle);

  if(exit == false && sweeping_right) {
    // Turn right without stopping at end
    while (getInertialHeading() < turn_angle && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading); // PID update for heading
      raw_output = output;                  // pre-clamp, for the motion log
      motion::graphTick(index, previous_heading, current_heading, scale);
      index++;
      previous_heading = current_heading;
      // Floor the MAGNITUDE, then clamp symmetrically. Both halves matter, and
      // the old form got both wrong: `if (output < min_output) output =
      // min_output` raised a NEGATIVE output all the way up to +min_output, and
      // having done so made the -max_output arm below unreachable. Same defect
      // swing() carried until it was rewritten -- see the clamp note there.
      if(output > 0 && output < min_output) output = min_output;
      else if(output < 0 && output > -min_output) output = -min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;
      telemetry::motionTick(turn_angle - current_heading, raw_output, turn_angle, 0, output, -output);
      driveChassis(output, -output);
      wait(motion_tick_msec, msec);
    }
  } else if(exit == false) {
    // Turn left without stopping at end.
    //
    // SAME SIGN CONVENTION AS EVERY OTHER BRANCH: driveChassis(output, -output),
    // with the PID's own negative output producing the counter-clockwise turn.
    // This used to drive (-output, output) and treat `output` as an unsigned
    // magnitude -- which only worked because the broken clamp above it forced
    // every output positive. Fixing the clamp on its own would have left this
    // branch driving the robot away from its target until the time limit, so
    // the two had to be fixed together.
    while (getInertialHeading() > turn_angle && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);
      raw_output = output;  // pre-clamp, for the motion log
      motion::graphTick(index, previous_heading, current_heading, scale);
      index++;
      previous_heading = current_heading;
      if(output > 0 && output < min_output) output = min_output;
      else if(output < 0 && output > -min_output) output = -min_output;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;
      telemetry::motionTick(turn_angle - current_heading, raw_output, turn_angle, 0, output, -output);
      driveChassis(output, -output);
      wait(motion_tick_msec, msec);
    }
  } else {
    // Standard PID turn
    while (!pid.targetArrived() && Brain.timer(msec) - start_time <= time_limit_msec) {
      current_heading = getInertialHeading();
      output = pid.update(current_heading);
      raw_output = output;  // pre-clamp, for the motion log
      motion::graphTick(index, previous_heading, current_heading, scale);
      index++;
      previous_heading = current_heading;
      if(output > max_output) output = max_output;
      else if(output < -max_output) output = -max_output;
      telemetry::motionTick(turn_angle - current_heading, raw_output, turn_angle, 0, output, -output);
      driveChassis(output, -output);
      wait(motion_tick_msec, msec);
    }
  }
  if(exit) {
    stopChassis(vex::hold);
  }
  telemetry::motionEnd(pid.targetArrived() ? "arrived" : "timeout_or_swept", exit);
  correct_angle = turn_angle;
  is_turning = false;
}

/*
 * Turns the robot to a specified angle using PID control, the shortest way.
 * - turn_angle: Target angle to turn to (in degrees).
 * - time_limit_msec: Maximum time allowed for the turn (in milliseconds).
 * - exit: If true, stops the robot at the end; if false, allows chaining.
 * - max_output: Maximum voltage output to motors.
 */
void turnToAngle(double turn_angle, double time_limit_msec, bool exit, double max_output) {
  turnToUnwrapped(normalizeTarget(turn_angle), time_limit_msec, exit, max_output);
}

/*
 * Same, but always turning `direction` -- right (clockwise) or left
 * (counter-clockwise) -- even when the other way is shorter.
 */
void turnToAngle(double turn_angle, vex::turnType direction, double time_limit_msec, bool exit, double max_output) {
  turnToUnwrapped(normalizeTarget(turn_angle, direction), time_limit_msec, exit, max_output);
}

// ============================================================================
// SWING TURN
// ============================================================================

/*
 * swing
 * Turns the robot around one side of the drive: the named side drives, the
 * other holds. The robot pivots about the held wheel rather than its own
 * center, so a swing covers ground as well as heading -- which is the point.
 *
 * - swing_angle: field heading to finish on, degrees.
 * - drive_side: which side of the drive MOVES. The other one holds.
 * - drive_direction: 1 drives that side forward, -1 drives it backward.
 * - time_limit_msec: give up after this long.
 * - exit: true settles on the target, false chains into the next movement.
 * - max_output: volts, the cap on the driven side.
 *
 * ONE LOOP, not eight. This function used to be four chained branches plus a
 * separate settling loop, and the two disagreed: the chained branch for
 * (right, forward) spun the right side with +output while the settling branch
 * spun it with -output for the same case, and the (left, reverse) chained
 * branch drove the LEFT side exactly as the (left, forward) branch did, which
 * cannot be right for the opposite direction. Which side moves and which way it
 * turns are two independent facts, so they are now two variables read once,
 * exactly as curveCircle() does it.
 */
void swing(double swing_angle, vex::turnType drive_side, double drive_direction, double time_limit_msec, bool exit, double max_output, double reverse_ratio) {
  stopChassis(vex::brakeType::coast); // Stop chassis before starting swing
  is_turning = true;                  // Set turning state
  PID pid = PID(turn_kp, turn_ki, turn_kd); // Initialize PID for turning

  swing_angle = normalizeTarget(swing_angle); // Normalize target angle
  pid.setTarget(swing_angle);                 // Set PID target
  pid.setIntegralMax(turn_integral_max_volts);
  pid.setIntegralRange(swing_integral_range_deg);
  pid.setSmallBigErrorTolerance(turn_tolerance_deg,
                                turn_tolerance_deg * turn_big_tolerance_scale);
  pid.setSmallBigErrorDuration(turn_small_settle_msec, turn_big_settle_msec);
  pid.setSettleRate(turn_settle_rate_deg_s);

  double scale = motion::graphBegin(swing_angle);

  bool drive_left = (drive_side == vex::turnType::left);

  // TWO DIFFERENT SIGNS, and conflating them is what was wrong with this
  // function. They are not the same number and they do not always agree.
  //
  // motor_sign -- how many volts a positive PID output means on the driven
  // side. The PID is positive when the heading must INCREASE (clockwise).
  // Driving the LEFT wheel forward pivots the robot about the right wheel and
  // turns it clockwise; driving the RIGHT wheel forward turns it the other way.
  // So this depends ONLY on which side is driven. drive_direction does not
  // enter into it -- if the caller wants to rotate the other way, the PID error
  // is already negative and the same mapping produces the right volts.
  double motor_sign = drive_left ? 1.0 : -1.0;

  // sweep_sign -- which way the heading actually travels, which a CHAINED swing
  // needs in order to know when it has gone far enough. Here drive_direction
  // does matter: driving the left side BACKWARD rotates the robot the opposite
  // way to driving it forward.
  double sweep_sign = motor_sign * (drive_direction >= 0 ? 1.0 : -1.0);

  double start_time = Brain.timer(msec);
  double output = 0, raw_output = 0;
  double current_heading = getInertialHeading();
  double previous_heading = 0;
  int index = 1;
  telemetry::motionBegin("swing", swing_angle, 0, swing_angle, false,
                         drive_direction >= 0 ? 1 : -1, max_output,
                         time_limit_msec);
  stallReset();
  const char* exit_reason = nullptr;

  while (Brain.timer(msec) - start_time <= time_limit_msec) {
    current_heading = getInertialHeading();

    // A chained swing hands over as soon as it has swept far enough; a settling
    // one waits for the PID to declare arrival.
    if (exit) {
      if (pid.targetArrived()) { exit_reason = "arrived"; break; }
    } else {
      bool swept = (sweep_sign > 0)
          ? (current_heading >= swing_angle - swing_chain_tolerance_deg)
          : (current_heading <= swing_angle + swing_chain_tolerance_deg);
      if (swept) { exit_reason = "swept"; break; }
    }

    output = pid.update(current_heading);
    raw_output = output;  // pre-clamp, for the motion log

    motion::graphTick(index, previous_heading, current_heading, scale);
    index++;
    previous_heading = current_heading;

    // Clamp. Symmetric, unlike the old per-branch clamp, which raised a
    // NEGATIVE output up to +min_output and in doing so made its own
    // -max_output arm unreachable.
    if (output > max_output) output = max_output;
    else if (output < -max_output) output = -max_output;

    double driven = output * motor_sign;
    // The other side: held still (normal swing), or spinning the opposite way
    // at reverse_ratio of the driven side (tighter circle).
    double other = -driven * reverse_ratio;
    if (drive_left) {
      left_chassis.spin(fwd, driven, volt);
      if (reverse_ratio > 0) right_chassis.spin(fwd, other, volt);
      else right_chassis.stop(hold);
      telemetry::motionTick(swing_angle - current_heading, raw_output,
                            swing_angle, 0, driven, reverse_ratio > 0 ? other : 0);
    } else {
      if (reverse_ratio > 0) left_chassis.spin(fwd, other, volt);
      else left_chassis.stop(hold);
      right_chassis.spin(fwd, driven, volt);
      telemetry::motionTick(swing_angle - current_heading, raw_output,
                            swing_angle, 0, reverse_ratio > 0 ? other : 0, driven);
    }

    if (stallCheck(drive_left ? driven : (reverse_ratio > 0 ? other : 0),
                   drive_left ? (reverse_ratio > 0 ? other : 0) : driven)) {
      exit_reason = "stalled";
      break;
    }
    wait(motion_tick_msec, msec);
  }
  if (!exit_reason) exit_reason = "timeout";

  if(exit == true) {
    stopChassis(vex::hold); // Stop chassis at end if required
  }
  telemetry::motionEnd(exit_reason, exit);
  correct_angle = swing_angle; // Update global heading
  is_turning = false;          // Reset turning state
}

// ============================================================================
// TURN TO FACE A POINT
// ============================================================================

/*
 * turnToPoint
 * Turns the robot to face a specific point in the field.
 * - x, y: Coordinates of the target point.
 * - direction: Direction to face the point (1 for forward, -1 for backward).
 * - time_limit_msec: Maximum time allowed for the turn (in milliseconds).
 * - exit: true (the default) settles on the heading and stops. false chains,
 *   the same way turnToAngle() does: it ends the moment the heading reaches
 *   the point, still turning, and hands straight off to the next move.
 * - max_output: volts, the cap on each side. Defaults to 12, which is what this
 *   function effectively ran at before it had the parameter -- it commanded the
 *   PID output raw, and at turn_kp = 0.4 a 180 degree error asks for 72 V. The
 *   motors saturated, but the loop did not know it: the log recorded volts the
 *   robot never received, and there was no way to ask for a gentler turn the way
 *   turnToAngle() and swing() allow.
 */
void turnToPoint(double x, double y, int direction, double time_limit_msec, bool exit, double max_output) {
  stopChassis(vex::brakeType::coast); // Stop chassis before turning
  is_turning = true;                  // Set turning state
  double add = 0;
  if(direction == -1) {
    add = 180; // Add 180 degrees if turning to face backward
  }
  // Calculate target angle using atan2 and normalize
  double turn_angle = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
  PID pid = PID(turn_kp, turn_ki, turn_kd);

  pid.setTarget(turn_angle); // Set PID target
  pid.setIntegralMax(turn_integral_max_volts);
  pid.setIntegralRange(turn_integral_range_deg);
  pid.setSmallBigErrorTolerance(turn_tolerance_deg,
                                turn_tolerance_deg * turn_big_tolerance_scale);
  pid.setSmallBigErrorDuration(turn_point_small_settle_msec,
                               turn_point_big_settle_msec);
  pid.setSettleRate(turn_settle_rate_deg_s);

  double scale = motion::graphBegin(turn_angle);

  telemetry::turnPointBegin(x, y, direction, turn_angle, max_output, time_limit_msec);
  const char* exit_reason = nullptr;

  // Start the PID loop
  double start_time = Brain.timer(msec);
  double output, raw_output;
  double current_heading;
  double previous_heading = 0;
  int index = 1;
  stallReset();
  // Chained (exit = false): which way it is sweeping, fixed at the start. It
  // ends the first tick the heading reaches the (live) target.
  bool sweeping_right = getInertialHeading() < turn_angle;
  while (Brain.timer(msec) - start_time <= time_limit_msec) {
    // Continuously update target as robot moves
    double target = normalizeTarget(radToDeg(atan2(x - x_pos, y - y_pos)) + add);
    if (exit) {
      if (pid.targetArrived()) break;
    } else {
      double h = getInertialHeading();
      if (sweeping_right ? h >= target : h <= target) { exit_reason = "swept"; break; }
    }
    pid.setTarget(target);
    current_heading = getInertialHeading();
    output = pid.update(current_heading);
    raw_output = output;  // pre-clamp, for the motion log

    motion::graphTick(index, previous_heading, current_heading, scale);
    index++;
    previous_heading = current_heading;

    // Chained: floor the magnitude so it never crawls into the hand-off.
    if (!exit) {
      if (output > 0 && output < min_output) output = min_output;
      else if (output < 0 && output > -min_output) output = -min_output;
    }
    // Symmetric clamp, as turnToAngle's settling branch and swing() both do.
    if(output > max_output) output = max_output;
    else if(output < -max_output) output = -max_output;

    telemetry::turnPointTick(target, current_heading, pid.getErrorRate(),
                             pid.getProportional(), pid.getIntegral(),
                             pid.getDerivative(), raw_output, output);
    driveChassis(output, -output); // Apply output to chassis
    // Rotation counts as moving, so a turn that is turning cannot trip this --
    // it fires only when the robot is commanding volts and going nowhere, which
    // here means something is against it. Every other primitive has had this;
    // this one was burning its whole time limit pushing instead.
    if(stallCheck(output, -output)) { exit_reason = "stalled"; break; }
    wait(motion_tick_msec, msec);
  }
  if (!exit_reason) exit_reason = pid.targetArrived() ? "arrived" : "timeout";
  if (exit) stopChassis(vex::hold); // Stop at end (chained: keep turning into the next move)
  telemetry::turnPointEnd(exit_reason);  // before is_turning drops: see telemetry.h
  correct_angle = getInertialHeading(); // Update global heading
  is_turning = false;                   // Reset turning state
}

// ============================================================================
// SWING TO FACE A POINT
// ============================================================================

/*
 * The heading at which a robot pivoting about its held wheel ends up facing
 * (x, y), worked out from the pose right now.
 *
 * This is not the bearing from the robot's center. The center moves during a
 * swing, on a circle of radius r = distance_between_wheels / 2 around the held
 * wheel, so the robot's centerline is always a line r inches from that wheel.
 * Facing the point means that line passes through it, i.e. the centerline is
 * TANGENT to the circle of radius r around the pivot, drawn from the point.
 * With phi the bearing from the pivot to the point and D the distance, the
 * tangent sits a = asin(r / D) off phi, toward the held side when facing
 * forward and away from it when facing backward.
 *
 * The pivot is re-derived from the live pose every call. In ideal kinematics
 * it never moves, so this gives the same answer every tick. On omnis the held
 * side slides along its axle, so the pivot drifts, and re-deriving it is what
 * keeps the aim on the point anyway, as long as odometry sees the slide.
 *
 * Inside the circle (D <= r) no heading can face the point; a = 90 deg is the
 * nearest the centerline gets, so the ratio is clamped there.
 */
static double swingAimHeading(double x, double y, int dir, bool drive_left) {
  double r = distance_between_wheels / 2;
  double h = degToRad(getInertialHeading());
  // +1 when the held wheel is on the robot's right. The robot's right-hand
  // unit vector is (cos h, -sin h) in this compass frame.
  double held = drive_left ? 1.0 : -1.0;
  double pivot_x = x_pos + held * r * cos(h);
  double pivot_y = y_pos - held * r * sin(h);

  double dx = x - pivot_x, dy = y - pivot_y;
  double dist = hypot(dx, dy);
  double phi = radToDeg(atan2(dx, dy));
  double a = radToDeg(asin(dist > r ? r / dist : 1.0));

  if (dir == -1) return phi + 180 - held * a;
  return phi + held * a;
}

/*
 * swingToPoint
 * Swings -- one side driving, the other held, exactly as swing() -- until the
 * robot faces (x, y), with its front (dir 1) or its back (dir -1).
 *
 * - x, y: the point to face, field inches.
 * - dir: 1 faces it with the front, -1 with the back.
 * - drive_side: which side of the drive MOVES. The other one holds.
 * - time_limit_msec: give up after this long.
 * - exit: true settles on the target, false chains into the next movement.
 * - max_output: volts, the cap on the driven side.
 *
 * No drive_direction, unlike swing(): the robot takes the short way round to
 * the aim heading, and which way the driven side spins follows from that. The
 * pivot stays put whichever way it goes, so the finishing pose is the same.
 *
 * The target is live, as in turnToPoint(), so it settles on turnToPoint's
 * longer durations for the same reason. It is unwrapped against the previous
 * tick's target rather than re-normalized against the heading each tick: a
 * point that starts nearly 180 deg away would otherwise flip between +180 and
 * -180 on sensor noise and reverse the driven side.
 */
void swingToPoint(double x, double y, int dir, vex::turnType drive_side, double time_limit_msec, bool exit, double max_output) {
  stopChassis(vex::brakeType::coast);
  is_turning = true;

  bool drive_left = (drive_side == vex::turnType::left);
  // Same mapping as swing(): a positive PID output (heading must increase)
  // means the left side forward or the right side backward.
  double motor_sign = drive_left ? 1.0 : -1.0;

  double target = normalizeTarget(swingAimHeading(x, y, dir, drive_left));
  // Which way a CHAINED swing sweeps. Fixed at the start: the live target only
  // creeps, it does not change which side of the heading it is on.
  double sweep_sign = (target >= getInertialHeading()) ? 1.0 : -1.0;

  PID pid = PID(turn_kp, turn_ki, turn_kd);
  pid.setTarget(target);
  pid.setIntegralMax(turn_integral_max_volts);
  pid.setIntegralRange(swing_integral_range_deg);
  pid.setSmallBigErrorTolerance(turn_tolerance_deg,
                                turn_tolerance_deg * turn_big_tolerance_scale);
  pid.setSmallBigErrorDuration(turn_point_small_settle_msec,
                               turn_point_big_settle_msec);
  pid.setSettleRate(turn_settle_rate_deg_s);

  double scale = motion::graphBegin(target);

  double start_time = Brain.timer(msec);
  double output = 0, raw_output = 0;
  double current_heading = getInertialHeading();
  double previous_heading = 0;
  int index = 1;
  telemetry::motionBegin("swingToPoint", target, 0, target, false, dir,
                         max_output, time_limit_msec);
  stallReset();
  const char* exit_reason = nullptr;

  while (Brain.timer(msec) - start_time <= time_limit_msec) {
    double aim = swingAimHeading(x, y, dir, drive_left);
    while (aim - target > 180) aim -= 360;
    while (aim - target < -180) aim += 360;
    target = aim;
    pid.setTarget(target);

    current_heading = getInertialHeading();

    if (exit) {
      if (pid.targetArrived()) { exit_reason = "arrived"; break; }
    } else {
      bool swept = (sweep_sign > 0) ? (current_heading >= target)
                                    : (current_heading <= target);
      if (swept) { exit_reason = "swept"; break; }
    }

    output = pid.update(current_heading);
    raw_output = output;  // pre-clamp, for the motion log

    motion::graphTick(index, previous_heading, current_heading, scale);
    index++;
    previous_heading = current_heading;

    if (output > max_output) output = max_output;
    else if (output < -max_output) output = -max_output;

    double driven = output * motor_sign;
    if (drive_left) {
      left_chassis.spin(fwd, driven, volt);
      right_chassis.stop(hold);
      telemetry::motionTick(target - current_heading, raw_output, target, 0,
                            driven, 0);
    } else {
      left_chassis.stop(hold);
      right_chassis.spin(fwd, driven, volt);
      telemetry::motionTick(target - current_heading, raw_output, target, 0,
                            0, driven);
    }

    if (stallCheck(drive_left ? driven : 0, drive_left ? 0 : driven)) {
      exit_reason = "stalled";
      break;
    }
    wait(motion_tick_msec, msec);
  }
  if (!exit_reason) exit_reason = "timeout";

  if (exit) {
    stopChassis(vex::hold);
  }
  telemetry::motionEnd(exit_reason, exit);
  // The last live target: the heading that faces the point from where the
  // pivot actually ended up, which is what the heading hold should keep.
  correct_angle = target;
  is_turning = false;
}

// ============================================================================
// HEADING HOLD
// ============================================================================

/*
 * correctHeading
 * THREAD. Continuously adjusts the robot's heading to maintain correct_angle
 * whenever no movement owns the chassis (is_turning == false).
 *
 * Started by runAutonomous() when heading_correction is true, and returns --
 * ending the thread -- as soon as that flag goes false, which runDriver() does.
 */
void correctHeading() {
  double output = 0;
  PID pid = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

  pid.setTarget(correct_angle); // Set PID target to current heading
  // A FIXED range, in degrees of heading error. This used to be
  // fabs(correct_angle) / 2.5, which made the integral window depend on which
  // way the robot happened to be pointing -- and evaluated to 0 whenever
  // correct_angle was 0, which in this PID means "never zero the accumulator"
  // rather than "no integral". Harmless only because heading_correction_ki is
  // 0; it would have been an unbounded windup the moment it was not.
  pid.setIntegralRange(heading_hold_integral_range_deg);

  pid.setSmallBigErrorTolerance(0, 0);
  pid.setSmallBigErrorDuration(0, 0);
  pid.setSettleRate(0);
  pid.setArrive(false);

  // Continuously correct heading while enabled
  while(heading_correction) {
    // Within 180 deg of where the robot points, so the hold never takes the
    // long way round (a target of 0 with the robot at 357 = turn 3, not 357).
    pid.setTarget(normalizeTarget(correct_angle));
    if(is_turning == false) {
      output = pid.update(getInertialHeading());
      driveChassis(output, -output); // Apply correction to chassis
    }
    wait(motion_tick_msec, msec);
  }
}
