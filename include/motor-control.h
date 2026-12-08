#ifndef __MOTOR_CONTROL_H__
#define __MOTOR_CONTROL_H__

#include <string>
#include <cmath>

// --- Global Variables (snake_case) ---
extern bool is_turning;

extern double x_pos, y_pos;
extern double correct_angle;

// Filtered chassis velocity, produced by whichever track* odom loop is running.
//
// robot_vel_in_s is SIGNED along the robot's forward axis -- backing up reads
// negative -- not the unsigned speed the motion log's `vel` column shows.
// robot_omega_deg_s follows the project's compass convention: CLOCKWISE
// POSITIVE, matching getInertialHeading().
//
// Both are zeroed by setPos(), because a pose override makes the pre-override
// deltas meaningless and a feedforward acting on a stale velocity commands the
// wrong volts for a whole filter time constant.
extern double robot_vel_in_s;
extern double robot_omega_deg_s;

// Last volts commanded to each side, carried ACROSS motion calls -- that
// persistence is what lets an exit = false hand-off slew smoothly into the next
// move instead of restarting from zero. Any new motion that wants to chain has
// to read and write these the same way the built-in moves do.
extern double prev_left_output, prev_right_output;

// --- Function Declarations (lowerCamelCase) ---
void driveChassis(double left_power, double right_power);

double getInertialHeading();
double normalizeTarget(double angle);
// Same, but unwrapped so reaching it means turning `direction`: right =
// clockwise, left = counter-clockwise. Within turn_tolerance_deg of the target
// it takes the short way rather than spinning a full circle.
double normalizeTarget(double angle, vex::turnType direction);

// Without a direction the turn takes the shortest way round. With one --
// turnToAngle(270, right, 1000) -- it always turns that way, even past 180.
void turnToAngle(double turn_angle, double time_limit_msec, bool exit = true, double max_output = 12);
void turnToAngle(double turn_angle, vex::turnType direction, double time_limit_msec, bool exit = true, double max_output = 12);
// exit_radius on the moves below: stop this many inches short of the target
// instead of settling on it, so the next move can pick up mid-motion. 0 (the
// default) is exactly today's behaviour. On driveTo it is measured against the
// commanded distance; on the point moves it is a plain radius around the target.
void driveTo(double distance_in, double time_limit_msec, bool exit = true, double max_output = 12, double exit_radius = 0);
// Constant-radius arc to a field heading. center_radius is signed by which SIDE
// the circle's center is on (+ = the robot's right), not by which way the robot
// turns; dir is 1 forward, -1 backing around the same circle. See
// docs/curve-circle.md.
void curveCircle(double result_angle_deg, double center_radius, int dir, double time_limit_msec, bool exit = true, double max_output = 12);
// reverse_ratio (0-1): spin the OTHER side in reverse at this fraction of the
// driven side. 0 = it holds still (a normal swing, pivot on that side's
// wheels). Bigger = a tighter circle, so the robot shifts sideways less:
// sideways shift over 180 deg ~= track width * (1 - r) / (1 + r).
// 1 = spinning in place.
void swing(double swing_angle, vex::turnType drive_side, double drive_direction, double time_limit_msec, bool exit = true, double max_output = 12, double reverse_ratio = 0);

void stopChassis(vex::brakeType type = vex::brake);
void resetChassis();
double getLeftRotationDegree();
double getRightRotationDegree();
void correctHeading();
void setPos(double x, double y, double theta);
void trackNoOdomWheel();
void trackXYOdomWheel();
void trackXOdomWheel();
void trackYOdomWheel();
// exit = false chains, like turnToAngle(): ends the moment it faces the point,
// still turning, and hands off to the next move.
void turnToPoint(double x, double y, int dir, double time_limit_msec, bool exit = true, double max_output = 12);
// swing() until facing (x, y): drive_side moves, the other side holds, and the
// robot takes the short way round. dir is 1 front toward the point, -1 back.
void swingToPoint(double x, double y, int dir, vex::turnType drive_side, double time_limit_msec, bool exit = true, double max_output = 12);
// slow_dist / slow_output: inside slow_dist inches of the target the cap is
// slow_output volts, for arriving at something gently. 0 = no slow zone.
void moveToPoint(double x, double y, int dir, double time_limit_msec, bool exit = true, double max_output = 12, bool overturn = false, double exit_radius = 0, double slow_dist = 0, double slow_output = 4);
void boomerang(double x, double y, int dir, double a, double dlead, double time_limit_msec, bool exit = true, double max_output = 12, bool overturn = false, double slow_dist = 0, double slow_output = 4, double exit_radius = 0);

// Output shaping, shared with anything that drives the chassis directly.
// scaleToMin raises both sides until the larger reaches min_output; scaleToMax
// scales both down until the larger fits max_output. Both preserve the
// difference between the sides, which is the steering.
void scaleToMin(double& left_output, double& right_output, double min_output);
void scaleToMax(double& left_output, double& right_output, double max_output);

// Stall watchdog. stallReset() arms it at the start of a movement; stallCheck()
// is called once per tick with the volts just commanded and returns true once
// the robot has been asked to move but has not for stall_timeout_msec.
void stallReset();
bool stallCheck(double left_v, double right_v);

// One-shot early exit for the NEXT driving move -- driveTo, moveToPoint,
// boomerang or path::follow. That move calls `cond` once per tick and ends,
// logged as "stop_when", the first tick it returns true; exit decides whether
// it then stops or chains, as for any other exit. Only that one move uses it,
// whether it fires or not. Turns and curveCircle neither check it nor use it
// up. nullptr cancels one no move has taken yet.
void stopNextMoveWhen(bool (*cond)());

// One-shot callback for the END of the NEXT driving move -- the same four, the
// same "next": it runs once, on the move's thread, after the move has ended
// (settled if exit is true, at the hand-off if it chains), whatever ended it.
// Turns and curveCircle do not use it up. Independent of stopNextMoveWhen(),
// so a move can carry both. nullptr cancels one no move has taken yet.
// claw::score() is built on this.
void afterNextMove(void (*fn)());

// Wall resets. Each snaps ONE axis of the pose off the field wall its sensor is
// looking at -- X or Y, never both, and never the heading.
//
// The robot does NOT have to be square to the wall: the reset ray-casts the
// beam to find the wall it actually reaches, corrects the range for the beam's
// incidence angle using the sensor's cone half-angle, and refuses the reading
// outright when the geometry cannot vouch for it (too steep, too near a corner,
// too noisy, moving, or implying a jump big enough that the beam more likely
// found a robot than a wall). The gates live in tuning.cpp; turn on motion_log
// and every rejection prints its reason and its numbers.
//
// Each returns true only if the pose was actually corrected, so a routine that
// depends on the snap can check rather than assume.
//
// s_x / s_y are the sensor's mounting position relative to robot center, in
// inches: X + = right, Y + = toward the front. sensor_angle_offset is which way
// it points relative to the robot's front (0 = front, 90 = right, 180 = back,
// 270 = left).
bool resetPositionWithSensor(vex::distance& sensor, double s_x, double s_y, double sensor_angle_offset, double half_field_in);
bool resetPositionFront();
bool resetPositionBack();
bool resetPositionLeft();
bool resetPositionRight();

#endif // __MOTOR_CONTROL_H__
