/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/tuning.cpp                                                         */
/*                                                                            */
/*  Every tunable number in one place, with units and tuning notes. If a       */
/*  behavior needs adjusting, look here first -- you should not have to open   */
/*  an implementation file to tune the robot.                                  */
/*                                                                            */
/*  Declarations are in config/tuning.h, which also records which of these     */
/*  names the template library depends on.                                     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

// ============================================================================
// Robot geometry
// ============================================================================

// Distance between the middles of the left and right drive wheels, in inches.
// Used to convert a turn angle into wheel travel. If turns consistently
// overshoot or undershoot by a fixed percentage, measure this again.
double distance_between_wheels = 11.25;

// Inches of robot travel per one motor revolution:
//   (motor-to-wheel gear ratio) * (wheel diameter) * pi
// 36:48 gearing on a 2.75" wheel here. If driveTo(24) consistently travels a
// different distance, this is the number to correct.
double wheel_distance_in = (36.0 / 48.0) * 2.75 * M_PI;

// ============================================================================
// Drive PID gains
// ============================================================================

// Linear PID for driving straight. Error is in inches, output is in volts.
double distance_kp = 1.1, distance_ki = 0, distance_kd = 8;

// PID for turning in place. Error is in degrees, output is in volts.
double turn_kp = 0.4, turn_ki = 0.02, turn_kd = 2.13;

// PID that keeps the heading steady during a straight move, and holds heading
// while stationary when heading_correction is true.
double heading_correction_kp = 0.6, heading_correction_ki = 0,
       heading_correction_kd = 4;

// ============================================================================
// Tracking wheels
// ============================================================================

// Which unpowered tracking wheels are installed and should feed odometry.
// These pick which tracker thread chassis::startTracking() launches; with
// both false, odometry falls back to the drive encoders.
bool using_horizontal_tracker = true;
bool using_vertical_tracker = true;

// Tracker positions, in inches, from a top-down view of the robot facing
// straight up the field.
// Vertical distance from robot center to the horizontal tracker
// (positive = the wheel is behind center).
double horizontal_tracker_dist_from_center = 3;
// Horizontal distance from robot center to the vertical tracker
// (positive = the wheel is right of center).
double vertical_tracker_dist_from_center = 0;

// Tracking wheel diameters, in inches. Wrong values here scale odometry
// linearly -- if the pose drifts by a constant percentage over a long drive,
// measure these.
double horizontal_tracker_diameter = 2.059;
double vertical_tracker_diameter = 2.059;

// ============================================================================
// Distance-sensor mounting offsets
// ============================================================================

// Where each wall sensor sits relative to the center of the robot, in inches,
// used by resetPositionFront()/Back()/Left()/Right() to snap the odometry pose
// off a field wall. X: negative = left side, positive = right side.
// Y: positive = toward the front.
//
// Example: a sensor dead-center but 6.5" forward of robot center would be
//   offsetX = 0.0, offsetY = 6.5
//
// Set both offsets of any sensor you are not using to 0.

double front_sensor_offsetX = 6.5;
double front_sensor_offsetY = 3.6;

double left_sensor_offsetX = -6.5;
double left_sensor_offsetY = -3.75;

double right_sensor_offsetX = 6.5;
double right_sensor_offsetY = -3.75;

double back_sensor_offsetX = 5.25;
double back_sensor_offsetY = -4.75;

// ============================================================================
// Advanced motion tuning
// ============================================================================

// Actively hold heading when the robot is meant to be sitting still.
bool heading_correction = true;

// Set true for accuracy and smoothness, false for speed. True means less
// acceleration/deceleration because a direction change is expected at that end
// of the movement.
bool dir_change_start = true;
bool dir_change_end = true;

// Minimum output voltage sent to the motors while chaining movements, so the
// robot does not stall between two linked moves.
double min_output = 10;

// Maximum allowed change in output voltage per 10 ms tick. Lower = gentler
// starts and stops (less wheel slip), higher = more aggressive.
double max_slew_accel_fwd = 24;
double max_slew_decel_fwd = 24;
double max_slew_accel_rev = 24;
double max_slew_decel_rev = 24;

// Controls slipping during boomerang movements. Decrease if boomerang drifts
// and is inconsistent; increase for more speed through the curve.
double chase_power = 2;

// ============================================================================
// Cascade lift PID gains
// ============================================================================

// Height PID for the cascade: error in inches (from cascade_height_sensor),
// output in volts.
//
// Tune with the TuneCascade routine on the selector:
//   1. Start with kd = 0, ki = 0. If the lift crawls or stops short, raise
//      cascade_kp ~50% per run; if it overshoots or oscillates, back off ~25%.
//      Goal: a fast approach with at most one small overshoot.
//   2. Add cascade_kd (start around 5x kp, step +5) until the overshoot damps
//      out. Jitter means the derivative is amplifying distance-sensor noise --
//      lower kd, or loosen the tolerances in cascade.cpp's pidTask().
//   3. Only if up-moves consistently settle short: try cascade_kf = 1.0 V
//      first, otherwise ki = 0.02-0.05. The lift holds its height with
//      stop(hold) after arrival, so a small steady-state error is not fatal.
double cascade_kp = 3.0, cascade_ki = 0.05, cascade_kd = 18;

// Constant gravity feedforward in volts, added to every PID output. Positive
// pushes the lift up. Compensates for the lift's weight so the PID does not
// have to build the whole holding voltage out of error.
double cascade_kf = 1.0;

// ============================================================================
// Match-day defaults
// ============================================================================

// What runs if nobody taps a routine on the selector screen. Set this to
// whatever auton you would want by default at a competition.
Routine default_routine = Routine::AWP;

// Which alliance the color sorter assumes if nobody taps a side. Blue alliance
// keeps blue pieces; see colorsort::setAlliance().
Alliance default_alliance = Alliance::Blue;

// true  -> brain shows live telemetry, selector is skipped, defaults above are
//          used for the auton. Handy while testing.
// false -> brain shows the alliance + routine selector. USE THIS AT A
//          COMPETITION.
bool debug = true;
