/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/tuning.h                                                           */
/*                                                                            */
/*  Every number you might want to change without reading any implementation: */
/*  robot geometry, PID gains, sensor mounting offsets, and the match-day      */
/*  defaults. Values are defined in config/tuning.cpp; each one is documented  */
/*  there with its units and which way to move it.                            */
/*                                                                            */
/*  Pulled in by config/devices.h, which is pulled in by include/vex.h, so     */
/*  these are visible everywhere without including anything.                   */
/*                                                                            */
/*  NAMING WARNING: everything from "Robot geometry" through "Advanced motion  */
/*  tuning" is read by the template library in src/motor-control.cpp. Those    */
/*  names -- including the odd mixed-case ones like front_sensor_offsetX --    */
/*  must not be renamed. The cascade gains and the match-day defaults at the   */
/*  bottom are ours alone.                                                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNING_H__
#define __TUNING_H__

#include "config/types.h"

// ============================================================================
// Robot geometry  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

extern double distance_between_wheels;  // in, left wheel center to right wheel center
extern double wheel_distance_in;        // in of travel per motor revolution

// ============================================================================
// Drive PID gains  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

extern double distance_kp, distance_ki, distance_kd;  // driving straight
extern double turn_kp, turn_ki, turn_kd;              // turning in place
extern double heading_correction_kp, heading_correction_ki,
    heading_correction_kd;                            // staying straight while driving

// ============================================================================
// Tracking wheels  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

extern bool using_horizontal_tracker;
extern bool using_vertical_tracker;
extern double horizontal_tracker_dist_from_center;  // in, + = behind center
extern double vertical_tracker_dist_from_center;    // in, + = right of center
extern double horizontal_tracker_diameter;          // in
extern double vertical_tracker_diameter;            // in

// ============================================================================
// Distance-sensor mounting offsets  -- LIBRARY-REFERENCED, DO NOT RENAME
// ============================================================================

// Where each wall sensor sits relative to the center of the robot, in inches.
// X: negative = left side, positive = right side.
// Y: positive = toward the front of the robot.
extern double front_sensor_offsetX, front_sensor_offsetY;
extern double left_sensor_offsetX, left_sensor_offsetY;
extern double right_sensor_offsetX, right_sensor_offsetY;
extern double back_sensor_offsetX, back_sensor_offsetY;

// ============================================================================
// Advanced motion tuning  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

extern bool heading_correction;  // hold heading while stationary
extern bool dir_change_start;    // expect a direction change at the start of a move
extern bool dir_change_end;      // expect a direction change at the end of a move
extern double min_output;        // V, floor while chaining movements
extern double max_slew_accel_fwd, max_slew_decel_fwd;  // V per 10 ms
extern double max_slew_accel_rev, max_slew_decel_rev;  // V per 10 ms
extern double chase_power;       // boomerang aggressiveness

// ============================================================================
// Cascade lift PID gains  (ours -- safe to rename)
// ============================================================================

extern double cascade_kp, cascade_ki, cascade_kd;
extern double cascade_kf;  // V, constant gravity feedforward (+ pushes up)

// ============================================================================
// Match-day defaults  (ours -- safe to rename)
// ============================================================================

// What runs / what color we sort for if nobody touches the selector screen.
extern Routine default_routine;
extern Alliance default_alliance;

// true  -> the brain shows live telemetry and the selector is skipped
//          (the defaults above are used for the auton).
// false -> the brain shows the alliance + routine selector. Use this at a
//          competition.
extern bool debug;

#endif // __TUNING_H__
