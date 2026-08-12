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
//
// ki is small and deliberate: it only accumulates inside the last 3 inches (see
// setIntegralRange in motor-control.cpp) and can contribute at most 3 V, so its
// whole job is to break static friction at the end of a move. Without it a
// stopped robot with an inch of error is asked for 1.1 V and simply does not
// move -- logged doing exactly that on a driveTo(-1), which travelled 0.00".
double distance_kp = 1.1, distance_ki = 0.05, distance_kd = 8;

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

// How long a movement is allowed to command real voltage without the pose
// changing before it gives up and returns, in milliseconds. 0 disables it.
//
// This is not an accuracy setting, it is a time-budget one. A robot pushing on
// a field wall, or told to drive to a coordinate that is inside one, will sit
// there commanding volts until its time limit expires -- seconds of auton spent
// going nowhere. Rotating counts as moving, so a point move that starts badly
// out of line is not cut off while it turns to face its target.
//
// Below ~250 the normal hesitation as a heavy robot changes direction starts to
// look like a stall. Raise it if moves are being cut short while the robot is
// visibly still working.
double stall_timeout_msec = 350;

// Stream a CSV trace of every drive motion to the console, plus a summary line
// per move giving how far off the target it actually finished. This is the
// capture to take when a move is landing in the wrong place -- see the drive
// motion log section of telemetry.cpp for what the columns mean.
//
// TURN THIS OFF AT A COMPETITION. While it is on, every move that stops (i.e.
// exit = true) spends an extra 150 ms settling so the final error is measured
// after the robot has actually stopped rolling rather than mid-coast. That is
// 150 ms of auton time per move, and the printing itself costs loop time.
bool motion_log = false;

// ============================================================================
// Cascade lift PID gains
// ============================================================================

// Height PID for the cascade: error in inches (from the motor encoders, see
// cascade_in_per_rev below), output in volts.
//
// Tune with the TuneCascade routine on the selector:
//   1. Start with kd = 0, ki = 0. If the lift crawls or stops short, raise
//      cascade_kp ~50% per run; if it overshoots or oscillates, back off ~25%.
//      Goal: a fast approach with at most one small overshoot.
//   2. Add cascade_kd (start around 5x kp, step +5) until the overshoot damps
//      out. Jitter means the derivative is amplifying encoder quantization --
//      lower kd, or loosen the tolerances in cascade.cpp's pidTask().
//   3. Only if up-moves consistently settle short: try cascade_kf = 1.0 V
//      first, otherwise ki = 0.02-0.05. The lift holds its height with
//      stop(hold) after arrival, so a small steady-state error is not fatal.
double cascade_kp = 3.0, cascade_ki = 0.05, cascade_kd = 18;

// Constant gravity feedforward in volts, added to every PID output. Positive
// pushes the lift up. Compensates for the lift's weight so the PID does not
// have to build the whole holding voltage out of error.
double cascade_kf = 1.0;

// Height the lift gains per revolution of a cascade motor, IN LIDAR INCHES.
//
// The lidar is the reference for every height in this robot -- it is the scale
// the auton numbers were written against -- and the encoders only fill in where
// the lidar cannot see (below cascade_lidar_min_in, above cascade_lidar_max_in).
// For that handoff to be invisible the encoder has to speak the lidar's scale,
// so this is deliberately NOT the number a tape measure gives you.
//
// TO MEASURE IT: read "in/rev" off the debug screen. cascade.cpp computes it
// live from any stretch of travel inside the lidar's good band -- lidar inches
// travelled divided by motor revolutions turned -- and it does not depend on the
// value set here, so it stays honest even while this constant is wrong. Raise
// and lower the lift a few times through the middle of the range and copy what
// it settles on.
//
// MEASURED 1.47, off two clean stretches of a logged full-travel run: 1.441 on
// the way up (lidar 3.58->9.53 over 4.128 rev) and 1.502 on the way down (5.59
// ->1.06 over 3.015 rev). So the lidar's inches ARE tape inches to within a few
// percent -- the tape says 1.525 over the full travel.
//
// Both earlier figures were artifacts and are now explained: the "40.7 at the
// hard stop" comment was simply stale, and the 4.368 the live estimator once
// reported came from the beam's false target (see LIDAR_JUMP_IN in
// cascade.cpp), which made it divide a 20" jump by a fraction of a revolution.
// The estimator is only trustworthy now that those readings are rejected.
//
// FOR REFERENCE, what the mechanism says in TRUE inches: a 0.25" winch through
// 48:36 gearing gives pi * 0.25 * 48/36 = 1.047" of string per motor rev (or
// 0.589" if the motor gear is the 36), times the continuous routing's stage
// multiplier. The tape's 1.525 fits 2 stages on the 36:48 reduction with the
// spool's effective diameter grown to ~0.32" by wrapped layers. Useful as a
// sanity check on the mechanism; it does not set this constant.
//
// SIGN: must be POSITIVE. If raising the lift makes "Rev" go NEGATIVE, the
// motors' reported direction is flipped relative to what cascade.cpp assumes
// (up = spin(reverse)); fix the reverse flags on left_cascade / right_cascade
// in config/devices.cpp rather than papering over it with a negative number.
//
// NOT PERFECTLY LINEAR: a 0.25" core is small enough that wrap layers grow the
// effective spool diameter as string winds on, so the real travel per revolution
// near the top is larger than at the floor. This constant is the average, which
// is why the lidar re-anchoring the encoder on every pass through the good band
// matters -- it corrects the accumulated error rather than letting it ride.
double cascade_in_per_rev = 1.47;

// ----- The lidar's good band -----
//
// The window of lidar readings that are actually trustworthy, in lidar inches.
// Inside it the sensor anchors the height; outside it the encoders dead-reckon
// (see the fusion notes at the top of subsystems/cascade.cpp).

// Below this the reading saturates. MEASURED: with the lift on the floor the
// sensor reads 0.04" (1 mm) and stays there for the first ~0.7" of travel, then
// tracks smoothly all the way up. So there is no real bottom blind zone -- the
// old "~3 inches" figure came from the previous mechanism and was throwing away
// good readings. 1.0 keeps us off the saturated stretch and nothing more.
//
// Note the sensor reads ~1.3" LOW: it shows 0 when the lift is about 1.3" up.
// That is a constant offset, which the fusion absorbs; it is not a scale error.
double cascade_lidar_min_in = 1.0;

// Above this the lidar is ignored EVEN IF IT RETURNS A READING.
//
// MEASURED at 13, and the reason is not what we assumed. The beam does not lose
// the lift near full extension -- it never drops out at all (drops=0 across two
// full-travel captures). What happens at ~13.5" is that the cascade's own
// INTERMEDIATE STAGE rises into the beam path and the sensor starts ranging on
// that instead. Logged: between two points the lidar moved 4.97" while the
// encoder moved 8.6" of lift, a ratio of 0.58 -- half-speed, exactly what an
// intermediate stage of a continuously-rigged cascade does.
//
// So this is not a margin to be tuned generously. Above it the lidar is
// measuring a different object and is not wrong-by-a-bit, it is wrong-by-half.
// Raising it does not buy more coverage, it buys corrupted anchors.
double cascade_lidar_max_in = 13;

// ----- The bottom limit switch -----
//
// Is the bottom-of-travel limit switch actually wired up? FALSE until it is.
//
// This matters because an unwired switch reads "not pressed" forever, which is
// indistinguishable from "the lift is nowhere near the floor". Trusting it
// before it exists would leave descents with nothing to stop them but the
// raw-encoder backstop, i.e. about an inch of unspooling every time.
//
// So while this is false the lift keeps the sensor-based bottom it has now.
// Flip it to true once the switch is on the robot and the port in
// config/devices.cpp matches, and the limit switch becomes the only thing that
// decides -- no heights, no estimates, no drift.
bool cascade_limit_installed = true;

// (cascade_slack_amps lived here: a motor-current threshold below which the
// string was considered to be paying out slack rather than lowering the lift.
// Removed -- the current does not separate those two cases on this robot, so no
// threshold worked and it was never enabled. See the SLACK DETECTION note in
// subsystems/cascade.cpp.)

// Minimum objectRawSize() a reading must have to be believed, or 0 to disable.
//
// The sensor's own signal strength turns out to separate the real target from
// the intruding stage cleanly: across a full capture the real target read 47-62
// and every false reading read 3-23, with nothing in between. This is a second,
// independent check on top of the height band -- worth having because it keys
// on the reflection itself rather than on where we think the lift is, so it
// still works when the height estimate is the thing that has gone wrong.
//
// Readings that report size -1 (unknown, seen only within a couple of inches of
// the sensor) are NOT rejected: no false target has ever reported one.
double cascade_lidar_min_size = 35;

// Height (lidar inches) the claw is lowered to by cascade::dropToPin(). Measure
// it once: raise the lift until the claw sits on the pin and read "Lift" off the
// debug screen. Pass an argument to dropToPin() to override it for one call.
double cascade_pin_height_in = 3.0;

// ============================================================================
// Match-day defaults
// ============================================================================

// What runs if nobody taps a routine on the selector screen. Set this to
// whatever auton you would want by default at a competition.
Routine default_routine = Routine::AWP;

//Options:
/*
const Entry table[] = {
    {Routine::QualRight,    "Qual Right",   qualRight},
    {Routine::AWP,          "AWP",          awpAuto},
    {Routine::TopCup,       "Top Cup",      topCup},
    {Routine::BottomCup,    "Bottom Cup",   bottomCup},
    {Routine::OneEach,      "One Each",     oneEach},
    {Routine::Skills,       "Skills",       skills1},
    {Routine::TrackingTest, "Tracking",     trackingTest},
    {Routine::TuneDrive,    "Tune: Drive",  tuneDrive},
    {Routine::TuneTurn,     "Tune: Turn",   tuneTurn},
    {Routine::TuneCascade,  "Tune: Lift",   tuneCascade},
};

*/
//Routine default_routine = Routine::TuneCascade;

// Which alliance the color sorter assumes if nobody taps a side. Blue alliance
// keeps blue pieces; see colorsort::setAlliance().
Alliance default_alliance = Alliance::Blue;

// true  -> brain shows live telemetry, selector is skipped, defaults above are
//          used for the auton. Handy while testing.
// false -> brain shows the alliance + routine selector. USE THIS AT A
//          COMPETITION.
bool debug = false;
