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
// Wall-reset gates
// ============================================================================

// resetPositionFront()/Back()/Left()/Right() no longer assume the robot is
// square to the wall -- they measure the beam's incidence angle and correct for
// it. What they cannot do is tell a wall from a robot parked in front of one,
// so everything below is a gate: a reading that fails any of them is discarded
// and the pose is left on odometry, which is the safe answer. Turn `motion_log`
// on and every rejection prints its reason and its numbers.

// Half-angle of the distance sensor's field of view, in degrees.
//
// This is the whole reason an angled reset works. A ToF sensor does not measure
// along its axis -- it lights a cone and reports the nearest strong return
// inside it. So when the beam is off-normal by less than the cone half-angle,
// the cone still contains the wall's nearest point and the reading IS the
// perpendicular distance; only past that does the reading start to stretch, as
// 1/cos(incidence - half_angle). The reset uses exactly that model.
//
// SET TO 0 to go back to the naive "reading lies along the axis" model
// (perpendicular = reading * cos(incidence)), which over-corrects at small
// angles and under-corrects at large ones.
//
// To measure yours: park square to a wall at a known distance, log the reading,
// then rotate in place in 5 degree steps. The angle at which the reading first
// starts climbing is your half-angle.
double wall_reset_cone_half_angle_deg = 12.5;

// Largest beam-to-wall-normal angle worth trusting, in degrees. Past roughly 40
// degrees a ToF return off a smooth field wall goes specular -- most of the
// light bounces away instead of back -- and what comes back is whatever the
// cone clipped, not the wall. The 1/cos stretch is also steep enough by then
// that a 2 degree inertial error is worth an inch of pose.
double wall_reset_max_incidence_deg = 40.0;

// Reject a reset that would move the pose more than this many inches, because
// at that size the likely explanation is that the beam found a robot, a goal or
// a stack of blocks rather than the wall. Raise it for a seeding reset at the
// start of a routine where the pose really can be that wrong; 0 disables.
double wall_reset_max_correction_in = 8.0;

// Readings to take and median together, and how far apart they may spread
// before the set is thrown out. The median kills a single dropout; the spread
// check catches the robot still rocking on its wheels after a move.
int    wall_reset_samples = 5;
double wall_reset_max_spread_in = 1.0;

// How far the beam has to land from the end of a wall, in inches. At an angle
// the beam walks a long way sideways, and near a corner it can slip past the
// wall entirely and range on the adjoining one -- which reads plausible and is
// completely wrong. The reset ray-casts the beam and refuses the shot if it
// lands inside this margin of a corner.
double wall_reset_corner_margin_in = 4.0;

// Motion gates. The reading, the heading and the pose are sampled over a few
// milliseconds; while the robot is moving they describe three different
// instants, and the reset silently inherits the difference. Set either to 0 to
// disable that gate if you need to snap on the roll.
double wall_reset_max_speed_in_s = 3.0;
double wall_reset_max_omega_deg_s = 20.0;

// How long to WAIT for those gates to come good before giving up, in ms. Resets
// are almost always called the instant a move ends, and the velocity estimate
// is filtered with a ~28 ms time constant (vel_filter_alpha), so it trails the
// robot's real stop by a few ticks. Without this a perfectly good reset gets
// thrown out for motion that already finished. Costs nothing when the robot is
// already still. 0 disables the wait, and the gates then fire immediately.
double wall_reset_settle_msec = 150;

// Minimum objectRawSize() a reading must have to be believed, 0 to disable.
// Signal strength falls off with both distance and angle, so this is the one
// gate that catches "the wall is there but the return was too weak to trust".
double wall_reset_min_signal = 0;

// Longest range worth believing, in inches. A V5 distance sensor is specified
// to about 78 in and reports ~9999 mm when it has lost its target.
double wall_reset_max_range_in = 100.0;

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
// Path following: velocity, feedforward, profile, Ramsete
// ============================================================================

// Smoothing on the odometry-derived chassis velocity. This is a first-order
// IIR run at ~100 Hz, so 0.30 is a time constant of about 28 ms. The thing it
// is filtering is not encoder quantization (which is negligible here) but loop
// jitter -- see the comment on updateVelocity() in motor-control.cpp. Above
// ~0.5 there is no filtering left; below ~0.15 the lag starts showing up as a
// kA fit that is too large.
double vel_filter_alpha = 0.30;

// ----- Drivetrain feedforward -----
//
// The model is  V = kS*sign(v) + kV*v + kA*a  : a constant to break static
// friction, a term proportional to speed, and a term proportional to
// acceleration. Together they predict the volts a motion needs instead of
// waiting for error to build up and reacting to it, which is the whole reason
// the path follower can hold a speed the PID-only movements cannot.
//
// THESE ARE PLACEHOLDERS, computed from the gearing rather than measured. Run
// tuner::characterize() (Routine::TuneSysId with debug = true) and paste its
// output over them.
//
// Where they come from: the blue motors free-run at 600 rpm, which is
// 600/60 * 6.4795 = 64.8 in/s, but the geared-up green middle motors cap the
// drivetrain nearer 48 in/s, so kV ~= (12 - kS)/48 ~= 0.23. For kA, roughly
// 15 lb accelerating at 60 in/s^2 needs about 0.26 V across the drive, so
// 0.26/60 ~= 0.004.
double drive_kS = 1.0, drive_kV = 0.220, drive_kA = 0.0045;

// The same model for rotation. A tank drive SCRUBS its wheels when it turns,
// and that costs voltage the linear terms above do not predict -- which is why
// the turning feedforward is measured separately rather than derived from the
// linear one and the track width.
double drive_kS_ang = 1.5, drive_kV_ang = 1.35, drive_kA_ang = 0.070;

// Proportional gain on per-side wheel velocity error, in volts per (in/s).
// This is the follower's inner loop: it is what absorbs battery sag and the
// green motors' speed knee, both of which make the feedforward optimistic.
// Raise it if the logged velocity sits consistently under the profile; lower
// it if the drive buzzes at a steady speed.
double drive_kP_vel = 0.15;

// ----- Motion profile limits -----
//
// The speed and acceleration path::build() is allowed to plan for. These are
// budget numbers, not capability numbers: leave headroom, because a profile the
// robot cannot actually achieve makes the follower fall behind its reference
// and every correction it then applies is chasing a phantom.
double path_max_vel = 40;        // in/s -- deliberately below the greens' knee
double path_max_accel = 55;      // in/s^2
double path_max_decel = 65;      // in/s^2 magnitude; brakes beat accelerates

// Lateral acceleration cap, in in/s^2. Limits speed through a curve so the
// robot does not slide out of it -- the same job chase_power does for
// boomerang. Lower it if paths drift wide on the tight corners.
double path_max_lat_accel = 90;

// Arc-length spacing of trajectory samples, in inches. Finer costs memory (the
// buffer holds 512 samples, so this sets the longest path that fits) and build
// time; coarser makes the acceleration passes step-shaped.
double path_resolution_in = 1.0;

// Speed the profile is allowed to still be carrying at the end of a path, in
// in/s. NOT ZERO, and this is not a preference: Ramsete's gain is
// k = 2*zeta*sqrt(w^2 + b*v^2), so at a dead stop the gain is zero and the
// controller has no authority at all -- it stops commanding anything and the
// robot parks wherever it happens to be. Finish paths with a little speed left
// and hand the last inch to a settling moveToPoint()/boomerang(), which are
// already good at it. See the note in path/ramsete.cpp.
double path_v_end = 4.0;

// ----- Ramsete -----
//
// NOTE THE UNITS ON b. In the control law b multiplies v^2 to produce something
// with the units of w^2, which makes b a reciprocal LENGTH SQUARED -- and this
// project is in INCHES while every published value is metric. The canonical
// b = 2.0 m^-2 is 2.0 / 39.3701^2 = 0.00129 in^-2. Pasting 2.0 straight in from
// a WPILib example makes the gain 1550 times too large.
//
// Bigger b converges onto the path harder (and rings if pushed); zeta is
// dimensionless damping, 0 < zeta < 1, and 0.7 is the standard value. Both are
// far less important than the feedforward above -- if paths are tracking badly,
// look at kV/kA first. tuner::sweepRamsete() searches them.
double ramsete_b = 0.0013;
double ramsete_zeta = 0.70;

// ----- Which follower -----
//
// LTV and Ramsete solve the same problem and plug into the same one line of
// path::follow(). LTV is the default because its knobs are tolerances in real
// units rather than a reciprocal length squared, which makes them both easier
// to reason about and searchable by tuner::autotune().
//
// This is the rollback switch. If LTV ever misbehaves at a competition, put
// Follower::Ramsete here and the b/zeta gains above are live again.
Follower path_follower = Follower::LTV;

// ----- LTV tolerances -----
//
// SAME UNITS TRAP AS ramsete_b, one layer up. These are Bryson's-rule
// tolerances, so they carry the units of the thing they bound, and this project
// is in INCHES while every WPILib example is in metres. The defaults below ARE
// WPILib's defaults, converted: 0.0625 m -> 2.46 in, 0.125 m -> 4.92 in,
// 1 m/s -> 39.4 in/s. Pasting 0.0625 in here asks for a sixteenth of an inch of
// along-track accuracy and produces a gain about forty times too hot.
//
// How to read them: each q is "an error this big is just barely acceptable",
// each r is "a correction this big is just barely acceptable to spend". The
// ratio is what sets the gain, so halving a q and halving the matching r leaves
// the robot driving exactly the same. SMALLER q = tighter tracking, hotter
// gain, more ringing. SMALLER r = stingier corrections, softer gain.
//
// Which way to move them, by symptom -- and run tuner::autotune() instead of
// guessing, it does this search on the field in about four minutes:
//
//   cuts corners / drifts wide on curves ..... lower ltv_q_y
//   oscillates side to side on a straight ... raise ltv_q_y, or raise ltv_r_w
//   ends the path pointing off-heading ...... lower ltv_q_theta
//   snakes / over-rotates .................... raise ltv_q_theta or ltv_r_w
//   runs behind schedule the whole path ..... fix kV/kA FIRST, then lower ltv_q_x
//   surges and lurches along the path ....... raise ltv_q_x
double ltv_q_x = 2.5;       // in
double ltv_q_y = 5.0;       // in
double ltv_q_theta = 2.0;   // rad
double ltv_r_v = 40.0;      // in/s
double ltv_r_w = 2.0;       // rad/s

// Discretization step of the gain solve. Match the follower's loop period --
// path::follow() waits 10 ms per tick. It is not sensitive: over 0.008 to 0.012
// the gains move about 1.5%, which is far below what the tolerances above are
// known to within, so there is no reason to chase the real loop jitter with it.
double ltv_dt = 0.01;       // s

// ----- Characterization test parameters -----
//
// Used only by tuner::characterize(). The ramp rates are deliberately slow: the
// point of a quasistatic test is that acceleration is negligible, so that the
// fit sees kS and kV cleanly with no kA contamination.
double sysid_quasi_ramp_v_s = 0.25;      // V/s, linear
double sysid_quasi_ramp_ang_v_s = 0.15;  // V/s, angular

// Voltage of the dynamic step tests, which is where the kA data comes from.
double sysid_step_volts = 6.0;

// Hard abort limits. The linear tests need a clear lane about 110 inches long;
// these stop the run before the robot reaches the far wall. sysid_min_wall_in
// is checked against the leading-edge distance sensor.
double sysid_max_travel_in = 90;
double sysid_min_wall_in = 20;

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
