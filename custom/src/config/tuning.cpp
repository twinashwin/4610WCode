/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/tuning.cpp                                                         */
/*                                                                            */
/*  CONTENTS                                                                   */
/*    Robot geometry .................. track width, inches per revolution     */
/*    Drive PID gains ................. distance / turn / heading kp,ki,kd     */
/*    Tracking wheels ................. which are installed, and their sizes   */
/*    Distance-sensor offsets ......... where each wall sensor is mounted      */
/*    Field geometry .................. half the field, center to wall         */
/*    Wall-reset gates ................ what resetPosition*() will believe     */
/*    Advanced motion tuning .......... chaining, slew, stall timeout, logging */
/*    Motion loop and slew ............ tick period, the "no limit" sentinel   */
/*    Stall watchdog thresholds ....... what counts as asked-to-move, and stuck*/
/*    Turn PID envelope ............... what "arrived" means for a turn        */
/*    Drive PID envelope .............. what "arrived" means for a drive       */
/*    Point moves ..................... moveToPoint / boomerang radii          */
/*    Arc moves ....................... curveCircle tolerances                 */
/*    Odometry internals .............. velocity filter, epsilons, timeouts    */
/*    The live heading graph .......... the diagnostic trace turns draw        */
/*    Path following .................. feedforward, profile, Ramsete, LTV     */
/*    Cascade lift .................... the in/deg scale, the bottom, the band */
/*    Claw ............................ jaw and roller run times              */
/*    Driver control .................. stick scaling, poll rate, start pose   */
/*    Path follower internals ......... kS bands, battery comp, table solve    */
/*    Match-day defaults .............. what runs if nobody taps the selector  */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

// ============================================================================
// Robot geometry
// ============================================================================

// Distance between the middles of the left and right drive wheels, in inches.
// Used to convert a turn angle into wheel travel. If turns consistently
// overshoot or undershoot by a fixed percentage, measure this again.
double distance_between_wheels = 9.75;

// Inches of robot travel per one motor revolution:
//   (motor-to-wheel gear ratio) * (wheel diameter) * pi
// Blue 600 rpm motors geared 36:48 to 450 rpm at the wheel, on a 2.75" wheel.
// Every drive motor is on this gearing, so the group encoder average driveTo()
// reads is on a true inches scale. If driveTo(24) consistently travels a
// different distance, this is the number to correct.
double wheel_distance_in = (36.0 / 48.0) * 2.75 * M_PI;

// ============================================================================
// Drive PID gains
// ============================================================================

// Linear PID for driving straight. Error is in inches, output is in volts.
//
// ki is small and deliberate: it only accumulates inside the last 3 inches (see
// drive_integral_range_in below) and can contribute at most drive_integral_max_volts, so its
// whole job is to break static friction at the end of a move. Without it a
// stopped robot with an inch of error is asked for 1.1 V and simply does not
// move -- logged doing exactly that on a driveTo(-1), which travelled 0.00".
//
// REBUILD NOTE: these were tuned on the previous six-motor mixed-cartridge
// drive, whose group encoder read about 22% short of true inches, so a real
// inch of error used to reach this loop as 0.78 in. The rebuilt four-motor
// all-blue drive reports true inches and has less torque, so the effective
// stiffness and the plant have both changed. Re-run TunePidDrive.
double distance_kp = 1.1, distance_ki = 0.05, distance_kd = 8;

// Derivative for the POINT moves (moveToPoint, boomerang) only. driveTo and
// curveCircle keep distance_kd above.
//
// The split exists because those two point moves ran for a long time with NO
// derivative at all: they drove the distance PID with a constant 0 as the
// measurement and carried the signal in the target, and pid.cpp differentiates
// the measurement, so distance_kd = 8 evaluated to exactly zero volts there.
// driveTo and curveCircle pass a real measurement and always had a working D,
// which is what distance_kd = 8 was tuned against -- so dropping it to damp the
// point moves would have detuned the two functions that were already right.
//
// Start low and walk it up: this is the first time these moves have had any
// derivative, and 8 into a loop that has never seen one is a lunge in the other
// direction. Raise it until the approach stops overshooting the point, and stop
// before the last few inches get buzzy.
double point_distance_kd = 2;

// PID for turning in place. Error is in degrees, output is in volts.
//double turn_kp = 0.4, turn_ki = 0.02, turn_kd = 2.13;
// 2026-11-26: turn_kd 2.8755 -> 4.5 (hand-picked from the autotune trials:
// kd 2.88 overshot 24-27 deg, 3.88 -> 9 deg, 5.75 -> 1.4 deg but small turns
// stalled ~2 deg short). The autotune itself recommended nothing: its noise
// floor was ~60 on a score of ~114, mostly from the 45 deg turn.
double turn_kp = 0.8, turn_ki = 0.01, turn_kd = 4.5;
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
// straight up the field ("front" = the end positive drive volts drive toward).
// Vertical distance from robot center to the horizontal tracker
// (positive = the wheel is behind center).
//
// MEASURED 2026-12-05 by Tune: Odom (five turns each way at 6 V, on the
// tiles): horizontal 4.7220 and 4.7162, vertical -0.8410 and -1.0778. The
// values below are the averages. The vertical pair is 0.24 in apart, over the
// routine's 0.1 in warning line; the average is still the number to use.
// Until then these were 3.8775 and -0.6781, carried over with flipped signs
// from a 2026-11-16 measurement under the pods' old reversed flags. The
// horizontal one was 0.84 in short, which gave odometry a false sideways
// shift on every turn (about 1.2 in per 90 deg). EVERY POINT TUNED BEFORE
// 2026-12-05 WAS TUNED AROUND THAT ERROR.
double horizontal_tracker_dist_from_center = 4.7191;   // ~4.7" behind center
// Horizontal distance from robot center to the vertical tracker
// (positive = the wheel is right of center).
double vertical_tracker_dist_from_center = -0.9594;    // ~1.0" left of center

// SKILLS ONLY (2026-12-06, at a competition): skills and the "Skills B" slot
// were tuned on the old offsets above, so autons::run() switches odometry to
// these for those two routines and back to the measured ones for every other
// routine. Delete these (and the switch in run()) once skills is re-tuned on
// the measured offsets.
double skills_horizontal_tracker_dist_from_center = 3.8775;
double skills_vertical_tracker_dist_from_center = -0.6781;

// Tracking wheel diameters, in inches. Wrong values here scale odometry
// linearly -- if the pose drifts by a constant percentage over a long drive,
// measure these.
//
// Measured 2026-10-02: pushed 72 in along a straight edge on the tiles, the
// vertical tracker turned 11.39 rev, so 72 / (11.39 * pi) = 2.012. The
// horizontal wheel is the same wheel and takes the same value.
double horizontal_tracker_diameter = 2.012;
double vertical_tracker_diameter = 2.012;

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
// ONE NUMBER PER SENSOR CARRIES THE RESET: the one along its beam -- X for left
// and right, Y for front and back. Square to a wall, the robot's center is the
// reading plus that offset from the wall, so an error in it is the same error
// in the reset. The other number only matters when the robot is angled to the
// wall (an inch of it is ~0.2 in at 10 degrees). To measure the beam one: put
// the robot square to a wall, measure wall to robot center, read the sensor
// ("Dist" rows, DEVICES tab, in mm), and subtract.
//
// Set both offsets of any sensor you are not using to 0.

// Given by the user 2026-11-23, from the robot (probably the sensor BODY, not
// its face). The two numbers that carry a reset are the along-beam ones:
// left/right X and front/back Y.
//
// Front: 0.25 in forward, 3.5 in right. Back: 1.25 in back, 3.5 in left.
// A body position is short of the face the beam leaves from, so front and back
// Y may read the wall a little too far until measured the way left/right
// was (wall to center, minus the reading).
double front_sensor_offsetX = 3.5;
double front_sensor_offsetY = 0.25;

// Left and right: 0.875 in back of center, 3.5 in out. X is NOT the 3.5: it
// is the 4.4 measured 2026-11-16 -- square to a wall on the right, center 6.5 in
// from it, the right sensor read 2.1 in, so its face is 4.4 in right of
// center. The left is its mirror image.
double left_sensor_offsetX = -4.4;
double left_sensor_offsetY = -0.875;

double right_sensor_offsetX = 4.4;
double right_sensor_offsetY = -0.875;

double back_sensor_offsetX = -3.5;
double back_sensor_offsetY = -1.25;

// ============================================================================
// Field geometry
// ============================================================================

// Half the field, in inches: center to wall. Every wall reset measures against
// this, so if the pose comes out of a reset consistently offset along one axis,
// check this before the sensor offsets.
double field_half_size = 70.25;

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

// Master switch. false = every resetPosition*() call is skipped (logged as
// "pose reset skipped") and returns true, so callers that retry don't wait.
// skills() sets it false after its start read for a no-reset test run.
bool wall_resets_enabled = true;

// Minimum objectRawSize() a reading must have to be believed, 0 to disable.
// Signal strength falls off with both distance and angle, so this is the one
// gate that catches "the wall is there but the return was too weak to trust".
double wall_reset_min_signal = 0;

// Longest range worth believing, in inches. A V5 distance sensor is specified
// to about 78 in and reports ~9999 mm when it has lost its target.
double wall_reset_max_range_in = 100.0;

// Shortest range worth believing, in inches. A V5 distance sensor cannot
// measure under about 0.8 in (20 mm), and a blocked or confused one reports
// ~0. 2026-12-01: a front read of 0.04 in in the loader was accepted and put
// the robot 9.5 in off for the rest of the run.
double wall_reset_min_range_in = 3.0;

// ============================================================================
// Monte Carlo Localization  (motion/mcl.cpp -- skills runs only)
// ============================================================================

// A particle filter over (x, y) -- heading stays the IMU's problem. ~200
// guesses of the robot's position ride along with odometry; every update each
// wall sensor's reading is compared against what each guess predicts, good
// guesses multiply, bad ones die, and the live pose is nudged toward the
// survivors' average. Enabled only by mcl::setEnabled(true), which no routine
// calls at the moment -- the old skills1() was the only one that did.
//
// STACKS: the sensors sit below stack height, so a beam can find a stack of
// blocks instead of the wall. Every defense here leans on one physical fact --
// an obstruction can only ever SHORTEN a reading, never lengthen it -- plus
// "short beams have no room for a stack in them". Mid-field the filter simply
// coasts on odometry, which is the safe answer.

// Live particle count, clamped to MCL_MAX_PARTICLES (tuning.h). More particles
// = smoother estimate, more CPU. 200 costs about a millisecond per update.
int mcl_particles = 200;

// Filter period, ms. The distance sensors refresh at roughly 20-30 Hz, so
// running faster than this just re-weights the same stale reading and
// over-sharpens the cloud.
double mcl_update_msec = 40;

// ---- Motion (prediction) noise ----
// How much the cloud spreads to represent odometry drift: stddev in inches
// added per inch traveled, per degree turned, and per update regardless. Too
// small and the cloud collapses and stops listening to the sensors; too big
// and the estimate gets noisy.
double mcl_noise_per_in = 0.05;
double mcl_noise_per_deg = 0.02;
double mcl_noise_floor_in = 0.02;

// ---- Measurement model ----
// Range noise: stddev = mcl_sigma_in + mcl_sigma_slope * reading. Bigger sigma
// = the filter trusts a beam less.
double mcl_sigma_in = 1.0;
double mcl_sigma_slope = 0.02;

// Mixture floor, 0..1: the fraction of belief reserved for "this beam is
// garbage" so one corrupted reading cannot annihilate the truthful particles.
double mcl_outlier_floor = 0.08;

// Longest reading the filter will use, in inches. Deliberately far below the
// sensor's ~78 in spec (and wall_reset_max_range_in): a long beam crosses a lot
// of field, and a lot of field is stacks. Short beams near walls are where the
// corrections are trustworthy AND where they matter.
double mcl_max_range_in = 40.0;

// Beam/wall-normal angle past which a beam is skipped, and how far from a
// corner the beam must land -- same physics as the wall-reset gates above.
double mcl_max_incidence_deg = 40.0;
double mcl_corner_margin_in = 4.0;

// The asymmetric obstruction gate, in inches of disagreement between the
// measured and the expected perpendicular wall distance:
//   SHORTER than expected by more than mcl_gate_short_in -> something is in
//     the way (a stack, a goal, a robot). Reject hard. Must stay comfortably
//     above the drift the filter is meant to fix (an inch or three), because
//     an honest correction also reads "shorter or longer than expected".
//   LONGER than expected by more than mcl_gate_long_in -> physically odd
//     (nothing can ADD range) -- noise or a missed wall. Reject, loosely.
double mcl_gate_short_in = 8.0;
double mcl_gate_long_in = 15.0;

// ---- Resampling and recovery ----
// Resample when the effective sample size falls below this fraction of the
// count, and on each resample re-scatter this fraction of particles around the
// estimate with this stddev -- a cheap escape hatch if the cloud has collapsed
// on the wrong answer.
double mcl_resample_neff_frac = 0.5;
double mcl_inject_frac = 0.02;
double mcl_inject_spread_in = 8.0;

// The lost-cloud detector. When the robot's true position is outside the
// cloud entirely (it got shoved, or odometry glitched), every particle scores
// at the outlier floor on every beam and the filter has NO gradient back to
// the truth -- the weights are uniformly terrible, so nothing resamples and
// nothing moves. Simulation shows exactly this: a 6 in displacement is never
// recovered without help. The detector counts consecutive updates where the
// whole cloud sits at the floor and, after this many, re-seeds the cloud
// around the pose with mcl_inject_spread_in -- wide enough to cover the
// truth, and the next few updates collapse onto it. 8 updates at 40 ms is a
// third of a second: slow enough that one weird reading never triggers it.
int mcl_bad_updates_reseed = 8;

// ---- Correction into the live pose ----
// Per update the pose moves gain * (estimate - pose), capped at
// mcl_max_step_in. The defaults drag the pose at most 12.5 in/s and close a
// real offset in about a second -- fast enough to matter, slow enough that one
// bad update is invisible. SET mcl_gain TO 0 FOR SHADOW MODE: the filter runs
// and reports but never touches the pose. Validate in shadow mode first.
double mcl_gain = 0.2;
double mcl_max_step_in = 0.5;

// Cloud spread when (re)seeding, in inches of stddev.
double mcl_seed_spread_in = 2.0;

// A pose jump bigger than this in one update cannot be real motion (8 in in
// 40 ms is 200 in/s), so it must be a setPos() -- the filter re-seeds around
// the new pose instead of treating it as movement.
double mcl_reseed_jump_in = 8.0;

// CSV trace of every update to the console. Costs jitter; off for competition.
bool mcl_log = false;

// Capture the filter's RAW INPUTS to the SD card, for replaying the run on a
// laptop with different numbers in it. See motion/replay.h and tools/replay-mcl.py.
//
// This is the one to turn on when localization went wrong on the field and you
// want to know what WOULD have fixed it. mcl_log tells you the estimate
// wandered; this lets you re-run the same evidence at a different mcl_sigma_in
// and watch whether it still does. One capture of a skills run is a few hundred
// KB and about a minute of your time; re-driving the run to guess at a gain is
// the rest of the afternoon.
//
// No SD card means no capture and no cost. Off for competition anyway -- the
// flush lands on the MCL task, not on a control loop, but a match is not the
// place to find out that the card is full.
bool mcl_replay_log = false;

// ============================================================================
// Advanced motion tuning
// ============================================================================

// Actively hold heading when the robot is meant to be sitting still.
//
// This runs as a thread started by runAutonomous(), and it drives the chassis
// directly whenever no movement is in progress (is_turning == false) -- so it is
// live during every wait() and every cascade move in a routine, holding the
// robot on correct_angle instead of letting a knock push it off.
//
// It is deliberately NOT started in pre-auton: the robot sits on the field for
// minutes before a match, and a heading hold running through that would have it
// fighting the field setup. runDriver() sets this false, which ends the thread.
//
// NOTE: this was dead code until recently -- the function existed and this flag
// was documented, but nothing ever spawned the thread. If autons behave
// differently now than they used to, set this false to get the old behavior back.
bool heading_correction = true;

// How many degrees of heading error correctHeading()'s integral accumulates
// over. Only meaningful when heading_correction_ki is nonzero, which it is not
// today. Was a computed expression that could evaluate to 0, which this PID
// reads as "never reset the accumulator" -- see the note at the call site.
double heading_hold_integral_range_deg = 5;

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
// It no longer pauses the robot (the 150 ms settle after each move and turn
// was removed 2026-11-26), so the final error is measured the instant a move
// ends, mid-coast. The printing still costs loop time: consider turning it off
// at a competition.
bool motion_log = true;

// How much the motion log prints. false = COMPACT: one line per move (start
// time on the run clock, time used / limit, why it ended, from -> to, miss,
// speed at the start and end), about 150 characters a move, so a whole skills
// run fits in one paste. true = the full per-tick CSV as well -- turn it on
// to study ONE move's PID, not for a whole run: it is 50-100x the text, and
// the terminal drops characters at that rate.
bool motion_log_csv = false;

// ============================================================================
// Motion loop and slew
// ============================================================================

// The control-loop period every motion function and every odometry tracker
// waits, in ms. ~100 Hz. Changing it changes the effective derivative gain of
// every PID in the project -- they take their derivative on a per-tick
// difference with no dt -- so re-tune kd if you touch it.
double motion_tick_msec = 10;

// The value that means "do not slew-limit this end of the movement", in volts
// per tick. Anything at or above the 12 V motor ceiling works; 24 is used so it
// is obviously not a real limit.
double slew_unlimited = 24;

// What a CHAINED driveTo (exit = false) commands, in volts, before heading
// correction and the max_output clamp. It runs flat out and lets the next
// movement do the settling, so this is deliberately above the motor ceiling --
// scaleToMax() brings it back down to that call's max_output.
double chain_drive_volts = 24;

// ============================================================================
// PID controller internals
// ============================================================================
//
// See the units note at the top of include/pid.h. These shape HOW every loop
// computes its terms; the gains themselves are elsewhere in this file.
//
// The tick ki and kd are expressed against, in seconds. Matches
// motion_tick_msec, and should keep matching it.
//
// Every PID measures its real interval and normalises to this, so loop jitter
// no longer rides on the derivative. That is what the turn functions' 1-in-3
// screen-draw throttle was working around, and it is why the workaround is now
// belt-and-braces rather than necessary.
//
// CHANGING THIS RESCALES EVERY ki AND kd IN THIS FILE. It is not a tuning knob.
double pid_nominal_tick_s = 0.010;

// dt is clamped here before anything divides by it.
//
// The floor stops a double-call in the same millisecond from dividing a real
// error difference by ~0 and producing an enormous derivative. The ceiling
// catches the loop being descheduled -- after 100 ms the robot has moved
// somewhere the last sample knows nothing about, and pretending otherwise is
// worse than charging the tick a bounded amount.
double pid_min_dt_s = 0.002;
double pid_max_dt_s = 0.100;

// First-order IIR on the derivative, same shape as vel_filter_alpha above.
//
// 1.0 IS NO FILTERING, and is the default on purpose: it means the filter
// cannot quietly become part of a tune that did not ask for it. Introduce it
// deliberately, after the gains are settled, and re-tune kd when you do --
// filtering adds lag, and lag is what kd is fighting.
//
// If you do: 0.5 is a gentle start. Below ~0.2 the lag is worth more than the
// noise it removes on this robot.
double pid_d_filter_alpha = 1.0;

// ============================================================================
// Stall watchdog thresholds
// ============================================================================
//
// See stall_timeout_msec above for what the watchdog is for. These are what it
// counts as "being asked to move" and "not moving".

// Below this, the robot is not really being asked to move, so failing to move
// is not a stall -- it is an under-command, and the fix for that is the gains.
//
// 1.5 rather than 2.0 because of the gap it left: a boomerang finishing beside
// its carrot projects most of its drive command away through the cos() term and
// ends up asking for ~1.7 V at 1.9 inches of error -- too weak to look like a
// stall, too far out to satisfy the arrival tolerance. It sat there for 600 ms
// waiting for the time limit. Do not push this much lower; a genuine slow creep
// to the last half inch lives just underneath it.
double stall_min_volts = 1.5;

// What counts as "not moving", in inches/sec and degrees/sec.
double stall_min_vel_in_s = 1.0;
double stall_min_omega_deg_s = 8.0;

// Measure over a window rather than a single tick: over one tick the pose
// barely changes even at speed, and encoder quantization is most of it.
double stall_window_msec = 50;

// ============================================================================
// Turn PID envelope
// ============================================================================
//
// The arrival criteria for turnToAngle / swing / turnToPoint. The GAINS are
// turn_kp/ki/kd above; these are what "arrived" means.

// Small-error arrival tolerance, in degrees, and the big tolerance derived from
// it. The big one is the "close enough, stop trying" path.
double turn_tolerance_deg = 1;
double turn_big_tolerance_scale = 3;

// How slowly the heading must be changing to count as settled, in DEGREES PER
// SECOND. A real rate now, independent of turn_kd.
//
// This replaced turn_derivative_scale, which multiplied the tolerance against
// the GAIN-SCALED derivative term -- so re-tuning kd moved the finish line
// without anyone asking it to. At the old 4.5 with turn_kd = 2.13 the gate
// implied 211 deg/s, which a turn does exceed early on, so it was doing
// something; the number below is the same idea said honestly.
//
// 15 deg/s is comfortably slower than any real turn and comfortably faster than
// inertial noise at rest. Raise it if turns sit at the target waiting to be
// declared arrived; lower it if they are called arrived while still visibly
// rotating.
double turn_settle_rate_deg_s = 15;

// Degrees of error inside which the integral accumulates. swing gets a wider
// window because it pivots about one wheel and starts slower.
double turn_integral_range_deg = 3;
double swing_integral_range_deg = 5;

// A CHAINED swing (exit = false) hands over once it is within this many
// degrees of its target. 0 = only when it reaches the target (the behaviour
// until 2026-12-02). At 0 a swing that the PID slows to a stop 1-2 deg short
// sits there until its time limit: in the 2026-12-01 evening logs 4 of
// skills' 14 long swings did, about 1300 ms against 900 ms for the rest.
// 3 covers the worst of those (2.0 deg short). The move after the swing
// steers out the last few degrees.
double swing_chain_tolerance_deg = 3;

// Ceiling on what the turn integral may contribute, in volts.
//
// This did not exist. turnToAngle(), swing() and turnToPoint() all passed 0,
// which in the old PID meant "accumulate without limit" rather than "no
// integral" -- so with turn_ki = 0.02 the turn integral was genuinely unbounded,
// held back only by turn_integral_range_deg gating it to the last few degrees.
// 0 now means no integral at all, so this is what keeps one.
double turn_integral_max_volts = 2;

// How long the error has to stay inside each tolerance before the turn is
// declared arrived, in ms.
double turn_small_settle_msec = 50;
double turn_big_settle_msec = 250;

// turnToPoint settles longer: its target moves as the robot's pose updates, so
// a brief agreement is not evidence it has converged.
double turn_point_small_settle_msec = 100;
double turn_point_big_settle_msec = 500;

// ============================================================================
// Drive PID envelope
// ============================================================================
//
// Arrival criteria shared by driveTo, moveToPoint, boomerang and curveCircle.
// The GAINS are distance_kp/ki/kd above.

// Small-error arrival tolerance in inches, and the big tolerance derived from it.
double drive_tolerance_in = 0.5;
double drive_big_tolerance_scale = 3;

// How slowly the robot must be closing on the target to count as settled, in
// INCHES PER SECOND. A real rate now, independent of distance_kd.
//
// This replaced drive_derivative_tolerance, which compared the GAIN-SCALED
// derivative. At the old 5 with distance_kd = 8 that gate implied 62 in/s on a
// robot that does about 48 -- so it ALWAYS passed, and arrival was decided
// purely by "error small for long enough" with no speed condition at all. A
// move could be declared arrived while still rolling.
//
// 2 in/s is slow enough to mean stopped and fast enough that a creeping settle
// still clears it. If moves now sit waiting to be declared arrived, raise it;
// if they still stop while rolling, lower it.
double drive_settle_rate_in_s = 2.0;

// The integral's ceiling in volts and the window it accumulates over in inches.
//
// 0 would now mean NO INTEGRAL AT ALL -- that is the current meaning, and it is
// the opposite of what it used to mean ("accumulate without limit"), which is
// how turnToAngle() ended up with an unbounded one. The range keeps the
// integral to the last few inches, where its whole job
// is to break static friction after the proportional term has decayed below
// what it takes to move a stopped robot. Letting it wind up over a whole long
// drive would turn it into overshoot instead.
double drive_integral_max_volts = 3;
double drive_integral_range_in = 3;

// How long the error has to hold inside each tolerance, in ms.
//
// The big-tolerance arrival is the "close enough, stop trying" path, and at
// 250 ms it was firing before the integral had built enough voltage to break
// static friction -- a driveTo(-1) declared itself arrived after 261 ms having
// travelled 0.00 inches. 500 ms gives the integral room to either move the
// robot or hand over to the stall watchdog.
double drive_small_settle_msec = 50;
double drive_big_settle_msec = 500;

// The heading PID that rides along inside every drive gets a narrow integral
// window. Its ki is 0 today, so this only matters if you give it one.
double heading_integral_range_deg = 1;

// ============================================================================
// Point moves
// ============================================================================

// Inside this radius the bearing to the target swings wildly (and is
// meaningless once the robot is sitting on the point), so the heading target
// stops following it and latches at the last good bearing.
double move_close_radius_in = 8;

// The crossing test -- "am I past the plane through the target?" -- is only
// trusted inside this radius. Far out, the robot's distance to that plane is
// odometry noise and one wobble across it reads as an arrival.
double move_cross_check_radius_in = 10;
double boom_cross_check_radius_in = 10;

// How far past the target plane the robot is allowed to be before the crossing
// check fires. The check is "(robot - target) . heading >= -tolerance", so a
// POSITIVE number here exits EARLY by that many inches. Keep at 0 unless you
// deliberately want to stop short.
double move_exit_tolerance_in = 0;
double boom_exit_tolerance_in = 0;

// Radius around the target at which a settling boomerang gives up and stops.
// The robot is still rolling when this fires, so anything large enough to matter
// here shows up as a variable undershoot. It was 1 inch while the check was
// gated behind the old final-heading phase -- a radius the robot could not reach
// once that phase had it rotating on the spot, so the move ran to its time limit
// instead. The check is ungated now and the blend below means the robot arrives
// already pointing the right way, so a looser radius no longer costs heading.
double boom_arrive_radius_in = 1.5;

// Where boomerang starts blending its heading target from the carrot bearing
// toward the commanded final angle, in inches from the target. The weight is
// (1 - dist/this)^2, so it stays near zero for most of the approach and does its
// work over the last few inches.
//
// This replaced three discrete heading sources with hysteresis between them.
// The last of those pinned the target to the final angle inside 6 inches, which
// threw away the boomerang exactly when it was needed: heading error stopped
// bending the path and went to a stationary heading loop instead, so the robot
// reached the point facing the wrong way and rotated on the spot.
//
// Raise it for a longer, gentler turn-in; lower it to hold the carrot line
// further in. Below about 6 the handover gets abrupt enough to show up as a
// flick of correction at the end.
double boom_blend_start_in = 12.0;

// ============================================================================
// Arc moves
// ============================================================================

// A commanded sweep smaller than this is a no-op rather than a full lap. It is
// also what keeps the arc length away from zero, which would divide into the
// heading feedforward and hand the drive NaN volts.
double curve_min_sweep_deg = 0.5;

// Arc-length arrival tolerances, in inches. Looser than a straight drive's --
// an arc that is half an inch long on its arc length is in the right place.
double curve_tolerance_in = 0.5;
double curve_big_tolerance_in = 1.5;

// ============================================================================
// Odometry internals
// ============================================================================

// Velocity samples closer together than this are discarded. A dt this small
// means the brain clock has not ticked between iterations; dividing by it
// produces a meaningless spike that the filter then takes ~30 ms to forget.
double vel_min_dt_s = 0.002;

// How long setPos() and the wall resets wait for the running odom tracker to
// pick up their request before applying it directly, in ms. The direct path is
// a fallback for "no tracker is running yet"; the tracker path is the correct
// one because it re-seeds the tracker's own state in the same iteration.
double odom_request_timeout_msec = 60;

// Below this heading change, a tick is integrated as straight-line motion
// rather than as an arc -- the arc formula divides by the heading delta.
double odom_heading_epsilon_rad = 1e-6;

// Below this much movement, in inches, there is no direction to take a bearing
// from and atan2(0, 0) is undefined, so the bearing is taken as 0.
double odom_min_delta_in = 1e-6;

// ============================================================================
// The live heading graph
// ============================================================================
//
// The brain-screen trace every turn draws. Diagnostic only -- nothing about the
// robot's behavior depends on it, except through the loop time it costs.

// Pixels the commanded angle is drawn at. The screen is 240 tall, so this keeps
// the baseline just inside it whatever the angle.
double graph_span_px = 230;

// Draw one tick in this many. The per-iteration screen write is the main source
// of loop-period jitter, which perturbs the (dt-less) derivative term, so
// drawing less keeps the turn D term steadier. 1 draws every tick.
int graph_draw_stride = 3;

// ============================================================================
// Path following: velocity, feedforward, profile, Ramsete
// ============================================================================

// Smoothing on the odometry-derived chassis velocity. This is a first-order
// IIR run at ~100 Hz, so 0.30 is a time constant of about 28 ms. The thing it
// is filtering is not encoder quantization (which is negligible here) but loop
// jitter -- see the comment on updateVelocity() in motion/odometry.cpp. Above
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
// Where they came from: the previous six-motor drive's geared-up green middle
// motors capped it nearer 48 in/s, so kV ~= (12 - kS)/48 ~= 0.23; for kA,
// roughly 15 lb accelerating at 60 in/s^2 needs about 0.26 V across the drive,
// so 0.26/60 ~= 0.004. The rebuilt drive is four blue motors geared to 450 rpm,
// free-running at 600/60 * 6.4795 = 64.8 in/s with no slower cartridge holding
// it back, so the real kV is likely lower than this and kA, with four motors
// moving the robot instead of six, higher. Characterize; do not guess.
double drive_kS = 1.0, drive_kV = 0.220, drive_kA = 0.0045;

// The same model for rotation. A tank drive SCRUBS its wheels when it turns,
// and that costs voltage the linear terms above do not predict -- which is why
// the turning feedforward is measured separately rather than derived from the
// linear one and the track width.
double drive_kS_ang = 1.5, drive_kV_ang = 1.35, drive_kA_ang = 0.070;

// Proportional gain on per-side wheel velocity error, in volts per (in/s).
// This is the follower's inner loop: it is what absorbs battery sag and
// whatever else makes the straight-line feedforward optimistic.
// Raise it if the logged velocity sits consistently under the profile; lower
// it if the drive buzzes at a steady speed.
double drive_kP_vel = 0.15;

// ----- Motion profile limits -----
//
// The speed and acceleration path::build() is allowed to plan for. These are
// budget numbers, not capability numbers: leave headroom, because a profile the
// robot cannot actually achieve makes the follower fall behind its reference
// and every correction it then applies is chasing a phantom.
double path_max_vel = 40;        // in/s -- a budget, well under the 64.8 in/s free speed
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
// This is the PROJECT-WIDE default, and the rollback switch: if LTV ever
// misbehaves at a competition, put Follower::Ramsete here and the b/zeta gains
// above are live again for every routine at once.
//
// It is not the only place the choice is made. A single routine can name its
// own controller in the fourth column of the table in autons.cpp, and a single
// path can name one in its follow() call; both outrank this line. The rule is
// in path/follower.h, the reasons to use it are in docs/path-followers.md.
//
// Follower::Default is NOT valid here -- it means "defer to the level above me"
// and this is the top level. resolveFollower() will drive with LTV and say so.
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

// Write every sample the characterization takes to the SD card, accepted and
// rejected alike, for fitting on a laptop instead of on the brain.
//
// Why bother when characterize() already prints a fit: because the on-brain fit
// is O(1) memory by design -- nine running sums and then the samples are gone.
// That is the right trade for a routine that has to share a V5 with a 16 KB
// trajectory buffer, and it means the fit can never be redone. Every question
// that comes after the number ("is the r2 low because of the knee or because
// one test misbehaved?", "what does kV look like below 30 in/s?") needs the
// samples back, and re-running the test is two minutes of field time and a
// different battery.
//
// It also records the samples the gates THREW AWAY, with the reason. A fit
// built on a quarter of the data it should have had looks exactly like a good
// fit until you can see what was discarded.
//
// ~12000 samples over the full sequence, about 700 KB. On by default because
// this only runs inside tuner::characterize(), which is debug-only already and
// two minutes long -- and it is a no-op with no card in.
bool sysid_sd_capture = true;

// ============================================================================
// Cascade lift
// ============================================================================
//
// THE HEIGHT IS THE THREE CASCADE MOTORS' OWN ENCODERS -- the winch rotation
// sensor is gone. pre-auton zeroes all three once, with the lift on the floor.
// Each motor's degrees become inches through its own number below, and the
// height is the MEDIAN of the motors that are plugged in, so one motor that
// reads wrong cannot move it (a motor that loses power and comes back restarts
// its count at 0). Every move is bang-bang on that height, at 12 V unless the
// call passes fewer volts; there is no PID and no lidar. See
// subsystems/cascade.h.

// The calibration: how many degrees each motor turned while the lift rose
// cascade_ref_in inches from the floor.
//
// Measured 2026-11-08: at 44 in the brain's device screen read 1662 on port 5,
// -1655 on 18, 1723 on 21, and -575 on 2 (the 5.5 W). Entered WITHOUT the sign
// -- the device screen ignores the reversed flags, the program does not, and
// in the program every motor counts the same way going up.
//
// To re-measure: power on with the lift down, raise it on L2 to a height you
// can put a tape on (the claw, not a stage), and read each motor's degrees
// off the brain's device screen. Put the height in cascade_ref_in and the
// three readings, signs dropped, here.
//
// A reading too SMALL fails safe: that motor says the lift is higher than it
// is, so moves stop short. Too large over-drives, bounded only by the move's
// time limit and, going up, cascade_top_deg.
// Re-measured 2026-11-26 after the switch to the CHAIN cascade: at 50 in all
// four motors read 2500 deg. (Was 44 in / 1655, 1723, 1662, 575 on the old
// string winch and old ports.) The fourth, the 5.5 W half motor on port 12,
// was taken off the lift on 2026-12-03; the three below did not change.
double cascade_ref_in = 50;
double cascade_left_ref_deg = 2500;   // left_cascade,  PORT18
double cascade_mid_ref_deg = 2500;    // mid_cascade,   PORT13
double cascade_right_ref_deg = 2500;  // right_cascade, PORT20

// LIFT DEGREES -- the unit of cascade_bottom_deg, cascade_top_deg, the
// toggle_*_deg values below and "Deg" on the DEBUG tab -- are degrees of a
// blue cascade motor: the height in inches over the three blue motors' mean
// inches-per-degree. Up is positive, so "Deg" reads about what ports 5 and 21
// show on the device screen (port 18 shows it negative).
//
// These were WINCH-SENSOR degrees until 2026-11-08. The motors turn about 1.49
// lift degrees per old winch degree (44 in / 1680 deg now, against 45 in /
// 1150 deg measured on the sensor), so cascade_top_deg and the toggle's
// degree values were multiplied by that to keep the same travel.

// THE BOTTOM, in lift degrees. At or below this every down command is refused
// and the lift holds -- a move, a moveFor(-t) descent, and the driver's L1
// alike. This is the anti-backdrive: once the winch turns past the point where
// the lift is resting on the floor, the string goes slack, re-wraps the other
// way round the spool, and the next "down" hauls the lift UP with the motors
// reading ever more negative. Nothing below this line can be trusted, so
// nothing is allowed to go there -- except the toggle macro's stroke, which
// the user wants past it (toggle_stroke_deg, below). toggle_stroke_deg is
// absolute, not measured from this value.
//
// 0 is exactly where pre-auton zeroed it. RAISE it (to +5..+20) if the winch
// keeps turning after the lift has visibly landed -- string stretch means the
// motors read a few degrees above 0 with the lift already on the floor. LOWER
// it only if a descent stops visibly short of the ground. Never negative.
double cascade_bottom_deg = -INFINITY;

// THE TOP, in lift degrees. At or above this every up command is refused and
// the lift holds -- a move, a moveFor(+t) raise, and the driver's L2 alike --
// so nothing drives the lift into its hard stop. moveTo() targets are clamped
// to it too (1940 deg is about 50.8 in at the calibration above; it was 1300
// winch-sensor degrees). At 12 V the lift carries a tick or two of travel past
// this before hold catches it, so keep it at least that far under the hard
// stop.
double cascade_top_deg = 2500;  // 2026-11-26: = 50 in on the chain cascade (was 1940)

// Arrival band of a height move, in inches. Inside it the move is done.
//
// Gets CROSSED, not settled into: the worker also ends a move the moment the
// error changes sign, so the band only decides how close counts as close when
// a tick happens to land inside it. At 12 V the lift covers a tick's worth of
// travel per 10 ms, and that -- not this -- is what sets the overshoot. Must
// stay above zero.
double cascade_move_tolerance_in = 0.5;



// ============================================================================
// Claw
// ============================================================================
//
// The ratchet claw: one 11 W motor (18:1, 200 rpm) at 12 V. Forward opens it;
// reverse closes it and, once it is shut, runs the rollers. Each driver R2 press alternates
// OPEN (constantly opening) and INTAKE (closing, then running the rollers). See
// subsystems/claw.h.

// THE OPEN STATE'S STOP. While opening, the claw motor's torque at or above
// claw_open_stop_torque_nm, in N*m, for claw_torque_confirm_msec straight --
// the claw all the way open and pushing against its stop -- stops it (hold)
// until the next claw command. The first claw_torque_ignore_msec of an open
// are not judged: the torque jumps while the motor spins up from a stop.
//
// To set it: read "Torq" in the CLAW column of the DEBUG tab while the claw
// opens freely, and again once it is all the way open and still pushing; set
// this about halfway between. Too low and it stops part-open; too high and it
// never stops (it then just pushes at 12 V until the next press, as before).
//
// NOT RE-MEASURED FOR THE 11 W MOTOR (fitted 2026-12-03). 0.3 was set on the
// 5.5 W motor, which read 0.37-0.56 at the stop in the 2026-12-02 logs. The
// 11 W motor can push about four times as hard, so the stop reading will be
// well above this; what is not known is the reading while it opens freely.
double claw_open_stop_torque_nm = 0.3;
double claw_torque_ignore_msec = 200;
double claw_torque_confirm_msec = 60;

// How long reverse takes to shut the claw from fully open, in ms -- the only
// thing that tells the code the claw is shut. claw::close() spins reverse this
// long and stops; intake() keeps going past it (that is the rollers). Too
// SHORT and close() leaves the claw part open; too long and close() runs the
// rollers for the difference. Time a close from fully open and set it just
// past that. A STARTING GUESS until timed. (It also decides which of CLOSE /
// INTAKE the DEBUG tab shows.) The 11 W motor turns at the same 200 rpm as the
// 5.5 W it replaced, so 500 was left as it was.
double claw_close_msec = 500;

// ============================================================================
// Toggle macro
// ============================================================================
//
// The B-button macro (macros.h). The flipper is chained to the cascade's
// winch, so one stroke -- out to toggle_stroke_deg and back -- flips the
// toggle once. Each B press: winch to absolute 0 (toggle_home_deg), one
// stroke, back to 0, done. B again, or L1/L2, stops it mid-way. (The two
// optical sensors that used to decide when to stroke came off 2026-12-07.)

// ----- Moving the lift -----
//
// All in lift degrees (see the cascade section): "Deg" in the CASCADE column
// of the DEBUG tab, 0 with the lift on the floor, rising as it goes up and
// NEGATIVE past the floor. Every move is bang-bang, like every other cascade
// move -- no PID.
//
// RESCALED 2026-11-08, when the winch sensor came off: these were tuned in
// winch-sensor degrees (stroke -135, tolerance 15) and were multiplied by
// ~1.49 to keep the same physical stroke. Re-check that one stroke still flips
// the toggle.

// Absolute 0: where every stroke starts and comes back to. Coming down from
// above, the move stops the first tick the winch is within
// toggle_home_tolerance_deg of toggle_home_deg. Coming back up from below the
// floor it winds all the way to toggle_home_deg, so the string is never left
// slack.
double toggle_home_deg = 0;
double toggle_home_tolerance_deg = 22;

// Where a stroke goes, in lift degrees from 0, before it comes straight back
// to absolute 0.
//
// NEGATIVE SPINS THE WINCH THE OTHER WAY, PAST THE FLOOR, ON PURPOSE: the lift
// stays down and the winch pays out string while the chained flipper moves.
// Everywhere else cascade_bottom_deg refuses that -- the anti-backdrive -- and
// the driver's L1 still does; this one move is allowed through (see
// cascade::moveToDeg()). Positive raises the lift instead. It ends the tick the
// reading gets there, so momentum carries it a little past.
//
// If the macro is stopped mid-stroke -- B, L1/L2, the match ending -- the
// winch can be left below 0. Tap L2 to wind it back before powering off:
// pre-auton zeroes wherever it is, and a zero below the real floor moves the
// floor down with it.
double toggle_stroke_deg = -200;

// Volts, 12 = full speed: out to toggle_stroke_deg, and back to absolute 0
// (which is also the first move home when the macro turns on). Too few volts
// and a move stalls: it then ends on its time limit short of its target, the
// toggle may not flip, and the console's cascade line for it says "timeout".
double toggle_stroke_volts = 12;
double toggle_home_volts = 12;

// Time limits, in ms. A move that has not got there by then ends anyway and
// the macro carries on. The first move home may have to come down from the
// top; each move of a stroke is under a couple of hundred degrees, so one that
// runs out of time has stalled against something.
double toggle_home_msec = 3000;
double toggle_stroke_msec = 2000;

// ============================================================================
// Driver control
// ============================================================================

// Stick values are [-100, 100] and motors take [-12, 12] volts, so every stick
// reading is scaled by this to become a voltage.
double driver_stick_to_volts = 0.12;

// Stick counts below this are treated as zero, so a stick that does not quite
// re-center cannot creep the robot.
double driver_stick_deadband = 10;

// Poll interval for every button-watch loop, in ms. A `while(1)` with no wait
// pins a task at 100% CPU and starves the other threads driver.cpp spawns --
// that was a real defect in macros.cpp, not a hypothetical one.
double button_poll_msec = 10;

// Where the robot is assumed to be standing when driver control starts. Only
// matters for the odom readout on the debug screen during a driver practice
// run -- a real match seeds the pose in the auton instead.
double driver_start_x = 0;
double driver_start_y = -48;
double driver_start_heading = 0;

// ============================================================================
// Path follower internals
// ============================================================================

// Bands below which the static-friction feedforward fades out linearly rather
// than switching sign at zero.
//
// A bare sgn() chatters whenever the commanded rate hovers around zero, and on
// a straight path the commanded turn rate does exactly that -- so an
// undeadbanded kS_ang term would slam +/-drive_kS_ang volts of differential
// between the two sides every tick, which the robot feels as a shimmy and the
// log shows as a square wave. Below the band the term fades out linearly, which
// is also the honest model: stiction cannot be "overcome" in a direction the
// robot is not moving.
//
// These are the same thresholds tuner::characterize() uses to decide a sample's
// sign is meaningful -- below them it did not measure kS, so below them there is
// no kS to apply.
double ff_kS_band_in_s = 1.0;
double ff_kS_band_rad_s = 0.15;

// Battery compensation clamp. Applied BEFORE the output clamp, so the scaling
// happens in the same units the clamp is expressed in. Never scales DOWN: on a
// fresh battery reading over 12 V the motors are still commanded in volts, and
// derating them would make a freshly charged robot slower than a half-flat one.
double batt_comp_min = 1.0;
double batt_comp_max = 1.25;

// The follower only arms the stall watchdog where the profile expects real
// motion, in in/s of reference speed. A corner the profile deliberately slowed
// to 5 in/s looks exactly like a stall to a watchdog that only knows the robot
// is barely moving while volts are being commanded.
double follow_stall_min_ref_v = 1.5;

// Slowest speed the LTV gain table is solved at, in in/s. The gains are
// speed-scheduled and the solve degenerates at zero.
double ltv_table_v_min = 2.0;

// Iteration cap on the Riccati solve. A backstop against a non-converging
// solve hanging pre-auton, not a tuning knob.
int ltv_solve_max_iter = 5000;

// Width of each velocity bin the characterization sorts samples into, in in/s.
double sysid_band_width_in_s = 10.0;

// ============================================================================
// PID autotuner
// ============================================================================
//
// tuner::tunePidTurn() / tunePidDrive(). Read tuner/pidtune.h before running
// either; they drive the robot unattended.

// The turn trial turns EVERY angle in this list, each one right and then back
// left, and scores all of it. One gain set has to serve every turn an auton
// makes, and they are not the same problem: with turn_kp = 0.8 the output sits
// on the 12 V clamp until the error is under 15 degrees, so a 180 arrives far
// faster than a 90 and needs more braking, while a 20 is mostly the last few
// degrees and lives on kp and ki. Tuned on one 90 alone, the gains were fitted
// to the 90.
//
// Up to 6 angles, each greater than 0 and under 360. The list ends at the first
// 0. Each angle adds about 3 s to every trial, so four makes the run about 3
// minutes. Below ~20 the score is mostly the final error the turn stopped on,
// which is noisy enough to swamp the search, so keep the smallest one there.
double pidtune_turn_angles_deg[6] = {20, 45, 90, 180};

// 48 inches is big enough that the drive response has a shape and small enough
// to stay repeatable, and matches the existing TuneDrive routine so the two are
// comparable.
double pidtune_drive_in = 48;

// Time limit handed to each scored move. Generous on purpose: a move being cut
// off by its limit scores as a bad move, which is correct, but a limit so tight
// that GOOD configurations hit it would make the search blind.
double pidtune_move_limit_msec = 4000;

// The score window, measured from the start of the move.
//
// Fixed, and deliberately longer than a good move takes. Scoring "until the PID
// says it arrived" would fold the ARRIVAL CRITERIA into the thing being
// measured -- a configuration that quits early through the big-tolerance path
// would score well for exactly the wrong reason. With a fixed window, a move
// that stops short is charged for the error it left on the table until the
// window closes.
double pidtune_window_msec = 3000;

// What counts as settled, in the error's own units. Diagnostic only -- reported
// next to the score so a losing configuration says WHY it lost -- the ITAE
// score itself does not read these.
double pidtune_settle_band_in = 0.5;
double pidtune_settle_band_deg = 1.0;

// Pause between trials. The drivetrain has to actually stop, and the velocity
// estimate is filtered with a ~28 ms time constant, so a trial started too soon
// after the last one inherits its motion.
double pidtune_settle_pause_msec = 600;

// Identical runs used to measure the noise floor before searching anything.
// Three is the minimum that gives both a spread and a median; the median is
// what becomes the incumbent, so one unlucky run cannot set a baseline nothing
// can beat.
int pidtune_baseline_runs = 3;

// Re-run the best configuration every N trials and check it still scores what
// it scored before. If it does not, something physical has changed -- battery
// sag, a wheel picking up debris, the robot having walked across the field --
// and every comparison after that point is against a different robot. 0
// disables the check.
int pidtune_drift_every = 6;

// How far off-heading the heading trial deliberately starts, in degrees.
//
// Without this the tune is meaningless: a drive that starts perfectly square
// leaves the heading PID nothing to correct, so every candidate scores near
// zero and the search cannot tell them apart. The trial turns the robot this
// far off, restores correct_angle to the original heading, and then drives --
// which makes the heading loop reject a genuine step.
//
// Big enough to dominate odometry noise, small enough that the drive still goes
// roughly where it was pointed.
double pidtune_heading_offset_deg = 5;

// Turn and drive modes. The score is
//   (1 - w) * ITAE  +  w * time until the move's "arrived" exit fired
// each as a percentage of what the first trial of the run scored, so both start
// near 100 and neither outvotes the other by its units.
//
// Why the second term: ITAE alone rewards getting CLOSE fast, but in the
// 2026-12 logs about half the stopping moves ended on their time limit with
// the robot already within a degree or an inch -- close, but never meeting
// the arrival test (inside turn_tolerance_deg / drive_tolerance_in AND slower
// than the settle rate for 50 ms), so the auton waited out the clock. This
// term makes the search prefer gains that pass that test quickly. A move that
// never arrives is charged pidtune_move_limit_msec.
//
// The ITAE half still charges the window's tail at the final error, so a gain
// set that "arrives" early through the big-tolerance path while still off
// target does not win on the exit time alone. 0 gives back the ITAE-only tune.
double pidtune_arrival_weight = 0.5;


// Search bounds per gain. The kd rails are wide because kd is the knob whose
// good value is hardest to guess in advance.
double pidtune_kp_lo = 0.02, pidtune_kp_hi = 20.0;
double pidtune_ki_lo = 0.0,  pidtune_ki_hi = 2.0;
double pidtune_kd_lo = 0.0,  pidtune_kd_hi = 60.0;


// ============================================================================
// Tracker offset calibration  (tuner/trackers.cpp)
// ============================================================================
//
// Tune: Odom on the selector spins the robot in place, once clockwise and once
// back, and divides each tracking wheel's travel by the rotation the inertial
// measured. That quotient IS the wheel's distance from the center of rotation,
// in the sign the "Tracking wheels" section above expects. A tape measure
// cannot see where the center of rotation is; this can. The result is printed,
// never applied: paste it in.

// Degrees to spin per pass. More turns average out more noise; ten is plenty.
double tracker_cal_turn_deg = 1800;

// Volts per side while spinning, and the gentler voltage for the last
// tracker_cal_slow_deg so the stop does not bounce a tracking wheel. Slow is
// accurate: the wheels must roll, not scrub.
double tracker_cal_volts = 6;
double tracker_cal_slow_volts = 3;
double tracker_cal_slow_deg = 270;

// Settle after the stop before the encoders are read, in ms.
double tracker_cal_settle_msec = 1000;

// Warn when the clockwise and counter-clockwise answers differ by more than
// this, in inches. A big spread means a wheel slipped or skipped: run it again.
double tracker_cal_max_spread_in = 0.1;

// ----------------------------------------------------------------------------
// PID data recorder (Tune: PID Data, tuner/pid-data.cpp)
// ----------------------------------------------------------------------------
//
// default_routine = Routine::PidDataTurn (turns in place, no space needed) or
// Routine::PidDataDrive (straight drives, needs a clear lane of the longest
// drive plus a foot). Records, does not tune: every 10 ms tick is kept in RAM
// and printed at the end for tools/capture.py and tools/piddata.py.

// Turns, each right and then back left. Small ones are in on purpose: autons
// make plenty of 5-15 degree corrections, and those are the ones that creep.
// Up to 8, the list ends at the first 0.
double piddata_turn_angles_deg[8] = {5, 15, 45, 90, 135, 180};

// Straight drives, each forward and then back. Up to 8, ends at the first 0.
double piddata_drive_in[8] = {3, 8, 24, 48};

// How many times the whole set runs. 3 shows the run-to-run spread.
int piddata_repeats = 3;

// Long, so every move ends on its own arrival test or shows that it can't.
double piddata_move_limit_msec = 3000;

// Pause after each move, so the next starts from a standstill. Printing the
// move's rows counts toward it.
double piddata_pause_msec = 600;

// true: print each move right after it ends (robot standing still), so the
// data comes through the controller's USB cable as the run goes. false: keep
// it all until the end and print on A -- for a cable into the brain.
bool piddata_print_each_move = true;

// Rows printed per 10 ms. The serial buffer drops what it can't send, and the
// controller's radio link is much slower than a cable into the brain, so this
// is gentle: 2 rows of ~70 characters per 10 ms is about 14 KB/s, a 1 s move
// in about 1 s. If tools/piddata.py reports missing rows, set it to 1; on a
// cable into the brain, 5 is fine.
int piddata_print_burst = 2;

// Ticks kept in RAM for the whole run, 52 bytes each (1 MB at 20000). The
// default set is ~60 moves of at most 300 ticks; most arrive well before.
// If the brain can't spare it the recorder halves it until it can.
int piddata_max_ticks = 20000;

// ----------------------------------------------------------------------------
// Wall sensor offset calibration (Tune: Sensors)
// ----------------------------------------------------------------------------
//
// default_routine = Routine::TuneSensors, back flat on a wall, run autonomous.
// The robot drives off the wall, faces each sensor at it in turn and prints
// the four along-beam offsets to paste into "Wall distance sensors" above.

// TAPE NUMBERS, measured on the robot once. Front sensor's face to back
// sensor's face, along the robot; left sensor's face to right sensor's face,
// across it. The face is the flat front of the sensor the beam leaves from.
// With these the result does not depend on knowing where the robot's center
// is. 0 = not measured: that pair then uses sensor_cal_back_to_center_in.
double sensor_cal_front_to_back_in = 0;
double sensor_cal_left_to_right_in = 0;

// Wall to robot center with the back pressed on the wall. Only used for a
// pair with no tape number. 5.7 is what the back sensor's old offset implies,
// not a measurement.
double sensor_cal_back_to_center_in = 5.7;

// How far to drive off the wall before reading, in inches. 8 puts every
// sensor 9-13 in from the wall, about where the loader reads are taken; the
// sensors are less accurate further out (5% past 8 in, by their data sheet).
double sensor_cal_drive_in = 8;

// Warn when one sensor's samples differ by more than this, in inches.
double sensor_cal_max_spread_in = 0.3;

// ============================================================================
// Match-day defaults
// ============================================================================

// What runs if nobody taps a routine on the selector screen. Set this to
// whatever auton you would want by default at a competition.
Routine default_routine = Routine::Elims1;

// Which alliance we are if nobody taps a side on the selector screen: the
// color the toggle macro (B) turns the toggle mech to.
Alliance default_alliance = Alliance::Blue;


// This flag no longer chooses what the brain screen shows -- the touchscreen
// UI always runs, and its DEBUG tab is the old live-telemetry screen. What it
// still gates:
//   true  -> the debug-only routines (TuneSysId, the sweeps, PathTest...) can
//            be reached through default_routine above.
//   false -> none of that. USE THIS AT A COMPETITION.
bool debug = false;

// ============================================================================
// SD card
// ============================================================================
//
// The card is OPTIONAL EQUIPMENT. Nothing in this project needs one; the three
// features that use it (the MCL replay capture above, the sysid sample capture,
// and the brain-screen artwork) each degrade to exactly the behaviour this
// codebase had before the card existed. Do not write anything that changes
// that -- see the rule at the top of sdcard.h.
//
// What goes on the card, and what makes it: docs/sd-card.md.

// Load the brain-screen artwork from the card: FIELD.BMP behind the selector's
// minimap, LOGO.BMP as the power-on splash, LOGO24.BMP in the tab bar.
//
// Every one of them falls back to what the UI drew before -- a missing card, a
// missing file or a BMP in the wrong format costs a picture and nothing else.
// Set this false to force the drawn-in-code version even with a card in, which
// is how you tell "the artwork is wrong" from "the UI is wrong".
bool sd_images = true;
