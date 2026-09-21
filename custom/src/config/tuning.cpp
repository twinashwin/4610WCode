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
/*    Cascade lift .................... gains, the lidar band, the bottom stop */
/*    Color sort ...................... hue bands and the flip sequence        */
/*    Intake .......................... roller powers and the auto-load        */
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
double distance_between_wheels = 11.5;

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
// drive_integral_range_in below) and can contribute at most drive_integral_max_volts, so its
// whole job is to break static friction at the end of a move. Without it a
// stopped robot with an inch of error is asked for 1.1 V and simply does not
// move -- logged doing exactly that on a driveTo(-1), which travelled 0.00".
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

double front_sensor_offsetX = 4.3;   // 7 7/16" right of center
double front_sensor_offsetY = -1.0;    // 1/4" behind center

double left_sensor_offsetX = -5;     // 1 1/4" left of center
double left_sensor_offsetY = -1.5;   // 1 11/16" behind center

double right_sensor_offsetX = 5.0;     // 1 1/4" right of center
double right_sensor_offsetY = -1.5;  // 1 13/16" behind center

double back_sensor_offsetX = -4.3;   // 7 9/16" left of center
double back_sensor_offsetY = -3.0;     // 6 1/4" behind center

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

// Minimum objectRawSize() a reading must have to be believed, 0 to disable.
// Signal strength falls off with both distance and angle, so this is the one
// gate that catches "the wall is there but the return was too weak to trust".
double wall_reset_min_signal = 0;

// Longest range worth believing, in inches. A V5 distance sensor is specified
// to about 78 in and reports ~9999 mm when it has lost its target.
double wall_reset_max_range_in = 100.0;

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
// TURN THIS OFF AT A COMPETITION. While it is on, every move that stops (i.e.
// exit = true) spends an extra 150 ms settling so the final error is measured
// after the robot has actually stopped rolling rather than mid-coast. That is
// 150 ms of auton time per move, and the printing itself costs loop time.
bool motion_log = false;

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
// Cascade height moves
// ============================================================================

// How a moveTo gets to its height: bang-bang on the lidar, or the PID below.
//
// FALSE, the default, means a height move is as simple as it can be -- full
// cascade_move_volts toward the target until the height lands inside
// cascade_move_tolerance_in, then stop(hold). No gains, no integral, no
// derivative, nothing to tune but the two numbers under this one. It is worth
// having because the lidar reads the height directly: with an absolute
// measurement the only question a move has to answer is "am I there yet", and
// that does not need a controller.
//
// What it costs: the lift arrives at whatever speed it was asked for and stops
// dead, so it overshoots by however far the momentum carries it -- roughly one
// tick of travel, about 0.16" at 12 V. Pass a lower speed to a height that has
// to be precise rather than slowing every move down.
//
// TRUE restores the closed-loop move: cascade_kp/ki/kd, the integral and
// tolerance envelope below, and the cascade_kf feedforward. That code is all
// still here and still compiled -- this flag only picks which loop
// cascade.cpp's worker runs. Targets, units and the non-blocking protocol are
// identical either way. TuneCascade only measures anything with it set.
bool cascade_pid_moves = false;

// Default speed of a lift move, in volts: what a move runs at when its call
// does not say. Any call can override it -- cascade::moveFor(ms, volts),
// cascade::moveTo(h, ms, volts) -- and the subsystem clamps to 12.
//
// Full speed, because the lift spends most of an auton in a hurry. To make ONE
// move gentler, pass volts to that call; lowering this slows every move that
// does not name a speed.
double cascade_move_volts = 12;

// Arrival band of a bang-bang move, in inches. Inside it the move is done.
//
// Deliberately wider than the PID's cascade_tolerance_in: this band gets
// CROSSED, not settled into. At 12 V the lift covers roughly 0.16" per 10 ms
// tick, so a much tighter band can be stepped straight over between two
// samples. The move still ends when that happens -- the worker also stops the
// moment the error changes sign -- but it ends further past the target than the
// band alone suggests.
double cascade_move_tolerance_in = 0.5;

// ============================================================================
// Cascade lift PID gains
// ============================================================================
//
// Read only while cascade_pid_moves is set. See it above.

// Height PID for the cascade: error in inches (the lidar's, see below), output
// in volts.
//
// Tune with the TuneCascade routine on the selector:
//   1. Start with kd = 0, ki = 0. If the lift crawls or stops short, raise
//      cascade_kp ~50% per run; if it overshoots or oscillates, back off ~25%.
//      Goal: a fast approach with at most one small overshoot.
//   2. Add cascade_kd (start around 5x kp, step +5) until the overshoot damps
//      out. Jitter means the derivative is amplifying sensor noise -- lower kd,
//      or loosen the tolerances further down.
//   3. Only if up-moves consistently settle short: try cascade_kf = 1.0 V
//      first, otherwise ki = 0.02-0.05. The lift holds its height with
//      stop(hold) after arrival, so a small steady-state error is not fatal.
double cascade_kp = 3.0, cascade_ki = 0.05, cascade_kd = 18;

// Constant gravity feedforward in volts, added to every PID output. Positive
// pushes the lift up. Compensates for the lift's weight so the PID does not
// have to build the whole holding voltage out of error.
double cascade_kf = 1.0;

// ============================================================================
// The lidar
// ============================================================================
//
// ONE SENSOR, READ STRAIGHT. cascade_height_sensor is the height and the
// bottom, and nothing dead-reckons behind it.
//
// WHAT IT MEASURES: the SECOND moving stage of the telescoping cascade, which
// is what the beam is aimed at. That stage's travel is proportional to the
// claw's height, not equal to it, and every number in this section is in the
// sensor's units -- so is every auton target. Nothing converts, and nothing
// should start to.
//
// ----- The conversion, for reading numbers off the robot -----
//
//     claw height (real inches) ~= 1.5 * lidar + 1.3
//     lidar reading             ~= (claw height - 1.3) / 1.5
//
// MEASURED: the claw at 38" reads 24.5 on the sensor. The 1.5 is the stage
// ratio -- the third stage moves three units for every two of the second, which
// is what a continuously-rigged cascade does -- and the 1.3 is the sensor
// offset already documented below (it shows 0 with the lift about 1.3" up). One
// measurement, but it lands exactly on the number the mechanism's geometry
// predicts (1.5 * 24.5 + 1.3 = 38.05), which is what makes one enough.
//
// THIS IS FOR HUMANS, not for the code. It exists so a height measured with a
// tape can be turned into a target and vice versa. Do not add a converter: the
// whole point of writing everything in the sensor's units is that there is one
// scale in the system.
//
// (The encoder fusion that used to live here is gone: cascade_in_per_rev, the
// trust band's floor cascade_lidar_min_in, the jump gate cascade_lidar_jump_in
// with its re-sync timer and stability window, the cascade_sync_* rate limits,
// the cascade_scale_* live in/rev estimator, and cascade_encoder_only. All of
// them existed because the beam had no one stage it could hold onto: above ~13"
// a DIFFERENT stage crossed it and got ranged instead, at half the right speed.
// The mount was rebuilt to track the second stage through the whole travel. See
// the block at the top of subsystems/cascade.cpp.)
//
// (So are the limit switch's numbers: cascade_limit_installed,
// cascade_limit_release_msec, cascade_bottom_backstop_rev, the
// cascade_reseat_* creep and cascade_land_settle_msec. The switch was there
// because the string could pay out its slack at the floor and re-wrap the other
// way around the spool; the anti-backdrive string prevents that, so the bottom
// is a height again -- cascade_bottom_stop_in below.)

// The V5 distance sensor reports ~9999 mm when it sees no object, which would
// look like a 390" height. At or above this, the reading is treated as "nothing
// there" rather than as a measurement.
double cascade_lidar_invalid_mm = 9000;

// THE SENSOR'S RANGE, in inches: how far up the lift the beam can still see it.
//
// Where the lidar ended up mounted it loses the lift after about three inches of
// travel, and that is the whole reason the lift is driven on TIMES rather than
// heights (cascade::moveFor). Inside this band the reading is good and it
// answers the one question worth asking -- is the lift on the floor. Outside it
// there is no reading, cascade::sensorValid() goes false, and nothing pretends
// otherwise.
//
// This is not a gate protecting a height signal any more; it is a statement
// about the hardware. Set it a little BELOW where the reading actually stops
// being trustworthy, so a marginal reading at the edge of the beam's reach
// cannot be mistaken for the floor. Raise it if the mount improves.
double cascade_lidar_max_in = 3.0;

// Minimum objectRawSize() a reading must have to be believed, or 0 to disable.
//
// The sensor's own signal strength separates the lift from anything else the
// beam might catch: across a full capture the lift returned 47-62 and every
// false reading returned 3-23, with nothing in between. It keys on the
// reflection itself rather than on where the lift is supposed to be, which is
// what makes it worth keeping now that nothing else can second-guess a reading.
//
// Readings that report size -1 (unknown, seen only within a couple of inches of
// the sensor) are NOT rejected: no false target has ever reported one.
double cascade_lidar_min_size = 35;

// (cascade_sensor_lost_msec lived here: how long the sensor could stay blind
// before the height stopped being believed, after which a move gave up and down
// commands were refused. Removed, because being blind is now the NORMAL state --
// the lift spends all but the bottom three inches of its travel out of the
// sensor's range. A timer measuring that would fire on every single cycle, and
// refusing down commands on it would mean the lift could never be lowered.)

// ----- Travel limits -----

// Ceiling on a moveTo() target, in lidar inches. Vestigial: the sensor cannot
// see past cascade_lidar_max_in, so any target above that is already a timed
// move in disguise and this clamp changes nothing about what the lift does. It
// is left in so a wild number cannot be handed to the height loop.
//
// The real ceiling is the hard stop, and the thing that respects it is the
// DURATION in a moveFor() call. See the note on moveFor in subsystems/cascade.h.
double cascade_max_height_in = 50;

// Height the claw is lowered to by cascade::dropToPin(). Measure it once: raise
// the lift until the claw sits on the pin and read "Lift" off the debug screen.
// Pass an argument to dropToPin() to override it for one call.
double cascade_pin_height_in = 3.0;

// ----- The bottom -----
//
// THE BOTTOM IS A HEIGHT AGAIN, and the lidar is at its best reading it: with
// the lift on the ground the sensor reads 0.04" and tracks smoothly up from
// there, so this is very nearly a plain height above the floor.
//
// It used to be a limit switch, because the string on the winch could pay out
// its slack at the floor and re-wrap the other way around the spool, hauling
// the lift back up and taking the height reference with it -- a failure worth
// answering with a physical contact rather than a reading. The anti-backdrive
// string prevents the re-spooling, so what is left for this to do is stop the
// lift when it has arrived instead of grinding it into the floor.
//
// Every down command is refused at or below this: a move, dropToPin, and the
// driver's L1 alike. Raise it if the lift lands hard; lower it if a descent
// stops visibly short of the ground.
double cascade_bottom_stop_in = 0.75;

// How much slack to allow when deciding a move has bottomed out with nowhere
// lower to go, in inches. This is what ends a moveTo(0): the down command is
// already refused, and without this the move would sit at the stop until its
// timeout.
double cascade_bottom_arrive_in = 0.5;

// ----- The height PID's envelope -----
//
// Read only while cascade_pid_moves is set. The gains are cascade_kp/ki/kd
// above; these are what "arrived" means and how much authority the integral
// gets.
//
// The voltage needed to hold the lift grows with extension (~2.7 V low, ~6+ V
// near the top), so the integral must be allowed to wind up to ~8 V and to
// accumulate from ~5" out, which is the up-move stall zone.
double cascade_integral_max_volts = 8;
double cascade_integral_range_in = 5;

// Arrival tolerances in inches, and how long the height has to hold inside each
// one, in ms.
double cascade_tolerance_in = 0.25;
double cascade_big_tolerance_in = 0.75;
double cascade_small_settle_msec = 50;
double cascade_big_settle_msec = 250;

// How slowly the lift must be moving to count as arrived, in INCHES PER SECOND.
//
// Replaced cascade_derivative_tolerance, which compared the gain-scaled
// derivative: at 0.5 against cascade_kd = 18 it implied 2.8 in/s, which on a
// lift that free-falls at ~16 in/s was a real and fairly tight gate. This is
// that same 2.8, said in units that do not move when cascade_kd does.
double cascade_settle_rate_in_s = 2.8;

// ----- Driver control -----

// (cascade_manual_volts lived here: what the L1/L2 bumpers commanded, in volts.
// Removed rather than left at 12. THE DRIVER'S LIFT IS FULL POWER, ALWAYS --
// going up the motors fight gravity the whole way, and going down they are
// chasing the floor, so there is nothing to ramp toward and nothing a smaller
// number buys. Leaving it as a knob meant a value that should never be anything
// but 12 could be dialed down and quietly slow the driver's lift for a match.
// The 12 is in manualControl() now, where the reason for it is. The per-move
// speed added alongside it is for AUTON moves -- cascade::moveFor(ms, volts)
// -- and never touches the bumpers.)

// ----- The Y macro: park the lift at a height -----
//
// Y is the one driver control that is CLOSED LOOP ON THE LIDAR. PRESS it -- not
// hold -- and the lift drives to cascade_seek_height_in and stops there, done.
// It does not correct afterwards; the bumpers move the lift from then on. They
// stay what they have always been, open loop in whichever direction.
//
// This only works because the target sits inside the band the sensor can see
// (cascade_lidar_max_in, 3.0"). Raise the target past that and the macro has
// nothing to close a loop around and will never arrive -- if the height you
// want is up there, it is a cascade::moveFor() on a time, like every other
// height above the band.
double cascade_seek_height_in = 0.5;

// Arrival band, in inches. Inside this the macro stops and holds.
//
// Tight on purpose: the point of the macro is a repeatable height, and the
// bang-bang band a moveTo() uses (cascade_move_tolerance_in, 0.5") would accept
// anywhere from 2.0" to 3.0".
//
// IT IS NOT WHAT ENDS THE MOVE, so tightening it does not cause hunting the way
// it would on a plain bang-bang loop. A tick of travel can be wider than this
// whole band, so the macro also ends on stepping PAST the target and usually
// finishes that way. This only decides how close counts as close enough when
// the lift does happen to land inside it. What governs where it actually parks
// is cascade_seek_slow_volts.
double cascade_seek_band_in = 0.1;

// How close to the target the macro slows down, in inches. Inside this it
// drives at cascade_seek_slow_volts rather than the full 12 V.
double cascade_seek_slow_in = 0.0;

// The crawl, in volts: what the macro drives at inside cascade_seek_slow_in,
// and what it lets the lift down at while it is feeling for the band from
// above.
//
// THIS IS THE KNOB THAT DECIDES WHERE THE LIFT ACTUALLY PARKS. The macro stops
// on the tick it reaches or crosses 2.5", so however far the lift travels in
// that one tick is how far past the target it ends up: 0.16" at 12 V, a
// fraction of that here. Lower it if the lift parks consistently past the
// target; raise it if the last stretch drags, or if friction stalls the lift
// short of arriving.
double cascade_seek_slow_volts = 12;

// How long the macro will drive DOWN blind before giving up, in ms.
//
// Above cascade_lidar_max_in the sensor reports nothing, so a macro started
// with the lift up high has to come down to find a reading at all. That descent
// is safe while the sensor works -- the bottom stop in driveLift() catches it,
// and the bottom is exactly where the lidar is at its best -- but if the sensor
// is dead rather than merely out of range, nothing ends it. This does: the
// macro quits and hands the lift back.
//
// THIS IS THE ONLY THING THAT ENDS A BLIND DESCENT. Y is a press, so the driver
// letting go of the button is not a second line of defence the way it was when
// Y was a hold. Do not raise it past the time a full-travel descent takes.
//
// Long enough to fall the full travel, and no longer.
double cascade_seek_blind_msec = 2000;

// ----- Raw mode -----
//
// When true, the driver's L1/L2 bypass EVERY check the lift has: no controller,
// no bottom stop, no sensor-lost refusal -- just full volts straight to the
// motors for as long as the bumper is held, in whichever direction. Nothing
// else changes; autons still run their moves normally, and this only governs
// the driver's two bumpers.
//
// It is set here rather than bound to a button on purpose. A lift with no
// bottom stop should not be one fat-fingered press away during a match, and the
// case this exists for is known before the match starts, not discovered mid-run.
//
// WHAT IT IS FOR: a match day where the checks themselves are what is stopping
// the lift from working. An unplugged lidar, a sensor that reads a nonsense
// height, a beam that has drifted off its target -- each of those ends with a
// lift that refuses to go down, and none can be fixed between two matches. This
// gets the robot through the day.
//
// WHAT IT COSTS: the lift will happily drive into the floor and keep pulling.
// The anti-backdrive string means that no longer re-wraps the spool, but the
// motors are still stalling against the ground. In raw mode the driver is the
// bottom stop.
bool cascade_raw_mode = true;

// Extra wall-clock margin dropToPin() allows on top of the move's own time
// limit before it stops waiting, in ms. A safety net so a stuck move cannot
// hang an auton; the worker enforces the real limit itself.
double cascade_drop_grace_msec = 500;

// ============================================================================
// Color sort
// ============================================================================

// Hue-band edges in degrees. Pins read roughly red 10, yellow 60, blue 220 on
// the V5 optical. Verify with the live hue on the debug screen and tune here.
// Worth re-checking now that a single sensor reads the piece rather than two
// averaged ones -- an off-center piece no longer has a second reading pulling
// it back toward the middle of its band.
//
// RED WRAPS THROUGH ZERO. Hue is an angle, so a red end reads either side of
// 0 -- logged at 8 one crossing and 353 the next -- and a band expressed only as
// "<= colorsort_red_max_hue" throws the high half into the Blue branch. That is
// not a cosmetic misread: a Yellow-Red pin whose red end reads 353 identifies as
// Yellow-Blue and gets flipped by the wrong row of the policy table, and a
// Red-Blue pin confirms {B} alone, which pinTypeFor() correctly refuses as
// impossible and passes through unsorted.
//
// So red is TWO ranges, and classifyHue() checks both: at or below
// colorsort_red_max_hue, or at or above colorsort_red_min_hue. Everything
// between colorsort_red_max_hue and colorsort_yellow_max_hue is yellow and the
// rest is blue, unchanged.
//
// Widen the wrap edge (LOWER colorsort_red_min_hue) if reds still come back as
// blue; it only has to stay clear of where blue actually reads, ~200-240, so
// there is a lot of room. Verify with the hue span on the monitor trace's
// `hue lo..hi` field -- a red end straddling the wrap shows up there as a span
// like 3..357.
double colorsort_red_max_hue = 40;
double colorsort_red_min_hue = 330;
double colorsort_yellow_max_hue = 130;

// Optical sensor integration window, in ms. This is the floor on how briefly a
// piece can cross the sensor and still give a hue worth classifying on: a piece
// in view for less than this returns a reading smeared with whatever else was
// in the window. Compare it against the dur= field in the console trace.
double colorsort_integration_msec = 25;

// ----- Reading the pin -----
//
// A pin is two-tone and arrives either end first, so BOTH ends have to be read
// before anything can be decided: the pair of colors identifies which of the
// four pin types this is, and which one arrived first says whether it needs
// turning around. readPin() samples for the whole crossing to get both.
//
// Each band has to be confirmed rather than believed on one sample. The first
// reading of a crossing is still averaging in the empty intake behind the pin,
// and a single sample taken at the join between the two ends lands close to a
// coin flip.

// How long to let the sensor fill with the pin before believing it. Must be
// at least colorsort_integration_msec or the read counts smeared entry samples.
double colorsort_lead_settle_msec = 30;

// Consecutive agreeing samples before a band counts as confirmed. 2 is the old
// leadingColor() rule. Raise it if the join between the two ends is registering
// as a phantom third band (the trace shows those as bands=RYB -> Unknown).
int colorsort_confirm_ticks = 2;

// Ceiling on one crossing read, in ms. The read normally ends on its own when
// the pin clears the sensor or reaches the flip point; this only bounds a pin
// that stalls in front of the lens.
double colorsort_read_max_msec = 400;

// Intake power (pct) while reading a crossing.
//
// Lower than colorsort_slow_power_pct because the read now stays on the pin for
// BOTH ends instead of exiting as soon as the leading end is confirmed. The pin
// covers more ground during the read, and it has to still have runway left to
// reach post_flip_sensor afterwards. If the trace shows pins arriving at the
// flip point before the read finishes (cut=1), lower this.
double colorsort_read_power_pct = 50;

// ----- Flip policy: which end we want leading -----
//
// Which END of each pin type we want LEADING once it is through the intake,
// per sort mode. PieceColor::None = never flip this pin type.
//
// The default keeps our alliance color forward when the pin has an end in that
// color, and otherwise puts the yellow (neutral, scoreable) end forward.
// Yellow-Yellow is symmetric, so it is None everywhere -- there is nothing a
// flip could change about it.
//
// A cell naming a color that is not one of that pin's two ends is a
// misconfiguration: the sorter logs POLICY IMPOSSIBLE and passes the pin
// through, since no flip could produce that end.
//
// Editable live from the brain: routine screen -> SORT chip. Brain edits are
// RAM only and are lost on reboot -- copy anything worth keeping back here.
//
// The row count is COLORSORT_PIN_TYPES in tuning.h. Keep the two in step: the
// rows are one per PinType and there are only ever four real pins.
//
//                          Red ally             Blue ally            Yellow mode
PinPolicy colorsort_policy[COLORSORT_PIN_TYPES] = {
  {PinType::RedBlue,      PieceColor::Red,     PieceColor::Blue,    PieceColor::None  },
  {PinType::YellowBlue,   PieceColor::Yellow,  PieceColor::Blue,    PieceColor::Yellow},
  {PinType::YellowRed,    PieceColor::Red,     PieceColor::Yellow,  PieceColor::Yellow},
  {PinType::YellowYellow, PieceColor::None,    PieceColor::None,    PieceColor::None  },
};

// ----- Flip sequence timing -----

// Creep speeds (pct) while feeding a wrong-color piece up to the swapper.
double colorsort_slow_power_pct = 70;
double colorsort_slower_power_pct = 50;

// post_flip_sensor reading (mm) below which the piece has reached the swapper.
double colorsort_flip_trigger_mm = 150;

// How long to hold the slow speed after detection before easing to the slower one.
double colorsort_wait_to_flip_msec = 300;
double colorsort_slow_to_slower_msec = 100;

// Brief reverse to seat the piece once it reaches the swapper, before the flip.
double colorsort_reverse_power_pct = -75;
double colorsort_reverse_msec = 125;

// Dwell after firing the pin-swap piston, before resuming full speed.
double colorsort_swap_settle_msec = 300;

// Post-flip jog: nudge forward, then kick reverse, before resuming full speed.
double colorsort_postflip_fwd_power_pct = 10;
double colorsort_postflip_fwd_msec = 50;
double colorsort_postflip_rev_power_pct = -100;
double colorsort_postflip_rev_msec = 250;

// How long a single sort attempt may take before we give up and resume full
// speed. Also how long post_flip_sensor must see nothing before the watchdog
// retracts the swap piston.
double colorsort_time_limit_msec = 2000;

// After a flip, how long a fresh detection is assumed to be the piece that was
// just flipped coming back over the sensor rather than a new piece.
//
// This is a deadline and not a flag on purpose. It used to be a bare bool set
// after every flip and cleared only by the next detection -- but a flipped
// piece does not reliably come back past the sensor at all, so the flag would
// sit armed indefinitely and wave through whatever arrived next, seconds later
// and completely unrelated. A deadline expires on its own.
double colorsort_ignore_window_msec = 600;

// Normal intake power (pct) when the sorter is not intervening.
double colorsort_default_power_pct = 100;

// Console trace. Left on by default while the sorter is being debugged: it
// costs one printf per piece plus a few per flip, which is nothing next to a
// 10 ms loop. TURN IT OFF FOR COMPETITION -- there is no reason to spend serial
// bandwidth in a match.
bool colorsort_log = true;

// Loop period for sortTask, timerTask and watchdogTask, in ms.
//
// ONE constant for all three deliberately. timerTask advances the sort clock by
// this much per tick and watchdogTask advances its idle counter the same way,
// so a loop that waited a different amount than it counted would make
// colorsort_time_limit_msec silently mean something other than milliseconds.
// They were three separate literals that all happened to be 10.
double colorsort_tick_msec = 10;

// monitorTask samples faster than the sensor integrates on purpose: its sample
// count is a measure of how long the piece was in view, not of how many
// independent readings were taken. Read-only, so it costs nothing but CPU.
double colorsort_monitor_tick_msec = 5;

// ============================================================================
// Intake
// ============================================================================

// How hard Down runs the roller backwards. Full power on purpose -- this is the
// unjam/eject button, and a crawl does not clear a stuck pin.
double intake_reverse_power_pct = 100;

// Poll interval for the auto-load loop, in ms. At full power the piece moves far
// enough in 10 ms that a faster poll would only cost CPU.
double intake_load_tick_msec = 10;

// Consecutive ticks post_flip_sensor must see the piece before we believe it.
// One reading is enough to stop the roller early on a glitch, and stopping
// early leaves the piece short of where the next piece needs it to be.
int intake_load_confirm_ticks = 2;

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

// The scoring move. 90 degrees is big enough that the response has a shape --
// a 15 degree turn is over before the derivative term has said anything -- and
// small enough to stay repeatable. 48 inches is the same trade for the drive,
// and matches the existing TuneDrive routine so the two are comparable.
double pidtune_turn_deg = 90;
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

// The two heights the cascade trial cycles between, in lidar inches.
//
// The low one is deliberately WELL ABOVE cascade_bottom_stop_in: a move that
// reaches the bottom stop ends on atBottom() rather than on the controller, so
// it would score the floor instead of the gains and drive the lift into the
// ground once per trial.
//
// Both also have to sit under cascade_lidar_max_in, where readings are thrown
// out as implausible. pidtune refuses to run if either is wrong -- and refuses
// outright while cascade_pid_moves is false, since a bang-bang move does not
// read the gains this tunes.
double pidtune_cascade_low_in = 3.0;
double pidtune_cascade_high_in = 10.0;

// Search bounds per gain. The kd rails are wide because kd is the knob whose
// good value is hardest to guess in advance.
double pidtune_kp_lo = 0.02, pidtune_kp_hi = 20.0;
double pidtune_ki_lo = 0.0,  pidtune_ki_hi = 2.0;
double pidtune_kd_lo = 0.0,  pidtune_kd_hi = 60.0;

// Cascade gravity feedforward, in volts. Holding the lift takes ~2.7 V low and
// 6+ V near the top, so the useful range sits inside this.
double pidtune_kf_lo = 0.0,  pidtune_kf_hi = 8.0;

// ============================================================================
// Match-day defaults
// ============================================================================

// What runs if nobody taps a routine on the selector screen. Set this to
// whatever auton you would want by default at a competition.
Routine default_routine = Routine::OtherQuadrant;

//Options:
/*
const Entry table[] = {
    {Routine::Skills,       "Skills",       skills},
    {Routine::AWP,          "AWP",          awpAuto},
    {Routine::TwoWallCups,  "Two Wall Cups", twoWallCups},
    {Routine::OtherQuadrant, "Other Quadrant", otherQuadrant},
    {Routine::OneEach,      "One Each",     oneEach},
    {Routine::DoubleWall,   "Double Wall",  doubleWall},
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

// This flag no longer chooses what the brain screen shows -- the touchscreen
// UI always runs, and its DEBUG tab is the old live-telemetry screen. What it
// still gates:
//   true  -> the cascade console log runs (telemetry::startCascadeLog), and
//            the debug-only routines (TuneSysId, the sweeps, PathTest...) can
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
