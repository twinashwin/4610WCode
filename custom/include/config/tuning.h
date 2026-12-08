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
/*  tuning" is read by the motion library in custom/src/motion/. Those         */
/*  names -- including the odd mixed-case ones like front_sensor_offsetX --    */
/*  must not be renamed. Everything from Monte Carlo Localization on, and    */
/*  every subsystem section at the bottom, is ours alone.                    */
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
extern double point_distance_kd;  // kd for moveToPoint/boomerang only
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
// Field geometry
// ============================================================================

extern double field_half_size;  // in, field center to wall

// ============================================================================
// Wall-reset gates  -- LIBRARY-REFERENCED, DO NOT RENAME
// ============================================================================

// Compile-time bound on the sample buffer resetPositionWithSensor() puts on the
// stack. NOT the tunable -- wall_reset_samples is, and it is clamped to this.
// Has to be a macro rather than an extern because it sizes an array.
#define WALL_RESET_MAX_SAMPLES 21


// What resetPosition*() will and will not believe when the robot is NOT square
// to the wall. Read the block above these in tuning.cpp before changing any of
// them; every one is a trade of "more resets accepted" against "a bad reading
// can now move the pose".
extern double wall_reset_cone_half_angle_deg;  // sensor FOV half-angle
extern double wall_reset_max_incidence_deg;    // reject past this beam/wall angle
extern double wall_reset_max_correction_in;    // reject a snap bigger than this
extern int    wall_reset_samples;              // readings to median together
extern double wall_reset_max_spread_in;        // reject if those readings disagree
extern double wall_reset_corner_margin_in;     // keep the beam this far off a corner
extern double wall_reset_max_speed_in_s;       // reject while translating faster
extern double wall_reset_max_omega_deg_s;      // reject while turning faster
extern bool wall_resets_enabled;               // false = skip every wall reset
extern double wall_reset_settle_msec;          // wait this long for the two above
extern double wall_reset_min_signal;           // objectRawSize floor, 0 disables
extern double wall_reset_max_range_in;         // longest range worth believing
extern double wall_reset_min_range_in;         // shortest range worth believing

// ============================================================================
// Monte Carlo Localization  (ours -- safe to rename; see motion/mcl.cpp)
// ============================================================================

// Compile-time bound on the particle arrays mcl.cpp keeps in static storage.
// NOT the tunable -- mcl_particles is, and it is clamped to this. Has to be a
// macro rather than an extern because it sizes arrays.
#define MCL_MAX_PARTICLES 300

extern int    mcl_particles;      // live particle count, clamped to the macro
extern double mcl_update_msec;    // filter period

// Motion (prediction) noise: how much the particle cloud spreads as it moves.
extern double mcl_noise_per_in;    // in of stddev per in traveled
extern double mcl_noise_per_deg;   // in of stddev per deg turned
extern double mcl_noise_floor_in;  // in of stddev every update regardless

// Measurement model and beam gates.
extern double mcl_sigma_in;          // base range stddev, in
extern double mcl_sigma_slope;       // extra stddev per in of range
extern double mcl_outlier_floor;     // uniform mixture weight, 0..1
extern double mcl_max_range_in;      // ignore readings past this
extern double mcl_max_incidence_deg; // skip a beam steeper than this
extern double mcl_corner_margin_in;  // skip a beam landing near a corner
extern double mcl_gate_short_in;     // reject a beam SHORTER than expected by more
extern double mcl_gate_long_in;      // reject a beam LONGER than expected by more

// Resampling and recovery.
extern double mcl_resample_neff_frac; // resample when Neff < frac * count
extern double mcl_inject_frac;        // particles re-scattered per resample
extern double mcl_inject_spread_in;   // stddev of that scatter
extern int    mcl_bad_updates_reseed; // consecutive lost updates before a wide re-seed

// Correction into the live pose.
extern double mcl_gain;           // fraction of error applied per update; 0 = shadow
extern double mcl_max_step_in;    // per-update correction cap, in
extern double mcl_seed_spread_in; // stddev when (re)seeding the cloud
extern double mcl_reseed_jump_in; // pose jump per update that means "setPos ran"
extern bool   mcl_log;            // CSV trace to the console
extern bool   mcl_replay_log;     // raw-input capture to the SD card

// ============================================================================
// Advanced motion tuning  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

extern bool heading_correction;  // hold heading while stationary
extern double heading_hold_integral_range_deg;  // correctHeading() integral window
extern bool dir_change_start;    // expect a direction change at the start of a move
extern bool dir_change_end;      // expect a direction change at the end of a move
extern double min_output;        // V, floor while chaining movements
extern double max_slew_accel_fwd, max_slew_decel_fwd;  // V per 10 ms
extern double max_slew_accel_rev, max_slew_decel_rev;  // V per 10 ms
extern double chase_power;       // boomerang aggressiveness
extern double stall_timeout_msec;  // give up after this long commanding volts
                                   // without the pose changing; 0 disables
extern bool motion_log;          // log every drive motion to the console
extern bool motion_log_csv;      // false = one line per move, true = full CSV too

// ============================================================================
// Motion loop and slew  (ours -- these were literals inside the motion code)
// ============================================================================

extern double motion_tick_msec;   // control-loop period, ms
extern double slew_unlimited;     // V per tick that means "no slew limit"
extern double chain_drive_volts;  // V a chained (exit=false) driveTo runs at

// ============================================================================
// PID controller internals  (see include/pid.h)
// ============================================================================

// The tick length ki and kd are expressed against, in SECONDS. Every PID
// normalises its measured interval to this, so a tick that ran long stops
// inflating the derivative. Gains are "per nominal tick" -- read the units note
// at the top of pid.h before changing it, because moving it rescales every ki
// and kd in this file.
extern double pid_nominal_tick_s;

// dt is clamped into this band before use. Below the floor the division
// amplifies encoder quantisation into nonsense; above the ceiling the loop was
// descheduled long enough that the sample says nothing about the present.
extern double pid_min_dt_s, pid_max_dt_s;

// First-order filter on the derivative. 1.0 = no filtering, which is the
// default. Lower it to cut encoder-quantisation noise at the cost of lag.
extern double pid_d_filter_alpha;

// ============================================================================
// Stall watchdog thresholds
// ============================================================================

extern double stall_min_volts;        // below this, not really being asked to move
extern double stall_min_vel_in_s;     // what counts as "not translating"
extern double stall_min_omega_deg_s;  // what counts as "not rotating"
extern double stall_window_msec;      // measurement window

// ============================================================================
// Turn PID envelope  (turnToAngle / swing / turnToPoint)
// ============================================================================

extern double turn_tolerance_deg;         // small-error arrival tolerance
extern double turn_big_tolerance_scale;   // big tolerance = small * this
extern double turn_settle_rate_deg_s;     // deg/s below which a turn is settled
extern double turn_integral_range_deg;    // turnToAngle / turnToPoint
extern double swing_integral_range_deg;   // swing wants a wider one
extern double swing_chain_tolerance_deg;  // chained swing hands over this close
extern double turn_integral_max_volts;    // V the turn integral may contribute
extern double turn_small_settle_msec, turn_big_settle_msec;
extern double turn_point_small_settle_msec, turn_point_big_settle_msec;

// ============================================================================
// Drive PID envelope  (driveTo / moveToPoint / boomerang / curveCircle)
// ============================================================================

extern double drive_tolerance_in;         // small-error arrival tolerance
extern double drive_big_tolerance_scale;  // big tolerance = small * this
extern double drive_settle_rate_in_s;     // in/s below which a drive is settled
extern double drive_integral_max_volts;
extern double drive_integral_range_in;
extern double drive_small_settle_msec, drive_big_settle_msec;
extern double heading_integral_range_deg;  // the heading PID inside a drive

// ============================================================================
// Point moves  (moveToPoint / boomerang)
// ============================================================================

extern double move_close_radius_in;        // stop chasing the bearing inside this
extern double move_cross_check_radius_in;  // only trust the crossing test inside this
extern double move_exit_tolerance_in;      // shifts the crossing plane; + exits early
extern double boom_arrive_radius_in;       // settling radius around the target
extern double boom_cross_check_radius_in;
extern double boom_exit_tolerance_in;
// Distance at which boomerang starts blending its heading target from the
// carrot bearing toward the commanded final angle.
extern double boom_blend_start_in;

// ============================================================================
// Arc moves  (curveCircle)
// ============================================================================

extern double curve_min_sweep_deg;    // below this a sweep is a no-op, not a lap
extern double curve_tolerance_in;     // arc-length arrival tolerance
extern double curve_big_tolerance_in;

// ============================================================================
// Odometry internals
// ============================================================================

extern double vel_min_dt_s;              // skip velocity samples faster than this
extern double odom_request_timeout_msec; // how long setPos/wall-reset wait for a tracker
extern double odom_heading_epsilon_rad;  // below this, a tick counts as straight
extern double odom_min_delta_in;         // below this, no movement to take a bearing from

// ============================================================================
// The live heading graph  (diagnostic only)
// ============================================================================

extern double graph_span_px;   // pixels the target angle is drawn at
extern int graph_draw_stride;  // draw one tick in this many

// ============================================================================
// Path following: velocity, feedforward, profile, Ramsete  (ours -- safe to
// rename; the library naming warning above stops here)
// ============================================================================

// Smoothing on the odometry-derived chassis velocity (robot_vel_in_s /
// robot_omega_deg_s in motor-control.h). 0..1; higher = less filtering.
extern double vel_filter_alpha;

// Drivetrain feedforward, produced by tuner::characterize() -- paste its output
// here. Linear terms are V, V/(in/s), V/(in/s^2); angular are V, V/(rad/s),
// V/(rad/s^2).
extern double drive_kS, drive_kV, drive_kA;
extern double drive_kS_ang, drive_kV_ang, drive_kA_ang;
extern double drive_kP_vel;  // V per (in/s) of per-side wheel velocity error

// Motion profile limits used by path::build(), in inches and seconds.
extern double path_max_vel, path_max_accel, path_max_decel, path_max_lat_accel;
extern double path_resolution_in;  // arc-length spacing of trajectory samples
extern double path_v_end;          // in/s, residual speed at the end of a path

// Which pose controller path::follow() tracks with, project-wide. A routine
// (autons.cpp's table) or a single path (follow()'s last argument) can override
// it -- path/follower.h. See docs/path-followers.md and docs/ltv-tuning.md.
extern Follower path_follower;

// Ramsete gains. NOTE THE UNITS ON b -- see tuning.cpp before touching it.
// Read only when path_follower == Follower::Ramsete.
extern double ramsete_b, ramsete_zeta;

// LTV tolerances -- what you tune instead of gains when path_follower is
// Follower::LTV. Each is "how much of this do I consider acceptable", so
// SMALLER = tighter tracking = hotter gain, on every one of them. INCHES,
// RADIANS and SECONDS; read the warning in tuning.cpp before pasting anything
// from a WPILib example. tuner::autotune() searches them.
extern double ltv_q_x;      // in, along-track (ahead/behind) error tolerance
extern double ltv_q_y;      // in, cross-track (left/right) error tolerance
extern double ltv_q_theta;  // rad, heading error tolerance
extern double ltv_r_v;      // in/s, linear correction effort we are willing to spend
extern double ltv_r_w;      // rad/s, angular correction effort we are willing to spend
extern double ltv_dt;       // s, discretization step -- match the follower loop

// Characterization test parameters. READ THE SPACE REQUIREMENTS at the top of
// tuner/sysid.cpp before running tuner::characterize(); it drives the robot the
// length of the field at increasing speed.
extern double sysid_quasi_ramp_v_s;      // V/s, linear voltage ramp rate
extern double sysid_quasi_ramp_ang_v_s;  // V/s, angular voltage ramp rate
extern double sysid_step_volts;          // V, dynamic step magnitude
extern double sysid_max_travel_in;       // in, hard travel abort
extern double sysid_min_wall_in;         // in, distance-sensor abort margin
extern bool   sysid_sd_capture;          // write every sample to the SD card

// ============================================================================
// Cascade lift  (ours -- safe to rename)
// ============================================================================
//
// Height is the median of the three cascade motors' encoders, each turned into
// inches by its own calibration, zeroed once in pre-auton. "deg" here is lift
// degrees: a cascade motor's degrees. See tuning.cpp.
extern double cascade_ref_in;             // in, the height the three readings below were taken at
extern double cascade_left_ref_deg;       // deg, left_cascade (PORT18) at cascade_ref_in, sign dropped
extern double cascade_mid_ref_deg;        // deg, mid_cascade (PORT13) at cascade_ref_in, sign dropped
extern double cascade_right_ref_deg;      // deg, right_cascade (PORT20) at cascade_ref_in, sign dropped
extern double cascade_bottom_deg;         // lift deg, at/below this every down command is refused
extern double cascade_top_deg;            // lift deg, at/above this every up command is refused
extern double cascade_move_tolerance_in;  // in, arrival band of a height move



// ============================================================================
// Claw  (ours -- safe to rename)
// ============================================================================

extern double claw_open_stop_torque_nm;   // N*m, the open state stops (hold) once the torque stays at/above this
extern double claw_torque_ignore_msec;    // ms, start of an open not judged (spin-up)
extern double claw_torque_confirm_msec;   // ms, how long the torque must stay over the line
extern double claw_close_msec;    // ms, reverse from fully open to shut: close() stops here, intake()'s rollers start here

// ============================================================================
// Toggle macro  (ours -- safe to rename)
// ============================================================================
//
// The B-button macro that turns the field's toggle mech to our alliance color.
// The sequence is in macros.h; each number is documented in tuning.cpp.

// Moving the lift, in lift degrees (0 = the floor, negative = past it).
extern double toggle_home_deg;            // deg, absolute 0: where every stroke starts and ends
extern double toggle_home_tolerance_deg;  // deg, how close to it counts as there, coming down
extern double toggle_stroke_deg;          // deg, where a stroke goes -- negative = past the floor, on purpose
extern double toggle_stroke_volts;        // V, out to toggle_stroke_deg
extern double toggle_home_volts;          // V, back to absolute 0 (and the first move home)
extern double toggle_home_msec;           // ms, time limit of the first move home
extern double toggle_stroke_msec;         // ms, time limit of each move in a stroke

// ============================================================================
// Driver control  (ours -- safe to rename)
// ============================================================================

extern double driver_stick_to_volts;  // stick counts [-100,100] -> volts
extern double driver_stick_deadband;  // counts below this read as zero
extern double button_poll_msec;       // poll interval for every button watcher

// Where the robot is assumed to be standing when driver control starts. Only
// matters for the odom readout during a driver practice run -- a real match
// seeds the pose in the auton instead.
extern double driver_start_x, driver_start_y, driver_start_heading;

// ============================================================================
// Path follower internals  (ours -- safe to rename)
// ============================================================================

// Bands below which the static-friction feedforward fades out linearly instead
// of switching sign. See the softSgn note in path/ramsete.cpp.
extern double ff_kS_band_in_s;   // in/s, linear
extern double ff_kS_band_rad_s;  // rad/s, angular

// Battery compensation clamp. Never scales DOWN -- see path/ramsete.cpp.
extern double batt_comp_min, batt_comp_max;

// The follower only arms the stall watchdog where the profile expects real
// motion, in in/s of reference speed. A corner deliberately slowed to 5 in/s
// otherwise looks exactly like a stall.
extern double follow_stall_min_ref_v;

// LTV gain-table solve. See path/ltv.cpp.
extern double ltv_table_v_min;  // in/s, slowest row of the table
extern int    ltv_solve_max_iter;

// Characterization binning. See tuner/sysid.cpp.
extern double sysid_band_width_in_s;

// ============================================================================
// PID autotuner  (tuner/pidtune.cpp -- ours, safe to rename)
// ============================================================================

// The scoring move for each mode.
extern double pidtune_turn_angles_deg[6]; // deg, every turn a turn trial performs;
                                          // the list ends at the first 0
extern double pidtune_drive_in;       // in, the distance each drive trial covers
extern double pidtune_move_limit_msec;// per-trial time limit handed to the move

// How long after the move STARTS the score window runs, in ms. A move that
// finishes early is charged for the remainder at the error it stopped on -- see
// the tail term in pidtune.cpp -- so "arrive fast but two inches short" cannot
// win by simply ending sooner.
extern double pidtune_window_msec;

// The band |error| must hold to count as settled: inches for a drive, degrees
// for a turn. Diagnostic only; the ITAE score does not read it.
extern double pidtune_settle_band_in;
extern double pidtune_settle_band_deg;

// Pause between trials, ms -- long enough for the drivetrain to actually stop
// and the velocity filter to catch up before the next one is scored.
extern double pidtune_settle_pause_msec;

// Identical runs used to measure the noise floor. No candidate is ever accepted
// unless it beats the incumbent by more than the spread of these.
extern int pidtune_baseline_runs;

// Re-run the best configuration every this many trials to check the robot has
// not drifted out from under the scores. 0 disables.
extern int pidtune_drift_every;

// Heading mode: how far off-heading the robot is deliberately started, in
// degrees. A perfectly straight drive gives the heading loop nothing to do and
// every gain scores the same, so the trial injects a real step for it to reject.
extern double pidtune_heading_offset_deg;

// Turn and drive modes: how much of the score is WHEN THE MOVE'S OWN "arrived"
// EXIT FIRED, against how much is the ITAE. 0 = ITAE only (the old score),
// 1 = exit time only. A move that never arrives is charged the full
// pidtune_move_limit_msec. The heading mode ignores it.
extern double pidtune_arrival_weight;


// Search bounds. Sanity rails, not opinions -- a search that keeps hitting one
// is telling you the good value is outside the range, and it says so.
extern double pidtune_kp_lo, pidtune_kp_hi;
extern double pidtune_ki_lo, pidtune_ki_hi;
extern double pidtune_kd_lo, pidtune_kd_hi;

// PID data recorder (tuner/pid-data.cpp) -- records, does not tune.
extern double piddata_turn_angles_deg[8]; // deg, ends at the first 0
extern double piddata_drive_in[8];        // in, ends at the first 0
extern int piddata_repeats;
extern double piddata_move_limit_msec;
extern double piddata_pause_msec;
extern bool piddata_print_each_move;        // print each move as it ends
extern int piddata_print_burst;             // rows printed per 10 ms
extern int piddata_max_ticks;               // ticks kept in RAM for the run

// ============================================================================
// Tracker offset calibration  (tuner/trackers.cpp -- ours, safe to rename)
// ============================================================================

extern double tracker_cal_turn_deg;        // deg per pass
extern double tracker_cal_volts;           // V per side while spinning
extern double tracker_cal_slow_volts;      // V for the final approach
extern double tracker_cal_slow_deg;        // deg from the end to slow down
extern double tracker_cal_settle_msec;     // ms, settle before reading
extern double skills_horizontal_tracker_dist_from_center;  // in, skills only: the pre-2026-12-05 offsets it was tuned on
extern double skills_vertical_tracker_dist_from_center;
extern double tracker_cal_max_spread_in;   // in, CW/CCW disagreement that warns
extern double sensor_cal_front_to_back_in;  // in, tape: front sensor face to back sensor face (0 = not measured)
extern double sensor_cal_left_to_right_in;  // in, tape: left sensor face to right sensor face (0 = not measured)
extern double sensor_cal_back_to_center_in; // in, wall to center with the back on the wall; only without a tape number
extern double sensor_cal_drive_in;          // in, how far off the wall the readings are taken
extern double sensor_cal_max_spread_in;     // in, per-sensor sample spread that warns

// ============================================================================
// Match-day defaults  (ours -- safe to rename)
// ============================================================================

// What runs, and which alliance we are, if nobody touches the selector screen.
extern Routine default_routine;
extern Alliance default_alliance;

// Read by nothing since the 2026-09-22 rebuild: the selector always runs, its
// taps always count, and the debug-only routines run through default_routine
// whatever this says. At a competition, make default_routine a match routine.
extern bool debug;

// ============================================================================
// SD card  (optional equipment -- see the section in config/tuning.cpp)
// ============================================================================

extern bool sd_images;  // load the brain-screen artwork from the card

#endif // __TUNING_H__
