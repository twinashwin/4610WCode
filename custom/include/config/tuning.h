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
extern double wall_reset_settle_msec;          // wait this long for the two above
extern double wall_reset_min_signal;           // objectRawSize floor, 0 disables
extern double wall_reset_max_range_in;         // longest range worth believing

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
extern bool motion_log;          // CSV-trace every drive motion to the console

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
// Cascade height moves  (ours -- safe to rename)
// ============================================================================

// How cascade::moveTo() runs. False (the default) is bang-bang on the lidar:
// full speed toward the target until the height is inside the arrival band,
// then stop(hold) -- no gains and nothing to tune. True restores the height
// PID below. See tuning.cpp.
extern bool cascade_pid_moves;

extern double cascade_move_volts;         // V, default speed of a lift move
extern double cascade_move_tolerance_in;  // in, arrival band of a bang-bang move

// ============================================================================
// Cascade lift PID gains  (ours -- safe to rename)
// ============================================================================
//
// Read only while cascade_pid_moves is set.

extern double cascade_kp, cascade_ki, cascade_kd;
extern double cascade_kf;  // V, constant gravity feedforward (+ pushes up)

// ----- The lidar -----
//
// A BOTTOM DETECTOR. The beam loses the lift after about three inches of travel,
// so the sensor answers "is it on the floor" and nothing else; everything above
// that is open loop, driven by cascade::moveFor() on a time. See tuning.cpp.

extern double cascade_lidar_invalid_mm;  // reading at/above this = "sees nothing"
extern double cascade_lidar_max_in;      // how far up the beam can still see the lift
extern double cascade_lidar_min_size;    // weakest return that can be the lift

// ----- Travel limits and the bottom -----
extern double cascade_max_height_in;     // software ceiling on a move
extern double cascade_pin_height_in;     // in, where dropToPin() puts the claw
extern double cascade_bottom_stop_in;    // the floor, as the lidar reads it
extern double cascade_bottom_arrive_in;  // slack when a move ends on the bottom

// ----- The height PID's envelope (gains are cascade_kp/ki/kd above) -----
extern double cascade_integral_max_volts;
extern double cascade_integral_range_in;
extern double cascade_tolerance_in, cascade_big_tolerance_in;
extern double cascade_small_settle_msec, cascade_big_settle_msec;
extern double cascade_settle_rate_in_s;   // in/s below which the lift is settled

// ----- Driver control -----
//
// (cascade_manual_volts is gone: the driver's L1/L2 are full power always, and
// that 12 lives in manualControl() now. See tuning.cpp.)
extern double cascade_drop_grace_msec;   // dropToPin's wall-clock safety margin

// The Y macro: hold Y and the lift parks at cascade_seek_height_in, closed loop
// on the lidar. The only driver control that reads the sensor -- which is also
// why the target has to stay inside cascade_lidar_max_in. See tuning.cpp.
extern double cascade_seek_height_in;     // in, where Y parks the lift
extern double cascade_seek_band_in;       // in, arrival band -- stop and hold
extern double cascade_seek_slow_in;       // in, how close before it crawls
extern double cascade_seek_slow_volts;    // V, the crawl
extern double cascade_seek_blind_msec;    // ms, cap on a blind descent

// Raw mode: L1/L2 drive the motors directly, with every lift check off. Set for
// the whole match, not bound to a button. See tuning.cpp before using it -- in
// raw mode the driver is the only bottom stop there is.
extern bool cascade_raw_mode;

// ============================================================================
// Color sort  (ours -- safe to rename)
// ============================================================================

// Hue-band edges, degrees. Red is TWO ranges because hue wraps through zero --
// see the note in tuning.cpp before moving any of them.
extern double colorsort_red_max_hue;     // <= this -> Red
extern double colorsort_red_min_hue;     // >= this -> Red too (the wrap side)
extern double colorsort_yellow_max_hue;  // up to this -> Yellow; above -> Blue

// Reading BOTH ends of a two-tone pin as it crosses the sensor.
extern double colorsort_integration_msec;   // optical sensor integration window
extern double colorsort_lead_settle_msec;   // let the sensor fill before believing it
extern int    colorsort_confirm_ticks;      // agreeing samples before a band counts
extern double colorsort_read_max_msec;      // ceiling on one crossing read
extern double colorsort_read_power_pct;     // intake power while reading a crossing

// Which END of each pin type we want LEADING, per sort mode. PieceColor::None
// in a cell means "never flip this pin type". See the table in tuning.cpp.
//
// One row per real pin type. Has to be a macro rather than an extern for the
// same reason as WALL_RESET_MAX_SAMPLES above -- it sizes an array -- and
// because the rest of tuning.cpp is deliberately non-const, so there is no
// `const int` there to take the count from.
#define COLORSORT_PIN_TYPES 4
extern PinPolicy colorsort_policy[COLORSORT_PIN_TYPES];

// The flip sequence. Tune here if pieces jam, flip twice, or fail to seat.
extern double colorsort_slow_power_pct, colorsort_slower_power_pct;
extern double colorsort_flip_trigger_mm;    // post_flip_sensor "piece has arrived"
extern double colorsort_wait_to_flip_msec;
extern double colorsort_slow_to_slower_msec;
extern double colorsort_reverse_power_pct, colorsort_reverse_msec;
extern double colorsort_swap_settle_msec;
extern double colorsort_postflip_fwd_power_pct, colorsort_postflip_fwd_msec;
extern double colorsort_postflip_rev_power_pct, colorsort_postflip_rev_msec;
extern double colorsort_time_limit_msec;    // give up on one sort attempt
extern double colorsort_ignore_window_msec; // suppress re-detection after a flip
extern double colorsort_default_power_pct;  // intake power when not intervening
extern bool   colorsort_log;                // console trace; off for competition
extern double colorsort_tick_msec;          // sorter/timer/watchdog loop period
extern double colorsort_monitor_tick_msec;  // read-only monitor, samples faster

// ============================================================================
// Intake  (ours -- safe to rename)
// ============================================================================

extern double intake_reverse_power_pct;  // the unjam/eject button
extern double intake_load_tick_msec;     // loadUntilPiece poll interval
extern int    intake_load_confirm_ticks; // consecutive sightings before believing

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
extern double pidtune_turn_deg;       // deg, the turn each turn trial performs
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

// Cascade mode: the two heights it cycles between, in lidar inches. The low one
// must stay clear of the bottom stop -- a move that ends on the floor scores the
// floor, not the gains -- and the high one below cascade_lidar_max_in. The
// routine refuses to run otherwise, and also refuses while cascade_pid_moves is
// false, since then there are no gains in the loop to tune.
extern double pidtune_cascade_low_in, pidtune_cascade_high_in;

// Search bounds. Sanity rails, not opinions -- a search that keeps hitting one
// is telling you the good value is outside the range, and it says so.
extern double pidtune_kp_lo, pidtune_kp_hi;
extern double pidtune_ki_lo, pidtune_ki_hi;
extern double pidtune_kd_lo, pidtune_kd_hi;
extern double pidtune_kf_lo, pidtune_kf_hi;  // cascade gravity feedforward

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

// ============================================================================
// SD card  (optional equipment -- see the section in config/tuning.cpp)
// ============================================================================

extern bool sd_images;  // load the brain-screen artwork from the card

#endif // __TUNING_H__
