// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: externs matching tuning-removed.cpp

// ---- from custom/include/config/tuning.h lines 307-370 ----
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

// ---- from custom/include/config/tuning.h lines 372-413 ----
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

// ---- from custom/include/config/tuning.h lines 415-421 ----
// ============================================================================
// Intake  (ours -- safe to rename)
// ============================================================================

extern double intake_reverse_power_pct;  // the unjam/eject button
extern double intake_load_tick_msec;     // loadUntilPiece poll interval
extern int    intake_load_confirm_ticks; // consecutive sightings before believing

// ---- from custom/include/config/tuning.h lines 497-502 ----
// Cascade mode: the two heights it cycles between, in lidar inches. The low one
// must stay clear of the bottom stop -- a move that ends on the floor scores the
// floor, not the gains -- and the high one below cascade_lidar_max_in. The
// routine refuses to run otherwise, and also refuses while cascade_pid_moves is
// false, since then there are no gains in the loop to tune.
extern double pidtune_cascade_low_in, pidtune_cascade_high_in;

// ---- from custom/include/config/tuning.h lines 509-509 ----
extern double pidtune_kf_lo, pidtune_kf_hi;  // cascade gravity feedforward

// ---- from custom/include/config/tuning.h lines 515-517 ----
// What runs / what color we sort for if nobody touches the selector screen.
extern Routine default_routine;
extern Alliance default_alliance;
