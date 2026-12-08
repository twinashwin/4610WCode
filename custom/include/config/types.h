/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/types.h                                                            */
/*                                                                            */
/*  The handful of small enums that more than one part of the codebase needs  */
/*  to name. They live here, on their own, so that (for example) tuning.h can  */
/*  declare a default auton routine without having to include autons.h.       */
/*                                                                            */
/*  This header deliberately includes nothing at all. Keep it that way -- it  */
/*  is what makes it safe for anything to include it.                         */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TYPES_H__
#define __TYPES_H__

// Which alliance we are playing this match. Picked on the selector screen (the
// big RED / BLUE chooser, then the pill in the tab bar); default_alliance in
// config/tuning.cpp until somebody taps. The toggle macro (macros.h, B) turns
// the field's toggle mech to this color.
enum class Alliance {
  Red,
  Blue
};

// Which pose controller path::follow() uses to track a trajectory. Both are
// built and both work; see docs/path-followers.md for what separates them and
// docs/ltv-tuning.md for tuning LTV in depth.
//
// The choice can be made at three levels -- one path, one routine, or the whole
// project -- and path/follower.h owns the rule for which one wins.
enum class Follower {
  Ramsete,
  LTV,

  // NOT a controller. It means "I have no opinion, ask the level above me",
  // and it is what makes the three-level chain work: the routine table in
  // autons.cpp and follow()'s override argument both say this when they do not
  // care, which is the normal case for nearly everything.
  //
  // Never put this in `path_follower` (config/tuning.cpp) -- that is the top
  // level, so there is nothing above it to ask. path::resolveFollower() treats
  // it as LTV there and prints a one-off complaint.
  Default
};

// Every autonomous routine that can be selected. The order here is the order
// the routines appear on the selector screen. To add a routine: add a value
// here, write the function in autons.cpp, and add one row to the routine table
// at the top of that file -- nothing else needs to change.
enum class Routine {
  Skills,         // programming skills
  SAWP,           // solo autonomous win point
  CloseWallCups,  // close quadrant: 2 wall cups
  CloseLineCups,  // close quadrant: 2 line cups
  FarWallCups,    // far quadrant: 2 wall cups
  FarLineCups,    // far quadrant: 2 line cups
  Elims1,         // elims, TBD
  Elims2,         // elims, TBD
  Elims3,         // elims, TBD
  Toggle,         // the default routine

  // --- DEBUG-ONLY, deliberately absent from the table in autons.cpp ---
  //
  // The selector grid holds exactly 10 cells and the table above fills all 10.
  // These are dispatched by a switch in autons::run() before the table is
  // consulted, so they need no cell and the selector geometry is untouched.
  //
  // They are reached by setting default_routine in config/tuning.cpp, which is
  // deliberate: most of them drive the robot at speed across a large area, and
  // none of them belong one mis-tap away on a competition screen.
  TrackingTest,   // odometry sanity check: prints pose forever
  TuneDrive,      // PID tuning: drive forward 48"
  TuneTurn,       // PID tuning: turn / moveToPoint accuracy
  TuneTrackers,   // tracking-wheel offsets: spins in place, prints the numbers
  TuneSysId,      // drivetrain characterization -- kS/kV/kA, linear and angular
  TuneRamsete,    // coarse b/zeta sweep on a fixed S-curve
  TuneLTV,        // coarse LTV tolerance sweep, the 90-second version
  TuneAutoLTV,    // the FULL automated LTV tune -- ~4 min, unattended
  TunePidTurn,    // automated turn_kp/ki/kd search -- ~3 min, needs no space
  TunePidHeading, // automated heading_correction_* search -- ~4 min, needs a lane
  TunePidDrive,   // automated distance_kp/ki/kd search -- ~4 min, needs a lane
  PathTest,       // build and follow one demo trajectory
  TuneSensors,    // wall distance sensor offsets: back on a wall, prints the numbers
  PidDataTurn,    // records every tick of a set of turns in place, prints it at the end
  PidDataDrive    // the same for straight drives -- needs a ~5 ft lane
};

#endif // __TYPES_H__
