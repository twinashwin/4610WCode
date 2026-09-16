/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/types.h                                                            */
/*                                                                            */
/*  The handful of small enums that more than one part of the codebase needs  */
/*  to name. They live here, on their own, so that (for example) tuning.h can  */
/*  declare a default auton routine without having to include autons.h, and   */
/*  autons.h can talk about alliance color without including selector.h.      */
/*                                                                            */
/*  This header deliberately includes nothing at all. Keep it that way -- it  */
/*  is what makes it safe for anything to include it.                         */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TYPES_H__
#define __TYPES_H__

// Which alliance we are playing on this match. Picked on the first selector
// screen; seeds which game-piece color the color sorter keeps.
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
  QualRight,      // right-side qualification match auton
  AWP,            // autonomous win point
  TopCup,         // top-side cup auton
  BottomCup,      // bottom-side cup auton
  OneEach,        // one goal on each cup
  Skills,         // programming skills run
  TrackingTest,   // odometry sanity check: prints pose forever
  TuneDrive,      // PID tuning: drive forward 48"
  TuneTurn,       // PID tuning: turn / moveToPoint accuracy
  TuneCascade,    // PID tuning: cascade lift up/down/relative sequence

  // --- DEBUG-ONLY, deliberately absent from the table in autons.cpp ---
  //
  // The selector grid holds exactly 10 cells and the table above fills all 10.
  // These are dispatched by a switch in autons::run() before the table is
  // consulted, so they need no cell and the selector geometry is untouched.
  //
  // They are reachable ONLY by setting debug = true and default_routine in
  // config/tuning.cpp, which is deliberate: all of them drive the robot at
  // speed across a large area, and none of them belong one mis-tap away on a
  // competition screen.
  TuneSysId,      // drivetrain characterization -- kS/kV/kA, linear and angular
  TuneRamsete,    // coarse b/zeta sweep on a fixed S-curve
  TuneLTV,        // coarse LTV tolerance sweep, the 90-second version
  TuneAutoLTV,    // the FULL automated LTV tune -- ~4 min, unattended
  TunePidTurn,    // automated turn_kp/ki/kd search -- ~90 s, needs no space
  TunePidHeading, // automated heading_correction_* search -- ~4 min, needs a lane
  TunePidDrive,   // automated distance_kp/ki/kd search -- ~4 min, needs a lane
  TunePidCascade, // automated cascade_kp/kf/ki/kd search -- ~4 min, lift moves
  PathTest        // build and follow one demo trajectory
};

// Color of a game piece as read by the intake optical sensors.
// `None` means nothing is close enough to the sensors to classify.
enum class PieceColor {
  None,
  Red,
  Yellow,
  Blue
};

// The four two-tone pins in play. Derived from the SET of color bands the
// optical sensor confirms during one crossing, so it does not depend on which
// end arrived first. `Unknown` means the crossing did not produce a readable
// pair -- the sorter passes those through untouched rather than guessing.
enum class PinType {
  Unknown,
  RedBlue,
  YellowBlue,
  YellowRed,
  YellowYellow
};

// One row of the flip policy: for this pin type, which end do we want to be
// LEADING once the pin is through the intake.
//
// PieceColor::None means "leave this pin type alone, never flip it".
// A color that is not one of this pin's two ends is a misconfiguration; the
// sorter logs it and passes the pin through rather than flipping pointlessly.
//
// The table itself is colorsort_policy[] in config/tuning.cpp.
struct PinPolicy {
  PinType type;
  PieceColor red_alliance;   // used when the sorter is keeping Red
  PieceColor blue_alliance;  // ...Blue
  PieceColor neutral;        // ...Yellow (the driver's Y-button mode)
};

#endif // __TYPES_H__
