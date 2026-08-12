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
  TuneCascade     // PID tuning: cascade lift up/down/relative sequence
};

// Color of a game piece as read by the intake optical sensors.
// `None` means nothing is close enough to the sensors to classify.
enum class PieceColor {
  None,
  Red,
  Yellow,
  Blue
};

#endif // __TYPES_H__
