/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  autons.h                                                                  */
/*                                                                            */
/*  Every autonomous routine, plus the table that lets the selector list them  */
/*  and run one by name.                                                      */
/*                                                                            */
/*  TO ADD A ROUTINE                                                          */
/*    1. add a value to `enum class Routine` in config/types.h                 */
/*    2. declare it below and write it in autons.cpp                           */
/*    3. add one row to the table at the top of autons.cpp -- four columns,    */
/*       and the fourth is Follower::Default unless you have a reason          */
/*  The selector picks it up automatically -- there is no fourth step.         */
/*                                                                            */
/*  Routines drive the robot through the template library directly             */
/*  (driveTo, turnToAngle, moveToPoint, boomerang, swing, setPos) -- see       */
/*  include/motor-control.h.                                                  */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __AUTONS_H__
#define __AUTONS_H__

#include "config/types.h"

namespace autons {

// One row of the routine table: what it is called, how to run it, and which
// path follower it wants.
struct Entry {
  Routine id;
  const char* name;  // shown on the selector screen; keep it short enough to
                     // fit a 240 px cell (about 18 characters at mono20)
  void (*run)();

  // Which pose controller every path::follow() inside this routine uses.
  //
  // Follower::Default -- what almost every row should say -- means "whatever
  // `path_follower` in config/tuning.cpp is set to", i.e. exactly the behaviour
  // this project had before the column existed. Name a controller here only
  // when THIS routine specifically wants the other one, and write down why:
  // the two are not ranked, they just fail differently. run() installs it for
  // the duration of the routine and removes it afterwards.
  //
  // See docs/path-followers.md for how to decide, and path/follower.h for how
  // this interacts with a per-path override on the follow() call itself.
  Follower follower;
};

extern const Entry table[];
extern const int count;

// Run a routine by id. Does nothing if the id is not in the table.
void run(Routine id);

// The display name for a routine id, or "?" if it is not in the table.
const char* name(Routine id);

// ===== The routines themselves =====

// The ten selector slots, in table order. skills() is written (route and
// tuning notes in docs/skills.md); the other nine are empty until written, and
// the routines they replaced are in archive/custom/src/autons-2026-11-16.cpp.
void skills();         // programming skills
void sawp();           // solo autonomous win point (notes: docs/sawp.md)
void closeWallCups();  // close quadrant: 2 wall cups
void closeLineCups();  // close quadrant: 2 line cups
void farWallCups();    // far quadrant: 2 wall cups
void farLineCups();    // far quadrant: 2 line cups
void elims1();         // elims, TBD
void elims2();         // elims, TBD
void elims3();         // for now "Skills B": skills from delivery 6 on (test)
void toggle();         // the default (default_routine in config/tuning.cpp)

// ===== Debug-only, reached through default_routine =====

// Odometry sanity check: prints the pose to the console every 3 seconds,
// forever. Push the robot around by hand and watch the numbers track.
void trackingTest();

// PID tuning harness. Zeroes the pose, runs one test move, then reports where
// the robot thinks it ended up.
//   mode 1: drive PID    -> forward 48"
//   mode 2: turn PID     -> moveToPoint accuracy check
// Gains and the tuning procedure are in config/tuning.cpp.
void calibratePID(int mode);

}  // namespace autons

#endif // __AUTONS_H__
