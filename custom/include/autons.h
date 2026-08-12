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
/*    3. add one row to the table at the top of autons.cpp                     */
/*  The selector picks it up automatically -- there is no fourth step.         */
/*                                                                            */
/*  Routines drive the robot through the template library directly             */
/*  (driveTo, turnToAngle, moveToPoint, boomerang, swing, setPos, and the      */
/*  resetPosition* wall snaps) -- see include/motor-control.h.                 */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __AUTONS_H__
#define __AUTONS_H__

#include "config/types.h"

namespace autons {

// One row of the routine table: what it is called, and how to run it.
struct Entry {
  Routine id;
  const char* name;  // shown on the selector screen; keep it short enough to
                     // fit a 240 px cell (about 18 characters at mono20)
  void (*run)();
};

extern const Entry table[];
extern const int count;

// Run a routine by id. Does nothing if the id is not in the table.
void run(Routine id);

// The display name for a routine id, or "?" if it is not in the table.
const char* name(Routine id);

// ===== The routines themselves =====

// Right-side qualification match auton. Starts at (63, 6.5) facing 90.
void qualRight();

// Autonomous win point. Starts at (12, -60) facing 180.
void awpAuto();

// Top cup auton. Starts at (60, 4) facing 270, backed against the wall.
void topCup();

// Bottom cup auton. Starts at (60, 4) facing 270, backed against the wall.
void bottomCup();

// One goal on each cup. Starts at (60, 4) facing 270, backed against the wall.
void oneEach();

// Programming skills run.
void skills1();

// Odometry sanity check: prints the pose to the console every 3 seconds,
// forever. Push the robot around by hand and watch the numbers track.
void trackingTest();

// PID tuning harness. Zeroes the pose, runs one test move, then reports where
// the robot thinks it ended up.
//   mode 1: drive PID    -> forward 48"
//   mode 2: turn PID     -> moveToPoint accuracy check
//   mode 3: cascade PID  -> up / down / relative / full travel / home
// Gains and the tuning procedure are in config/tuning.cpp.
void calibratePID(int mode);

}  // namespace autons

#endif // __AUTONS_H__
