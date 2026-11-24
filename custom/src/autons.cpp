/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  autons.cpp                                                                */
/*                                                                            */
/*  Every autonomous routine, the table the selector reads, and                */
/*  runAutonomous() -- the entry point the competition switch calls.           */
/*                                                                            */
/*  FIELD COORDINATES are inches from the center of the field, with +Y toward  */
/*  the far side and +X to the right. Headings are degrees, 0 = facing +Y,     */
/*  increasing clockwise. A routine's first job is always to tell odometry     */
/*  where it is starting with setPos(), because everything after that is       */
/*  relative to it.                                                           */
/*                                                                            */
/*  A note on the motion calls, all from include/motor-control.h:              */
/*    driveTo(inches, ms)              straight line                          */
/*    turnToAngle(deg, ms)             turn in place, the short way           */
/*    turnToAngle(deg, side, ms)       ...always turning right or left        */
/*    moveToPoint(x, y, dir, ms)       drive to a coordinate; dir 1 = forward, */
/*                                     -1 = backward                          */
/*    boomerang(x, y, dir, angle, ...) arrive at a coordinate on a heading     */
/*    swing(deg, side, dir, ms)        turn around one side of the drive       */
/*    swingToPoint(x, y, dir, side, ms) swing until facing a coordinate        */
/*    curveCircle(deg, radius, dir, ms) arc on a fixed radius to a heading;    */
/*                                     +radius = center on the robot's right;  */
/*                                     see docs/curve-circle.md                */
/*  The trailing `exit` argument on several of them means "settle before       */
/*  returning"; passing false chains straight into the next movement.          */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "pid.h"
#include "utils.h"
#include "autons.h"
#include "selector.h"
#include "telemetry.h"
#include "subsystems/cascade.h"
#include "subsystems/chassis.h"
#include "subsystems/claw.h"
#include "path/trajectory.h"
#include "path/ramsete.h"
#include "path/ltv.h"
#include "path/follower.h"
#include "tuner/sysid.h"
#include "tuner/sweep.h"
#include "tuner/autotune.h"
#include "tuner/pidtune.h"
#include "tuner/trackers.h"
#include <cmath>

namespace autons {

// ============================================================================
// PID tuning wrappers
//
// The table needs plain void() functions, so each tuning mode gets one.
// ============================================================================

static void tuneDrive() { calibratePID(1); }
static void tuneTurn() { calibratePID(2); }
static void tuneTrackers() { tuner::calibrateTrackerOffsets(); }

/*
 * pathTest
 */
static void pathTest() {
  setPos(0, -60, 0);
  correct_angle = 0;

  const path::Waypoint route[] = {
    { 0,  -60, 0, 0 },
    { 24, -24, 0, 0 },
    { 0,   12, 0, 0 },
  };

  path::Limits lim = path::defaultLimits();
  path::Trajectory& tr = path::build(route, 3, lim, 1);

  path::print(tr);
  if (path_follower == Follower::LTV) path::ltvPrintTable();
  if (!tr.ok) return;

  path::follow(tr, 6000, false, 12, 3);
  moveToPoint(0, 12, 1, 1200);
}

// ============================================================================
// The routine table
//
// This is the list the selector screen draws, in this order. The grid in
// selector.cpp holds 10 cells and this table fills all 10 -- the next routine
// means growing GRID_ROWS there first. Tracking and the PID / odom tuners are
// not here: they are dispatched by run() below, reached through
// default_routine in config/tuning.cpp.
//
// The fourth column is which path follower the routine drives its trajectories
// with. Follower::Default means "whatever `path_follower` in config/tuning.cpp
// says", which is what every row says today and what nearly every row should
// keep saying -- a routine that names a controller is making a claim about
// itself, and an unexplained one is worse than none. When you do change one,
// put the reason on the row. docs/path-followers.md is the how-to-decide.
// ============================================================================

const Entry table[] = {
    {Routine::Skills,        "Skills",        skills,        Follower::Default},
    {Routine::SAWP,          "SAWP",          sawp,          Follower::Default},
    {Routine::CloseWallCups, "Close: 2 Wall", closeWallCups, Follower::Default},
    {Routine::CloseLineCups, "Close: 2 Line", closeLineCups, Follower::Default},
    {Routine::FarWallCups,   "Far: 2 Wall",   farWallCups,   Follower::Default},
    {Routine::FarLineCups,   "Far: 2 Line",   farLineCups,   Follower::Default},
    {Routine::Elims1,        "Elims 1",       elims1,        Follower::Default},
    {Routine::Elims2,        "Elims 2",       elims2,        Follower::Default},
    {Routine::Elims3,        "Elims 3",       elims3,        Follower::Default},
    {Routine::Toggle,        "Toggle",        toggle,        Follower::Default},
};

const int count = sizeof(table) / sizeof(table[0]);

void run(Routine id) {
  // The debug-only routines are dispatched here rather than added to the table,
  // so the table stays within the 10 rows the selector grid can draw. See
  // the comment on these values in config/types.h.
  //
  // None of them gets a routine-level follower, deliberately. The tuners each
  // force the controller they are measuring and restore it themselves, and
  // pathTest() is the A/B harness -- it is supposed to show you whatever
  // `path_follower` is currently set to.
  switch (id) {
    case Routine::TrackingTest: trackingTest();        return;
    case Routine::TuneDrive:    tuneDrive();           return;
    case Routine::TuneTurn:     tuneTurn();            return;
    case Routine::TuneTrackers: tuneTrackers();        return;
    case Routine::TuneSysId:    tuner::characterize(); return;
    case Routine::TuneRamsete:  tuner::sweepRamsete(); return;
    case Routine::TuneLTV:      tuner::sweepLTV();     return;
    case Routine::TuneAutoLTV:  tuner::autotune();     return;
    case Routine::TunePidTurn:    tuner::tunePidTurn();    return;
    case Routine::TunePidHeading: tuner::tunePidHeading(); return;
    case Routine::TunePidDrive:   tuner::tunePidDrive();   return;
    case Routine::PathTest:     pathTest();            return;
    default: break;
  }
  for (int i = 0; i < count; i++) {
    if (table[i].id == id) {
      // Installed for exactly as long as the routine runs. The scope object is
      // what guarantees the next thing to drive a path does not inherit this
      // routine's choice -- including when the routine returns early, or the
      // field cuts the autonomous period off in the middle of it.
      path::FollowerScope follower(table[i].follower);
      table[i].run();
      return;
    }
  }
}

const char* name(Routine id) {
  // Matching names for the off-table routines, so the controller readout says
  // what is about to run instead of "?".
  switch (id) {
    case Routine::TrackingTest: return "Tracking";
    case Routine::TuneDrive:    return "Tune: Drive";
    case Routine::TuneTurn:     return "Tune: Turn";
    case Routine::TuneTrackers: return "Tune: Odom";
    case Routine::TuneSysId:    return "Tune: SysId";
    case Routine::TuneRamsete:  return "Tune: Ramsete";
    case Routine::TuneLTV:      return "Tune: LTV";
    case Routine::TuneAutoLTV:  return "Tune: LTV Auto";
    case Routine::TunePidTurn:    return "Tune: Turn PID";
    case Routine::TunePidHeading: return "Tune: Heading PID";
    case Routine::TunePidDrive:   return "Tune: Drive PID";
    case Routine::PathTest:     return "Path Test";
    default: break;
  }
  for (int i = 0; i < count; i++) {
    if (table[i].id == id) return table[i].name;
  }
  return "?";
}

// ============================================================================
// Match routines
//
// One per selector cell, in table order. All ten are empty slots: the
// routines that were here until 2026-11-16 are in
// archive/custom/src/autons-2026-11-16.cpp, written for the old drive
// direction and the old claw.
// ============================================================================

/*
 * skills
 */
void skills() {
  setPos(-68, -9, 90);


  cascade::moveTo(10, 1000);
  moveToPoint(-48, -24, 1, 1000);
  cascade::moveTo(0, 1000);
  wait(750, msec); 
  claw::score();
  wait(250, msec);
  driveTo(-12, 1000);
  turnToAngle(90, 1000);
  moveToPoint(-35, -10.5, 1, 1000, false);
  swingToPoint(-24, -24, 1, left, 1000, false);
  claw::grabOnSight(true);
  moveToPoint(-24, -24, 1, 1000);
  turnToPoint(-48, -24, 1, 1000);
  cascade::moveTo(10, 1000);
  moveToPoint(-48, -24, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000, false);
  turnToPoint(-48, -48, 1, 1000);
  claw::grabOnSight(true);
  moveToPoint(-48, -48, 1, 1000);
  turnToPoint(-48, -24, 1, 1000);
  cascade::moveTo(15, 1500);
  moveToPoint(-48, -24, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-24, 1000);
  turnToAngle(270, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);
  driveTo(-10, 1000);
  claw::stop();
  turnToPoint(-48, -24, 1, 1000);
  cascade::moveTo(20, 1500);
  moveToPoint(-48, -24, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000);
  turnToPoint(-64, -24, 1, 1000);
  claw::intake();

  moveToPoint(-64, -24, 1, 1000, false);
  swing(270, right, 1, 1000, true);
  wait(500, msec);
  swingToPoint(-48, -38, -1, right, 1000);
  moveToPoint(-48, -38, -1, 1000);
  turnToPoint(-48, -24, 1, 1000);
  cascade::moveTo(20, 1500);
  moveToPoint(-48, -24, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();

  driveTo(-30, 1000);
  turnToAngle(270, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);

  driveTo(-10, 1000, false);
  cascade::moveTo(5, 1000);
  swingToPoint(-24, -48, 1, left, 1000);
  moveToPoint(-24, -48, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000);
  swingToPoint(-66, -59, 1, right, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);
  
  driveTo(-10, 1000, false);
  cascade::moveTo(10, 1000);
  swingToPoint(-24, -48, 1, left, 1000);
  moveToPoint(-24, -48, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000);
  swingToPoint(-66, -59, 1, right, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);

  driveTo(-10, 1000, false);
  cascade::moveTo(15, 1000);
  swingToPoint(-24, -48, 1, left, 1000);
  moveToPoint(-24, -48, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000);
  swingToPoint(-66, -59, 1, right, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);

  driveTo(-10, 1000, false);
  cascade::moveTo(20, 1500);
  swingToPoint(-24, -48, 1, left, 1000);
  moveToPoint(-24, -48, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000);
  swingToPoint(-66, -59, 1, right, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);

  driveTo(-10, 1000, false);
  cascade::moveTo(1500);
  swingToPoint(-24, -48, 1, left, 1000);
  moveToPoint(-24, -48, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000);
  swingToPoint(-66, -59, 1, right, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);

  driveTo(-10, 1000, false);
  cascade::moveTo(30, 2000);
  swingToPoint(-24, -48, 1, left, 1000);
  moveToPoint(-24, -48, 1, 1000);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1000);
  swingToPoint(-66, -59, 1, right, 1000);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1000);
  wait(500, msec);

  




  






}

/*
 * sawp
 */
void sawp() {
}

/*
 * closeWallCups
 */
void closeWallCups() {
}

/*
 * closeLineCups
 */
void closeLineCups() {
}

/*
 * farWallCups
 */
void farWallCups() {
}

/*
 * farLineCups
 */
void farLineCups() {
}

/*
 * elims1
 */
void elims1() {
}

/*
 * elims2
 */
void elims2() {
}

/*
 * elims3
 */
void elims3() {
}

/*
 * toggle
 */
void toggle() {
}

// ============================================================================
// Test and tuning routines
// ============================================================================

/*
 * trackingTest
 */
void trackingTest() {
  setPos(0, 48, 0);
  while (true) {
    telemetry::printPos();
    wait(3, sec);
  }
}

/*
 * calibratePID
 */
void calibratePID(int mode) {
  setPos(0, 0, 0);
  resetChassis();

  if (mode == 1) {
    driveTo(48, 5000);
  } else if (mode == 2) {
    telemetry::printPos();
    setPos(24, -24, 180);
    moveToPoint(48, -48, 1, 5000);
    wait(1, sec);
    telemetry::printPos();
    wait(1, sec);
    telemetry::printPos();
  }

  wait(1.5, sec);
  telemetry::printPos();
  telemetry::printPosController();
}

}  // namespace autons

// ============================================================================
// Autonomous entry point
// ============================================================================

/*
 * runAutonomous
 * Called by the competition switch. Runs whichever routine the selector is
 * holding -- which is default_routine from config/tuning.cpp if nobody picked
 * one -- and reports how long it took on the controller screen, so you can see
 * at a glance whether the routine finished or ran out of match time.
 */
void runAutonomous() {
  chassis::startTracking();  // no-op if pre-auton already started it
  cascade::start();             // no-op until a move is commanded

  // Hold heading between movements. correctHeading() self-gates on is_turning,
  // so it only ever commands the chassis while no motion function owns it, and
  // it returns (ending the thread) as soon as heading_correction goes false --
  // which runDriver() does.
  //
  // Started HERE rather than in pre-auton on purpose: the robot sits on the
  // field long before a match, and a heading hold running through setup would
  // fight whoever is placing it.
  if (heading_correction) {
    static thread heading_hold = thread(correctHeading);
  }

  // Motion-log header: routine name and battery, so two captures of the same
  // routine can be compared. No-op unless motion_log is on.
  telemetry::startMotionRun(autons::name(selector::routine()));

  double auton_start = Brain.timer(msec);
  autons::run(selector::routine());
  double auton_time = (Brain.timer(msec) - auton_start) / 1000.0;

  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("%s: %.2f s", autons::name(selector::routine()),
                            auton_time);
}
