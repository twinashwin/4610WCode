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
/*    turnToPoint(x, y, dir, ms)       turn in place until facing a coordinate */
/*    swingToPoint(x, y, dir, side, ms) swing until facing a coordinate        */
/*    curveCircle(deg, radius, dir, ms) arc on a fixed radius to a heading;    */
/*                                     +radius = center on the robot's right;  */
/*                                     see docs/curve-circle.md                */
/*  The trailing `exit` argument on several of them means "settle before       */
/*  returning"; passing false chains straight into the next movement.          */
/*                                                                            */
/*  Building blocks shared by the routines (driveThroughGrab, moveLiftDelayed, */
/*  squareUp, loaderReset, ...) are in auton-helpers.h.                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "pid.h"
#include "utils.h"
#include "autons.h"
#include "auton-helpers.h"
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
#include "tuner/wall-sensors.h"
#include <cmath>
#include <cstdio>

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
    {Routine::Elims3,        "Skills B",      elims3,        Follower::Default},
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
    case Routine::TuneSensors:  tuner::calibrateWallSensors(); return;
    default: break;
  }
  useTrackerOffsets(id == Routine::Skills || id == Routine::Elims3);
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
    case Routine::TuneSensors:  return "Tune: Sensors";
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
// One per selector cell, in table order. Skills is written: its route and
// tuning notes are in docs/skills.md, and the helpers it shares are in
// auton-helpers.h. The other nine are empty slots: the routines that were
// here until 2026-11-16 are in archive/custom/src/autons-2026-11-16.cpp,
// written for the old drive direction and the old claw.
// ============================================================================

static void skillsPartB();

/*
 * skills
 */
void skills() {
  printf("# skills: built %s %s\n", __DATE__, __TIME__);
  setPos(-68, -6, 90);
  resetPositionBack();
  cascade::zeroHere();
  claw::intake();

  // delivery 1: preload -> goal A
  cascade::moveTo(13, 2000, 12);
  moveToPoint(-51, -21.5, 1, 1000, true, 12);
  cascade::moveTo(0, 150, 12, true);
  driveTo(-1, 1000);
  claw::score();

  // delivery 2: cup (-24, -24) -> goal A
  swing(180, right, -1, 200, false, 12, 2);
  driveTo(-4, 500, false);
  thread zero_lift(zeroLiftInBackground);
  claw::open();
  turnToAngle(120, 400, false);
  driveThroughGrab(-30.4, -22.2, 5, 9, 850, 1.5, false);

  turnToPoint(-48, -26.5, 1, 600);
  cascade::moveTo(20, 2000);
  moveToPoint(-46, -26.5, 1, 800);
  lowerLiftPushing(10, 300, 12, 4);
  claw::score();

  // delivery 3: cup (-48, -48) -> goal A
  driveTo(-10, 430, false);
  cascade::moveTo(0, 500);
  claw::open();
  turnToPoint(-48, -47.5, 1, 320, false);
  driveThroughGrab(-48, -47.5, 3, 9, 1100, 5, true);
  claw::close();
  cascade::moveTo(2, 500, 12);
  turnToPoint(-51, -29, 1, 850, true, 8);
  cascade::moveTo(25, 1500);
  driveOntoGoal(-51, -29, 10, 4, 1100);
  lowerLiftPushing(20, 300, 12, 4);
  claw::score();

  // delivery 4: loader -> goal A
  moveToPoint(-53, -55, -1, 840, true, 12);
  moveLiftDelayed(0, 50, 1000);
  turnToAngle(270, 500, true);
  resetLeftWhenStill();
  claw::intake();
  moveToPoint(-64.5, -58.3, 1, 900, true, 6);
  squareUp(270, 250, 8, 6);
  loaderReset();

  moveToPoint(-50, y_pos, -1, 650, true);
  cascade::moveTo(4, 1000);
  turnToPoint(-48.5, -27.5, 1, 500, true, 8);
  moveLiftDelayed(33, 0, 2000);
  //moveToPoint(-47.5, -28.5, 1, 1000, true, 9);
  driveOntoGoal(-48.5, -27.5, 8, 4, 1000);
  wait(400, msec);
  lowerLiftPushing(30, 300, 11, 4);
  claw::score();

  // delivery 5: near-wall cup row -> goal A
  moveToPoint(-49, -35.5, -1, 750);
  waitUntilStill();
  cascade::moveTo(0, 500);
  turnToPoint(-64, -24.5, 1, 650);
  claw::intake();
  moveToPoint(-66, -24.5, 1, 1200, false, 12, false, 7, 16, 6);
  swing(270, right, 1, 400, false, 9);
  endNextMoveOnContact(60);
  driveTo(4, 200, true, 7);

  turnToAngle(330, 500);
  moveLiftDelayed(43, 450, 2000);
  driveTo(-15, 650);
  turnToPoint(-49, -24, 1, 750);
  driveOntoGoal(-49, -24, 20, 3, 1000);
  lowerLiftPushing(39, 450, 12, 4);
  claw::score();

  // delivery 6: loader -> goal B, stack 1
  moveLiftDelayed(0, 500, 1500);
  driveTo(-6, 400, false, 8);
  moveToPoint(-50, -55, -1, 950, true, 9);
  turnToAngle(270, 600, true);
  resetLeftWhenStill();
  skillsPartB();
}

/*
 * skillsPartB
 * The rest of skills, from the robot standing square in front of the loader
 * with y just read off the right wall: delivery 6's loader visit to the end.
 * Its own function so the "Skills B" slot (elims3) can run it without
 * deliveries 1-5.
 */
static void skillsPartB() {
  claw::intake();
  moveToPoint(-65, -58.3, 1, 1000);
  loaderReset();

  moveToPoint(-50, -58.5, -1, 560, false);
  moveLiftDelayed(13, 500, 2000);
//  claw::stop();
turnToPoint(-26.5, -49, 1, 550);
  driveOntoGoal(-28, -47.3, 4, 5, 1100);
  driveTo(-1, 1000);
  cascade::moveTo(0, 850, 12);
  resetPositionBack();
  wait(200,msec);
  claw::score(250, 700);

  // delivery 7: right-wall cup -> goal B, stack 2
  driveTo(-9, 550);
  cascade::moveTo(0, 500);
  turnToPoint(-24, -64, 1, 520);
  claw::intake();
  moveToPoint(-24, -66, 1, 1200, false, 12, false, 7, 16, 6);
  swing(180, left, 1, 400, false, 9);
  endNextMoveOnContact(60);
  driveTo(4, 200, true, 7);

  turnToAngle(120, 500);
  cascade::moveTo(20, 1500);
  driveTo(-15, 650);
  turnToPoint(-26.5, -49, 1, 550);
  endNextMoveOnContact();
  moveToPoint(-26.5, -49, 1, 900, true, 8);
  lowerLiftPushing(10, 450, 12, 4);
  claw::score();

  // delivery 8: loader -> goal B, stack 3
  moveLiftDelayed(0, 500, 1500);
  driveTo(-9, 700, false);
  claw::intake();
  turnToPoint(-61.5, -59, 1, 900);
  resetLeftWhenStill();
  driveIntoLoader(-58.4);
  loaderReset();

  moveToPoint(-49, -58, -1, 750);
  moveLiftDelayed(25, 500, 2000);
  turnToPoint(-24, -47, 1, 850);
  driveOntoGoalCenter(-24, -47, 15, 4, 1500);
  lowerLiftPushing(15, 850, 12, 4);
  waitUntilSteady();
  claw::score(250, 700);

  // delivery 9: loader -> goal B, stack 4
  moveLiftDelayed(0, 500, 1500);
  moveToPoint(-49, -58, -1, 900);
  claw::intake();
  turnToAngle(270, 850);
  resetLeftWhenStill();
  driveIntoLoader(-58.4);
  loaderReset();

  moveToPoint(-49, -58, -1, 750);
  moveLiftDelayed(30, 500, 2000);
  turnToPoint(-24, -47, 1, 850);
  driveOntoGoalCenter(-24, -47, 13, 4, 1500);
  lowerLiftPushing(25, 850, 12, 4);
  waitUntilSteady();
  claw::score(250, 700);

  // delivery 10: loader -> goal B, stack 5
  moveLiftDelayed(0, 500, 1500);
  moveToPoint(-49, -58, -1, 900);
  claw::intake();
  turnToAngle(270, 850);
  resetLeftWhenStill();
  driveIntoLoader(-58.4);
  loaderReset();

  moveToPoint(-49, -58, -1, 750);
  moveLiftDelayed(40, 250, 2000);
  turnToPoint(-24, -47, 1, 850);
  driveOntoGoalCenter(-24, -47, 13, 4, 1500);
  lowerLiftPushing(35, 850, 12, 4);
  waitUntilSteady();
  claw::score(250, 700);

  // delivery 11: loader -> goal B, stack 6
  moveLiftDelayed(0, 500, 1500);
  moveToPoint(-49, -58, -1, 900);
  claw::intake();
  turnToAngle(270, 850);
  resetLeftWhenStill();
  driveIntoLoader(-58.4);
  loaderReset();

  moveToPoint(-49, -58, -1, 750);
  moveLiftDelayed(50, 250, 2000);
  turnToPoint(-24, -47, 1, 850);
  driveOntoGoalCenter(-24, -47, 15, 3.5, 1700);
  lowerLiftPushing(40, 850, 6, 4);
  waitUntilSteady(300);
  claw::score(350, 700);

  // delivery 12: loader -> right toggle -> center goal
  moveLiftDelayed(0, 500, 1500);
  moveToPoint(-49, -58, -1, 1300, true, 6);
  claw::intake();
  turnToAngle(270, 850);
  resetLeftWhenStill();
  driveIntoLoader(-58.4);
  loaderReset();

//  moveToPoint(-24, -58, -1, 1000, false);
  moveToPoint(0, -58, -1, 1000);
  turnToAngle(0, 800);
  driveTo(-20, 600, false);

  cascade::moveTo(20, 1500);
  moveToPoint(0, -10, 1, 2000);
  cascade::moveTo(10, 800, 12, true);
  claw::score();
}

/*
 * sawp
 */
void sawp() {
  printf("# sawp: built %s %s\n", __DATE__, __TIME__);
  setPos(-68, -6, 90);
  resetPositionBack();
  cascade::zeroHere();
  claw::intake();

  // delivery 1: preload -> goal A
  cascade::moveTo(13, 2000, 12);
  moveToPoint(-51, -21.5, 1, 1000, true, 12);
  cascade::moveTo(0, 150, 12, true);
  claw::score(250, 700);

  // delivery 2: close wall cup -> goal A
  swing(180, right, -1, 200, false, 12, 2);
  driveTo(-8, 450);
  thread zero_lift(zeroLiftInBackground);
  claw::intake(); 
  turnToPoint(-64, -24, 1, 450, true);
  moveToPoint(-66, -24, 1, 1200, false, 12, false, 7, 16, 6);
  swing(270, left, 1, 400, false, 9);
  endNextMoveOnContact(60);
  driveTo(4, 200, true, 7);

  //turnToAngle(330, 500);
  moveLiftDelayed(20, 000, 2000);
  turnToPoint(-48.5, -24, 1, 800, true);
  //driveTo(-15, 650);
  //turnToPoint(-48.5, -24, 1, 600);
  driveOntoGoal(-48.5, -24, 8, 6, 800);
  lowerLiftPushing(10, 300, 12, 4);
  resetOnGoal(-48.5, -24);
  claw::score(250, 700);

  // delivery 3: line cup (-48, -48) -> goal A
  driveTo(-10, 430);
  cascade::moveTo(0, 500);
  claw::open();
  turnToPoint(-48, -48, 1, 450, false);
  driveThroughGrab(-48, -48, 3, 9, 900, 5, true);
  claw::close();
  cascade::moveTo(2, 500, 12);
  turnToPoint(-48.5, -24, 1, 800, false, 8);
  cascade::moveTo(25, 1500);
  driveOntoGoal(-48.5, -24, 16, 4, 1100);
  lowerLiftPushing(20, 300, 12, 4);
  resetOnGoal(-48.5, -24);
  claw::score(250, 700);

  // delivery 4: line cup (-24, -24) -> goal (24, -48)
  driveTo(-8, 430);
  cascade::moveTo(0, 500);
  claw::open();
  turnToPoint(-24, -24, 1, 450, false);
  driveThroughGrab(-24, -24, 3, 9, 900, 5, true);
  claw::close();
  cascade::moveTo(2, 500, 12);
  turnToPoint(24, -47, 1, 400, false);
  cascade::moveTo(20, 1500);
  driveOntoGoal(24, -47, 12, 6, 1200);
  cascade::moveTo(0, 400, 6, true);
  claw::score(250, 500);

  // delivery 5: right toggle
  // //driveTo(-5, 350, false);
  // cascade::moveTo(0, 500);
  // driveTo(-3, 200, false);
  // swing(0,left, -1,  500, false);
  // driveTo(-14, 500, false);
  // driveTo(6, 300);
  // printf("# sawp: done T+%.2f\n", telemetry::runSeconds());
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
printf("# sawp: built %s %s\n", __DATE__, __TIME__);
  setPos(-68, -6, 90);
  resetPositionBack();
  cascade::zeroHere();
  claw::intake();

  // delivery 1: preload -> goal A
  cascade::moveTo(13, 2000, 12);
  moveToPoint(-51, -21.5, 1, 1000, true, 12);
  cascade::moveTo(0, 150, 12, true);
  claw::score(250, 700);

  // delivery 2: close wall cup -> goal A
  swing(180, right, -1, 200, false, 12, 2);
  driveTo(-8, 450);
  thread zero_lift(zeroLiftInBackground);
  claw::intake();
  turnToPoint(-64, -24, 1, 450, false);
  moveToPoint(-66, -24, 1, 1200, false, 12, false, 7, 16, 6);
  swing(270, left, 1, 400, false, 9);
  endNextMoveOnContact(60);
  driveTo(4, 200, true, 7);

  //turnToAngle(330, 500);
  moveLiftDelayed(20, 000, 2000);
  turnToPoint(-48.5, -24, 1, 800, true);
  //driveTo(-15, 650);
  //turnToPoint(-48.5, -24, 1, 600);
  driveOntoGoal(-48.5, -24, 4, 6, 800);
  lowerLiftPushing(10, 300, 12, 4);
  resetOnGoal(-48.5, -24);
  claw::score(250, 700);

  // delivery 3: line cup (-48, -48) -> goal A
  driveTo(-10, 430);
  cascade::moveTo(0, 500);
  claw::open();
  turnToPoint(-48, -48, 1, 450, false);
  driveThroughGrab(-48, -48, 3, 9, 900, 5, true);
  claw::close();
  cascade::moveTo(2, 500, 12);
  turnToPoint(-48.5, -24, 1, 800, false, 8);
  cascade::moveTo(25, 1500);
  driveOntoGoal(-48.5, -24, 12, 4, 1100);
  lowerLiftPushing(20, 300, 12, 4);
  resetOnGoal(-48.5, -24);
  claw::score(250, 700);

  // delivery 4: line cup (-24, -24) -> goal (24, -48)
  driveTo(-8, 430);
  cascade::moveTo(0, 500);
  claw::open();
  turnToPoint(-24, -24, 1, 450, false);
  driveThroughGrab(-24, -24, 3, 9, 900, 5, true);
  claw::close();
  turnToPoint(-48.5, -24, 1, 800, false, 8);
  cascade::moveTo(30, 1500);
  driveOntoGoal(-48.5, -24, 16, 4, 1100);
  lowerLiftPushing(25, 300, 12, 4);
  claw::score();
  driveTo(-5, 1000, false);
  cascade::moveTo(0, 1000);
turnToPoint(-64, 24, 1, 450, false);
  moveToPoint(-66, 24, 1, 1200, false, 12, false, 7, 16, 6);
  swing(270, left, 1, 400, false, 9);
  endNextMoveOnContact(60);
  driveTo(4, 200, true, 7);




}

/*
 * elims2
 */
void elims2() {
printf("# skills: built %s %s\n", __DATE__, __TIME__);
 setPos(-68, -6, 90);
  resetPositionBack();
  cascade::zeroHere();
  claw::intake();

  // delivery 1: preload -> goal A
  cascade::moveTo(13, 2000, 12);
  moveToPoint(-51, -22, 1, 750, true, 12);
  //resetPositionRight();
  cascade::moveTo(0, 150, 12, true);
  claw::score();


  // delivery 2: cup (-24, -24) -> goal A
  swing(180, right, -1, 200, false, 12, 2);
  driveTo(-4, 500, false);
  thread zero_lift(zeroLiftInBackground);
  claw::open();
  turnToAngle(120, 400, false);
  driveThroughGrab(-30.4, -22.2, 5, 9, 850, 1.5, false);

  turnToPoint(-48, -26.5, 1, 600);
  cascade::moveTo(20, 2000);
  moveToPoint(-46, -26.5, 1, 800);
  lowerLiftPushing(10, 300, 12, 4);
  claw::score();

  // delivery 3: cup (-48, -48) -> goal A
  driveTo(-10, 430, false);
  cascade::moveTo(0, 500);
  claw::open();
  turnToPoint(-48, -47.5, 1, 320, false);
  driveThroughGrab(-48, -47.5, 3, 9, 1100, 5, true);
  claw::close();
  cascade::moveTo(2, 500, 12);
  turnToPoint(-51, -29, 1, 850, true, 8);
  cascade::moveTo(25, 1500);
  driveOntoGoal(-51, -29, 10, 4, 1100);
  lowerLiftPushing(20, 300, 12, 4);
  claw::score();

  // delivery 5: near-wall cup row -> goal A
  moveToPoint(-51, -41, -1, 750);
  waitUntilStill();
  cascade::moveTo(0, 500);
  turnToPoint(-64, -24.5, 1, 650);
  claw::intake();
  moveToPoint(-64, -24.5, 1, 600, false, 7);
  swing(270, right, 1, 500, false, 9);
 // driveTo(10, 600, false, 12);

  turnToAngle(330, 500);
  moveLiftDelayed(30, 450, 2000);
  driveTo(-15, 650);
  turnToPoint(-50, -24, 1, 750);
  driveOntoGoalCenter(-50, -24, 20, 3, 1000);
  lowerLiftPushing(25, 450, 12, 4);
  claw::score();

}

/*
 * elims3
 * For now this slot is "Skills B": skills from delivery 6's loader visit to
 * the end, without deliveries 1-5, for testing the goal B half on its own.
 * Start: back against the near wall, facing the far wall, with the loader on
 * the robot's right and the robot's center about 12 in from the loader's
 * (y about -46). Goal B empty, right-wall cup in place, loads ready.
 */
void elims3() {
  printf("# skills: built %s %s\n", __DATE__, __TIME__);
  setPos(-68, -6, 90);
  resetPositionBack();
  cascade::zeroHere();
  claw::intake();

  // delivery 1: preload -> goal A
  cascade::moveTo(13, 2000, 12);
  moveToPoint(-51, -21.5, 1, 1000, true, 12);
  cascade::moveTo(0, 150, 12, true);
  driveTo(-1, 1000);
  claw::score();

  // delivery 2: cup (-24, -24) -> goal A
  swing(180, right, -1, 200, false, 12, 2);
  driveTo(-4, 500, false);
  thread zero_lift(zeroLiftInBackground);
  claw::open();
  turnToAngle(120, 400, false);
  driveThroughGrab(-30.4, -22.2, 5, 9, 850, 1.5, false);

  turnToPoint(-48, -26.5, 1, 600);
  cascade::moveTo(20, 2000);
  moveToPoint(-46, -26.5, 1, 800);
  lowerLiftPushing(10, 300, 12, 4);
  claw::score();

  // delivery 3: cup (-48, -48) -> goal A
  driveTo(-10, 430, false);
  cascade::moveTo(0, 500);
  claw::open();
  turnToPoint(-48, -47.5, 1, 320, false);
  driveThroughGrab(-48, -47.5, 3, 9, 1100, 5, true);
  claw::close();
  cascade::moveTo(2, 500, 12);
  turnToPoint(-51, -29, 1, 850, true, 8);
  cascade::moveTo(25, 1500);
  driveOntoGoal(-51, -29, 10, 4, 1100);
  lowerLiftPushing(20, 300, 12, 4);
  claw::score();


  driveTo(-15, 1000);
  cascade::moveTo(0, 1000);
  turnToPoint(-36, -36, 1, 1000);
  moveToPoint(-36, -36, 1, 1000, true);
  turnToPoint(-56, 0, 1, 1000);
  moveToPoint(-56, 0, 1, 2500);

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
