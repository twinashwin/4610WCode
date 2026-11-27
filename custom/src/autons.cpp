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
#include <cmath>
#include <cstdio>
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
// Drive-through grab  (added 2026-11-26)
//
// Drives through a cup at a steady speed and closes the claw on the way past,
// instead of stopping on the cup and then closing (the hard stop knocked the
// cup over). The robot only slows down AFTER the claw has started closing.
//
// When to close -- whichever happens first:
//   1. LIDAR: the claw lidar sees the cup between grab_min_in and grab_max_in.
//      Only checked while the claw is open, and readings closer than
//      grab_min_in are ignored, because the lidar sees the claw's own
//      flexwheels when the claw is shut (that is what broke grabOnSight).
//   2. BACKUP: the robot reaches the cup's coordinates, in case the lidar
//      never sees it.
// ============================================================================

static double grab_min_in = 1.5;   // closer than this = flexwheels, ignore
static double grab_max_in = 5.0;   // cup in range when the lidar reads <= this
static double grab_lift_in = 8.0;  // lift this high once the claw is shut, so
                                   // the cup doesn't drag on the ground

static double grab_end_x = 0, grab_end_y = 0;  // where the robot slows to a stop
static double grab_past_in = 0;                // how far past the cup that is
static bool grab_closed = false;   // claw told to close (intake) yet?
static bool grab_lifted = false;   // lift started yet?

// Once the claw has finished shutting, start the lift up. Not blocking: the
// lift rises while the robot keeps driving.
static void liftIfShut() {
  if (!grab_closed || grab_lifted) return;
  // Only once the claw REPORTS shut. (Checking "not Closing" was wrong: on
  // the tick intake() is called the state still reads Open, so it lifted at
  // once.) Intaking = shut and rollers running; Closed/Holding = shut.
  claw::State st = claw::state();
  if (st != claw::State::Intaking && st != claw::State::Closed &&
      st != claw::State::Holding) return;
  cascade::moveTo(grab_lift_in, 1000);
  grab_lifted = true;
  printf("# drive-through grab: claw shut, lifting to %.1f in @ (%.1f, %.1f)\n",
         grab_lift_in, x_pos, y_pos);
}

// Runs every tick of the drive (via stopNextMoveWhen). Puts the claw in
// intake mode once (which closes it, then runs the rollers), lifts once the
// claw is shut, and always returns false so the drive keeps going -- we only
// want the claw to act here, not the robot to stop.
static bool closeOnCup() {
  if (!grab_closed) {
    bool claw_open = (claw::state() == claw::State::Open ||
                      claw::state() == claw::State::Opened);
    double d = claw::sensorIn();  // -1 = sees nothing
    bool lidar_sees_cup = claw_open && d >= grab_min_in && d <= grab_max_in;

    // Distance left to the stopping point. The cup is grab_past_in before
    // it, so this dropping to grab_past_in means the robot is level with it.
    bool at_cup = hypot(grab_end_x - x_pos, grab_end_y - y_pos) <= grab_past_in;

    if (lidar_sees_cup || at_cup) {
      claw::intake();
      grab_closed = true;
      printf("# drive-through grab: intake by %s (lidar %.1f in) @ (%.1f, %.1f)\n",
             lidar_sees_cup ? "LIDAR" : "COORDINATE", d, x_pos, y_pos);
    }
  }
  liftIfShut();
  return false;
}

// Drive through (cup_x, cup_y) at max_volts, close the claw (intake mode) on
// the way past, lift once it is shut, and slow to a stop past_in inches
// beyond the cup. Waits for the claw to finish shutting before returning, so
// the next turn has a held cup.
static void driveThroughGrab(double cup_x, double cup_y, double past_in,
                             double max_volts, double time_limit_msec) {
  // Stopping point: past_in further along the line from the robot to the cup.
  // Aiming past the cup is what keeps the speed up through it -- the drive
  // only starts slowing near its target, and the target is beyond the cup.
  double dx = cup_x - x_pos, dy = cup_y - y_pos;
  double dist = hypot(dx, dy);
  if (dist < 0.1) dist = 0.1;
  grab_end_x = cup_x + dx / dist * past_in;
  grab_end_y = cup_y + dy / dist * past_in;
  grab_past_in = past_in;
  grab_closed = false;
  grab_lifted = false;

  stopNextMoveWhen(closeOnCup);
  moveToPoint(grab_end_x, grab_end_y, 1, time_limit_msec, true, max_volts);

  if (!grab_closed) {  // ran out of time before reaching the cup
    claw::intake();
    grab_closed = true;
    printf("# drive-through grab: move ended before the cup, intaking anyway\n");
  }
  // Don't turn away until the claw REPORTS shut (800 ms cap), then make sure
  // the lift has started.
  double t0 = Brain.timer(msec);
  while (Brain.timer(msec) - t0 < 800) {
    claw::State st = claw::state();
    if (st == claw::State::Intaking || st == claw::State::Closed ||
        st == claw::State::Holding) break;
    wait(10, msec);
  }
  if (!grab_lifted) {
    cascade::moveTo(grab_lift_in, 1000);
    grab_lifted = true;
  }
}

// ============================================================================
// Match routines
//
// One per selector cell, in table order. All ten are empty slots: the
// routines that were here until 2026-11-16 are in
// archive/custom/src/autons-2026-11-16.cpp, written for the old drive
// direction and the old claw.
// ============================================================================

// Runs in its own thread: drive the lift down onto its bottom hard stop and
// re-zero it there (see cascade::zeroAtBottom). In a thread so the drive
// doesn't wait for it (~0.3-0.4 s).
static void zeroLiftInBackground() {
  cascade::zeroAtBottom();
}

/*
 * skills
 */
void skills() {


  // ---- Start ----------------------------------------------------------------
  // Set the starting pose: on the left wall, 9 in below the wall's midpoint,
  // heading 90.
  setPos(-68, -6, 90);
  resetPositionBack();



  // ---- Goal A, delivery 1: preload ------------------------------------------
  // Lift to 10, drive 25 in to goal A, lower the preload onto the goal.
  // Lift straight up for the preload (no zero first -- there isn't time to
  // go down and back up). The zero happens after leaving goal A, below.
  cascade::moveTo(10, 1000);
  moveToPoint(-48, -24, 1, 800);
  cascade::moveTo(0, 1000);
  wait(100, msec);                 // lift comes down before the release
  claw::score();
  driveTo(-12, 1500);
  thread zero_lift(zeroLiftInBackground);  // lift down onto the hard stop and
                                           // re-zero, while the robot moves on
  claw::open();               // back away 12 in


  // ---- Goal A, delivery 2: clear cup at (-24, -24) --------------------------
  // Tighter route around goal A (2026-11-26): one pass-through point just
  // clear of the goal's +y side (~11 in from its center), then straight on
  // to the cup -- only ~28 deg of steering between the two, so no swing.
  //   1. Turn while driving (overturn) to (-44, -13); chained, hands off
  //      3 in early so it never slows there.
  //   2. Drive through the cup and grab. The close point is 3 in before the
  //      old (-29, -21) along the same line (it closed late by coordinate),
  //      and 8 in past it is where it slows to a stop -- same end point.
  // Clips goal A: raise -13 toward -11. Swings wide: lower toward -15.
  moveToPoint(-44, -13, 1, 1350, false, 12, true, 3);
  driveThroughGrab(-33.8, -25.4, 11, 9, 1350);  // close 6 in earlier than (-30, -30, 5), same line and stop point

  // Deliver: face goal A, lift to 10, drive 24 in, lower, release.
  cascade::moveTo(20, 2000);       // lift BEFORE the turn so the cup doesn't
                                   // drag (non-blocking: rises during the turn)
  turnToPoint(-48, -28, 1, 1100);   // 4 in right (was y -24)
  moveToPoint(-48, -28, 1, 1200);
  cascade::moveTo(6, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1500, false);

  cascade::moveTo(0, 500);      // back away 12 in, no stop


  // ---- Goal A, delivery 3: clear cup at (-48, -48) --------------------------
  // Pick up: face the cup, drive about 27 in onto it, close.
  claw::open();                    // open before the turn so it is fully
                                   // open by the time it reaches the cup
  turnToPoint(-48, -48, 1, 2400);
  // Same line as aiming at (-49, -52), but the close point is earlier
  // (the lidar doesn't see this cup, so the coordinate trigger closes it).
  // Close point 3 in earlier on the same line (was -44.0, -45.8, 14).
  driveThroughGrab(-48, -54, 5, 10, 1500);

  // Deliver: face goal A (heading 0), lift to 15, drive 24 in, lower, release.
  turnToPoint(-48, -22, 1, 1200);
  cascade::moveTo(25, 1500);
  // One slower drive into the goal: 8 V (was full 12 V) and 3 in further
  // (was y -25). Time limit up to 1100 to cover the slower drive.
  moveToPoint(-48, -22, 1, 1400, true, 8);
  cascade::moveTo(15, 500);
  wait(500, msec);
  claw::score();
  // Wait until the claw reports fully open (its torque stop fired) before
  // backing out, so it doesn't drag the cup off the goal. 700 ms cap.
  {
    double t0 = Brain.timer(msec);
    while (claw::state() != claw::State::Opened && Brain.timer(msec) - t0 < 700) {
      wait(10, msec);
    }
  }
  driveTo(-24, 1300);
  cascade::moveTo(0, 500);              // back away 24 in


  // ---- Goal A, delivery 4: first loader load --------------------------------
  // Face the left wall, intake on, then curve into the loader. boomerang
  // ends at heading 270, so the robot arrives lined up with the loader.
  // .4 is the lead: a higher lead gives a curvier approach.
  turnToAngle(270, 1100);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
  wait(500, msec);                 // hold at the loader for the pickup

  // Back out 10 in and stop the intake.
  driveTo(-10, 1050);
  claw::stop();

  // Deliver: face goal A, lift to 20, drive about 36 in, lower, release.
  turnToPoint(-48, -24, 1, 1100);
  cascade::moveTo(20, 1500);
  moveToPoint(-48, -24, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();
  driveTo(-12, 1050);              // back away 12 in


  // ---- Goal A, delivery 5: cup from the row on the left wall ----------------
  // Face the cup row and turn the intake on.
  turnToPoint(-64, -24, 1, 1500);
  claw::intake();

  // Drive in without stopping, then swing to heading 270 so the robot is
  // square to the wall.
  moveToPoint(-64, -24, 1, 1500, false);
  swing(270, right, 1, 1500, true);
  wait(500, msec);                 // hold at the wall for the pickup

  // Leave in reverse (dir -1): swing the back of the robot toward the
  // staging point, then reverse to it. The staging point is 14 in below
  // goal A, so the last drive to the goal is straight toward +y.
  swingToPoint(-48, -38, -1, right, 1500);
  moveToPoint(-48, -38, -1, 1500);

  // Deliver: face goal A (heading 0), lift to 20, drive 14 in, lower, release.
  turnToPoint(-48, -24, 1, 1500);
  cascade::moveTo(20, 1500);
  moveToPoint(-48, -24, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();


  // ---- Goal B: fetch the first load -----------------------------------------
  // Back away 30 in, face the left wall, intake on, curve into the loader.
  driveTo(-30, 1500);
  turnToAngle(270, 1100);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
  wait(500, msec);                 // hold at the loader for the pickup


  // ---- Goal B, delivery 1 (lift 5) ------------------------------------------
  // Every goal B block below is this same trip. Only the lift height changes.
  //
  // Deliver: back out 10 in without stopping, lift to carry height, swing to
  // face goal B, drive in, lower, release.
  driveTo(-10, 1500, false);
  cascade::moveTo(5, 1000);
  swingToPoint(-24, -48, 1, left, 1500);
  moveToPoint(-24, -48, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();

  // Fetch the next load: back away 12 in, swing to face the loader, intake
  // on, curve in to heading 270, hold for the pickup.
  driveTo(-12, 1050);
  swingToPoint(-66, -59, 1, right, 1500);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
  wait(500, msec);


  // ---- Goal B, delivery 2 (lift 10) -----------------------------------------
  driveTo(-10, 1500, false);
  cascade::moveTo(10, 1000);
  swingToPoint(-24, -48, 1, left, 1500);
  moveToPoint(-24, -48, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();

  // Fetch the next load.
  driveTo(-12, 1050);
  swingToPoint(-66, -59, 1, right, 1500);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
  wait(500, msec);


  // ---- Goal B, delivery 3 (lift 15) -----------------------------------------
  driveTo(-10, 1500, false);
  cascade::moveTo(15, 1000);
  swingToPoint(-24, -48, 1, left, 1500);
  moveToPoint(-24, -48, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();

  // Fetch the next load.
  driveTo(-12, 1050);
  swingToPoint(-66, -59, 1, right, 1500);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
  wait(500, msec);


  // ---- Goal B, delivery 4 (lift 20) -----------------------------------------
  driveTo(-10, 1500, false);
  cascade::moveTo(20, 1500);
  swingToPoint(-24, -48, 1, left, 1500);
  moveToPoint(-24, -48, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();

  // Fetch the next load.
  driveTo(-12, 1050);
  swingToPoint(-66, -59, 1, right, 1500);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
  wait(500, msec);


  // ---- Goal B, delivery 5 ---------------------------------------------------
  driveTo(-10, 1500, false);
  cascade::moveTo(25, 1500);
  swingToPoint(-24, -48, 1, left, 1500);
  moveToPoint(-24, -48, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();

  // Fetch the next load.
  driveTo(-12, 1050);
  swingToPoint(-66, -59, 1, right, 1500);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
  wait(500, msec);


  // ---- Goal B, delivery 6 (lift 30) -----------------------------------------
  driveTo(-10, 1500, false);
  cascade::moveTo(30, 2000);
  swingToPoint(-24, -48, 1, left, 1500);
  moveToPoint(-24, -48, 1, 1350);
  cascade::moveTo(0, 500);
  wait(500, msec);
  claw::score();

  // Fetch the next load.
  driveTo(-12, 1050);
  swingToPoint(-66, -59, 1, right, 1500);
  claw::intake();
  boomerang(-66, -59, 1, 270, .4, 1200);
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
