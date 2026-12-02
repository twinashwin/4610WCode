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

static bool grab_use_lidar = false;  // false = close ONLY on the robot's position (coordinate trigger); true = lidar can close it too
static double grab_min_in = 1.4;   // closer than this = the claw itself (seen at 0.6-1.0 in), ignore
static double grab_max_in = 50.0 / 25.4;  // close only when the cup is within 50 mm (1.97 in)
static double grab_early_in = 3.0;  // set per call by driveThroughGrab's early_in (default 3)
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
  if (st != claw::State::Intaking && st != claw::State::Closed) return;
  cascade::moveTo(grab_lift_in, 1000);
  grab_lifted = true;
  printf("# drive-through grab: claw shut, lifting to %.1f in @ (%.1f, %.1f)\n",
         grab_lift_in, x_pos, y_pos);
}

// Runs every tick of the drive (via stopNextMoveWhen). Starts the intake once
// when the robot reaches the cup (it switches itself to closed once the lidar
// sees the cup inside), lifts once the claw is shut, and always returns false so the drive keeps going -- we only
// want the claw to act here, not the robot to stop.
static bool closeOnCup() {
  if (!grab_closed) {
    bool claw_open = (claw::state() == claw::State::Open ||
                      claw::state() == claw::State::Opened);
    double d = -1;  // claw lidar removed (grab_use_lidar was already false)
    bool lidar_sees_cup = grab_use_lidar && claw_open && d >= grab_min_in && d <= grab_max_in;

    // Distance left to the stopping point. The cup is grab_past_in before
    // it, so this dropping to grab_past_in means the robot is level with it.
    bool at_cup = hypot(grab_end_x - x_pos, grab_end_y - y_pos) <= grab_past_in + grab_early_in;

    if (lidar_sees_cup || at_cup) {
      claw::intake();  // intake (rollers run until the next claw command)
      grab_closed = true;
      printf("# drive-through grab: intake by %s (lidar %.1f in) @ (%.1f, %.1f)\n",
             lidar_sees_cup ? "LIDAR" : "COORDINATE", d, x_pos, y_pos);
    }
  }
  liftIfShut();
  return false;
}

// Drive through (cup_x, cup_y) at max_volts, intake (closes once the cup is in) on
// the way past, lift once it is shut, and slow to a stop past_in inches
// beyond the cup. Waits for the claw to finish shutting before returning, so
// the next turn has a held cup.
// early_in: start closing this many inches BEFORE reaching the cup point
// (bigger = earlier). Default 3.
static void driveThroughGrab(double cup_x, double cup_y, double past_in,
                             double max_volts, double time_limit_msec,
                             double early_in = 3.0) {
  grab_early_in = early_in;
  claw::open();  // claw stays open on the way to the cup, then closes at it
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
    if (st == claw::State::Intaking || st == claw::State::Closed) break;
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

// Move the lift LATER, without making the robot wait: starts its own thread
// that waits `wait_ms`, then moves the lift to `height` inches (giving that
// move `timeout_ms`). Returns right away, so the next drive starts now.
// Used right as the robot starts backing off a goal: the lift clears the
// stack first, then comes down while the robot is still backing up -- one
// motion, and the robot isn't driving far with the lift up (tippy).
//   moveLiftDelayed(0, 500, 1500) = in 0.5 s, lower to 0 in (1.5 s max)
struct LiftDelayedArgs { double height, wait_ms, timeout_ms; };
static void moveLiftDelayedWorker(void* p) {
  LiftDelayedArgs* a = (LiftDelayedArgs*)p;
  wait(a->wait_ms, msec);
  cascade::moveTo(a->height, a->timeout_ms);
  delete a;
}
static void moveLiftDelayed(double height, double wait_ms, double timeout_ms) {
  // Each call gets its own copy of the numbers, and the thread object is
  // never destroyed, so calls can overlap safely. (A few bytes per call.)
  new thread(moveLiftDelayedWorker, new LiftDelayedArgs{height, wait_ms, timeout_ms});
}

// The heading to give swing() so it ends EXACTLY on `target` (e.g. 90 or 270)
// while always turning the same way (heading going down). swing() takes the
// shorter way round, so this caps the turn at 179.5 deg to keep the direction.
static double swingDownTo(double target) {
  double h = getInertialHeading();
  double down = fmod(h - target, 360.0);
  if (down < 0) down += 360.0;
  if (down > 179.5) down = 179.5;
  return h - down;
}

/*
 * skills
 *
 * The skills autonomous, top to bottom.
 *
 * FIELD COORDINATES (inches, (0, 0) = field center, walls at +-70)
 *   Seen from the driver's spot:
 *     +x = away from you        -x = toward you (the "near wall")
 *     +y = to your left         -y = to your right (the "right wall")
 *   Heading: 0 = left (+y), 90 = away (+x), 180 = right (-y), 270 = toward you (-x).
 *
 * THE ROUTE
 *   Goal A (-48, -24): delivery 1 = preload, 2 = cup at (-24, -24),
 *                      3 = cup at (-48, -48), 4 = loader load,
 *                      5 = cup from the row on the near wall.
 *   Goal B (-24, -48): five loader loads, each stacked on the last.
 *   Loader: on the near wall, at about (-65, -59).
 *   Then the right toggle and the center goal.
 *
 * READING THE MOTION CALLS (ms is always a time limit: a move ends as soon
 * as it arrives, the limit only cuts it short)
 *   moveToPoint(x, y, dir, ms, ...)    drive to a point. dir 1 = forward,
 *                                      -1 = backward. 'false' after the time =
 *                                      don't stop, roll into the next move.
 *   turnToPoint(x, y, dir, ms)         turn in place to face a point.
 *   turnToAngle(heading, ms)           turn in place to a heading.
 *   swing(heading, side, dir, ms, ...) turn by driving mainly one side.
 *   driveTo(inches, ms)                drive straight; negative = backward.
 *
 * LIFT AND CLAW
 *   cascade::moveTo(h, ms)             start moving the lift to h in (doesn't wait).
 *   cascade::moveTo(h, ms, volts, true) move the lift and WAIT until there.
 *   moveLiftDelayed(h, wait, ms)       move the lift to h after `wait` ms (doesn't wait).
 *   claw::intake()                     intake; rollers run until the next claw command.
 *                                      (The lidar auto-close, intake(-1, true), is driver only.)
 *   claw::score()                      open to let go (waits for it to open).
 *
 * WALL RESETS
 *   resetPositionLeft() / Front() / Back() fix ONE coordinate from the wall
 *   that sensor sees. Each skips itself if the reading looks wrong.
 */
void skills() {
  // Print the build time, so the terminal shows which version is on the brain.
  printf("# skills: built %s %s\n", __DATE__, __TIME__);

#pragma region START
  // ==========================================================================
  // START
  // ==========================================================================

  // Against the near wall, facing away from you. The back sensor fixes x.
  setPos(-68, -6, 90);
  resetPositionBack();

  // The lift starts at the bottom: call that 0.
  cascade::zeroHere();
#pragma endregion


#pragma region DELIVERY 1 -- preload onto goal A
  // ==========================================================================
  // DELIVERY 1 -- preload onto goal A
  // ==========================================================================

  cascade::moveTo(10, 2000, 12);                       // lift the preload while driving
  moveToPoint(-51, -22, 1, 650, true, 12);             // touching spot + 1 in

  cascade::moveTo(0, 150, 12, true);                   // lower onto the goal
  claw::score();                                       // let go
#pragma endregion


#pragma region DELIVERY 2 -- cup at (-24, -24) onto goal A
  // ==========================================================================
  // DELIVERY 2 -- cup at (-24, -24) onto goal A
  // ==========================================================================

  // Swing out of the goal, back up 6 in, turn to the cup -- chained, so it
  // never stops in between ('false' = hand off without stopping):
  //   1. Swing: the right side drives BACKWARD (left side holds) until facing
  //      180 (your right), pulling the robot off the goal and to your left.
  //      Hands off the moment it reaches 180.
  //   2. Back up 6 in, handing off 2 in early (the last number).
  //   3. Turn to face the cup.
  swing(180, right, -1, 200, false, 12);
  driveTo(-6, 400, false, 12, 2);

  thread zero_lift(zeroLiftInBackground);              // re-zero the lift on its bottom stop (background)
  claw::open();
<<<<<<< HEAD
  turnToAngle(120, 400, false);
  driveThroughGrab(-30.4, -22.2, 5, 9, 850, 0, false);

  turnToPoint(-48, -26.5, 1, 600);
  cascade::moveTo(20, 2000);
  moveToPoint(-46, -26.5, 1, 800);
  cascade::moveTo(10, 300, 12, true);
  claw::score();
=======

  turnToPoint(-24, -24, 1, 450);                       // face the cup (~80 deg from 180)

  // Drive through the cup and grab it on the way past.
  //   aim point, inches past it, max volts, time limit, close this many in early
  driveThroughGrab(-30.4, -22, 7, 9, 700, 5);

  turnToPoint(-48, -26, 1, 600);                       // face goal A
  cascade::moveTo(20, 2000);                           // lift while driving
  moveToPoint(-47.5, -26, 1, 590);                     // touching spot + 1 in

  cascade::moveTo(10, 300, 12, true);                  // lower onto the goal
  claw::score();                                       // let go
#pragma endregion


#pragma region DELIVERY 3 -- cup at (-48, -48) onto goal A
  // ==========================================================================
  // DELIVERY 3 -- cup at (-48, -48) onto goal A
  // ==========================================================================

  driveTo(-10, 430);                                   // back away
  cascade::moveTo(0, 500);                             // lift down
>>>>>>> 081db60a1e6296beb244e1dd2362d5d310112a1e

  claw::open();
<<<<<<< HEAD
  turnToPoint(-48, -47.5, 1, 320, false);
  driveThroughGrab(-48, -47.5, 3, 9, 900, 4, true);
  claw::close();
  cascade::moveTo(2, 500, 12);
  turnToPoint(-50, -28, 1, 850, true, 8);
  cascade::moveTo(25, 1500);
  moveToPoint(-50, -28, 1, 1000, true, 7);
  cascade::moveTo(18, 300, 12, true);
  claw::score();

  // delivery 4: loader -> goal A
  moveToPoint(-53, -55, -1, 840, true, 12);
  moveLiftDelayed(0, 50, 1000);
  turnToAngle(270, 500, true);
  resetPositionLeft();
  claw::intake();
  moveToPoint(-66, -58.3, 1, 700, true, 6);
  squareUp(270, 250, 8, 6);
  loaderReset(100, -60.5);

  moveToPoint(-50, y_pos, -1, 650);
  cascade::moveTo(4, 1000);
  turnToPoint(-47.5, -28.5, 1, 800, true, 8);
  moveLiftDelayed(35, 0, 2000);
  moveToPoint(-47.5, -28.5, 1, 1000, true, 9);
  wait(400, msec);
  cascade::moveTo(30, 300, 11, true);
  claw::score();

  // delivery 5: near-wall cup row -> goal A
  moveToPoint(-49, -37, -1, 550);
  cascade::moveTo(0, 500);
  turnToPoint(-64, -25, 1, 650);
  claw::intake();
  moveToPoint(-64, -25, 1, 700, false, 7);
  swing(270, right, 1, 300, true, 9);
  driveTo(6, 400, false, 12);

  turnToAngle(330, 500);
  driveTo(-15, 650);
  moveLiftDelayed(43, 0, 2000);
  turnToPoint(-50, -25, 1, 550);
  moveToPoint(-50, -25, 1, 900, true, 4);
  cascade::moveTo(35, 450, 12, true);
  claw::score();
=======
  turnToPoint(-48, -47.5, 1, 320);                     // face the cup

  // Drive through the cup and grab it on the way past.
  //   Passes LEFT of the cup  -> make the y more negative.
  //   Passes RIGHT of the cup -> make the y less negative.
  driveThroughGrab(-48, -47.25, 6, 9, 900, 9);

  turnToPoint(-50, -29.5, 1, 700);                       // face goal A
  cascade::moveTo(25, 1500);                           // lift while driving
  moveToPoint(-50, -29.5, 1, 1000, true, 7);            // 8 V so it doesn't bounce off; touching spot + 1 in

  cascade::moveTo(15, 200, 12, true);                  // lower onto the goal
  claw::score();                                       // let go
#pragma endregion


#pragma region DELIVERY 4 -- loader load onto goal A
  // ==========================================================================
  // DELIVERY 4 -- loader load onto goal A
  // ==========================================================================

  moveToPoint(-53, -46, -1, 840, true, 12);            // back away toward the loader
  cascade::moveTo(0, 500);                             // lift down

  // Into the loader, square up, then reset off the walls while it loads.
  turnToPoint(-62.5, -56, 1, 450);                     // face the loader
  claw::intake();                                      // intake (rollers run until the next claw command)
  moveToPoint(-62.5, -56, 1, 550);                     // drive into the loader
  {
    // Square up to 270 (facing you). Drives the side that turns it the right
    // way FORWARD, so it keeps pushing into the loader.
    double err = fmod(270 - getInertialHeading(), 360.0);
    if (err > 180) err -= 360;
    if (err < -180) err += 360;
    swing(270, err > 0 ? left : right, 1, 400, true, 12);
  }
  {
    // Wall resets, at least 250 ms total:
    //   left sensor  -> right wall -> fixes y
    //   front sensor -> near wall  -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }

  // Out of the loader and into goal A.
  moveToPoint(-53, y_pos, -1, 650, false);             // back straight out, no stop
  turnToPoint(-49, -29.5, 1, 600);                       // face goal A

  moveLiftDelayed(35, 0, 2000);                      // lift starts 0.1 s into the drive

  moveToPoint(-49, -29.5, 1, 850);                       // touching spot + 1 in
  wait(100, msec);                                     // settle before the drop

  cascade::moveTo(30, 300, 11, true);                  // lower onto the goal

  claw::score();                                       // let go
#pragma endregion


#pragma region DELIVERY 5 -- cup from the row on the near wall onto goal A
  // ==========================================================================
  // DELIVERY 5 -- cup from the row on the near wall onto goal A
  // ==========================================================================

  driveTo(-10, 550);                                   // back away
  cascade::moveTo(0, 500);                             // lift down

  turnToPoint(-64, -25.75, 1, 520);                       // face the cup row
  claw::stop();                                      // intake (rollers run until the next claw command)

  // Fast, then slow for the last stretch so it doesn't knock the pin over,
  // then swing square to the wall.
  moveToPoint(-64, -25.75, 1, 550, false, 6);             // the rest at 5 V
  swing(270, right, 1, 300, true, 7);
  claw::intake();
  driveTo(6, 250);                        // let the claw pick up the cup

  // Leave the wall: turn so the back points down the wall (away from goal A),
  // lift, and back up. Clips goal A -> raise the 330 toward 360.
  turnToAngle(330, 500);
  cascade::moveTo(45, 1500);
  driveTo(-19, 650);
>>>>>>> 081db60a1e6296beb244e1dd2362d5d310112a1e

  turnToPoint(-48, -26.5, 1, 550);                       // face goal A
  moveToPoint(-48, -26.5, 1, 900, true, 8);              // drive in at 8 V


  cascade::moveTo(35, 450, 12, true);                  // lower onto the goal
  claw::score();                                       // let go
#pragma endregion


#pragma region DELIVERY 6 -- loader load onto goal B (stack 1: lift 10, drop 0)
  // ==========================================================================
  // DELIVERY 6 -- loader load onto goal B (stack 1: lift 10, drop 0)
  //
  // Deliveries 6-10 all go loader -> goal B. Each one: back away from the
  // last goal, into the loader (square up + wall resets), back straight out,
  // swing to face 90 (the swing shifts the robot onto goal B's line, so the
  // drive in is straight), drive in, lower, let go. Only the lift and drop
  // heights change, so each load stacks on the one before.
  //
  // Tuning the swings (the last number): the other side spins backward at
  // that fraction of the driven side. Smaller = wider swing, more sideways
  // shift. Ends short of the line -> lower it. Past it -> raise it.
  // ==========================================================================

  // Lower the lift 0.5 s into the back-up: it clears the stack first, and the
  // robot doesn't drive far with the lift up (tippy).
  moveLiftDelayed(0, 500, 1500);
<<<<<<< HEAD
  driveTo(-8, 450, false, 6);
  moveToPoint(-50, -55, -1, 950, true, 9);
  turnToAngle(270, 600, true);
  resetPositionLeft();
  claw::intake();
  moveToPoint(-66, -58.3, 1, 800);
  loaderReset();

  moveToPoint(-50, y_pos, -1, 560, false);
  cascade::moveTo(13, 2000);
  swing(swingDownTo(90), left, -1, 1250, false, 12, 0.25);
  claw::stop();
  moveToPoint(-29, -46, 1, 1100);
  cascade::moveTo(0, 850, 12, true);
  resetPositionBack();
  claw::score(250, 700);

  // delivery 7: right-wall cup -> goal B, stack 2
  driveTo(-9, 550);
  cascade::moveTo(0, 500);
  turnToPoint(-22, -64, 1, 520);
  claw::intake();
  moveToPoint(-22, -64, 1, 700, false, 6);
  swing(180, left, 1, 300, true, 7);
  driveTo(8, 550);

  turnToAngle(120, 500);
  cascade::moveTo(20, 1500);
  driveTo(-13, 650);
  turnToPoint(-26.5, -47, 1, 550);
  moveToPoint(-26.5, -47, 1, 900, true, 8);
  cascade::moveTo(10, 450, 12, true);
  goalBReset();
  claw::score();
=======
  moveToPoint(-50, -48.5, -1, 750, true, 12);          // back away from goal A
  turnToPoint(-65, -57, 1, 750);                     // face the loader
  claw::intake();                                      // intake (rollers run until the next claw command)
  moveToPoint(-64.5, -57, 1, 750, true, 6);                     // drive into the loader
  {
    // Square up to 270 (facing you), pushing into the loader.
    double err = fmod(270 - getInertialHeading(), 360.0);
    if (err > 180) err -= 360;
    if (err < -180) err += 360;
    swing(270, err > 0 ? left : right, 1, 400, true, 12);
  }
  {
    // Wall resets, at least 250 ms total:
    //   left sensor  -> right wall -> fixes y
    //   front sensor -> near wall  -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::stop();

  moveToPoint(-50, y_pos, -1, 560, false);             // back straight out of the loader
  cascade::moveTo(15, 2000);                           // lift
  swing(swingDownTo(90), left, -1, 1250, false, 12, 0.2);  // swing onto goal B's line, no settle
  moveToPoint(-27.5, -47.5, 1, 1100);                    // into goal B: touching spot + 1 in

  cascade::moveTo(0, 850, 12, true);                   // lower onto the goal
  claw::score(250, 700);                               // let go (waits >= 250 ms for it to open)
#pragma endregion

>>>>>>> 081db60a1e6296beb244e1dd2362d5d310112a1e

#pragma region DELIVERY 7 -- loader load onto goal B (stack 2: lift 20, drop 10)
  // ==========================================================================
  // DELIVERY 7 -- loader load onto goal B (stack 2: lift 20, drop 10)
  // ==========================================================================

<<<<<<< HEAD
  moveToPoint(-50, y_pos, -1, 750, false);
  cascade::moveTo(25, 2000);
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.2);
  moveToPoint(-27.5, -47, 1, 1200);
  cascade::moveTo(15, 850, 12, true);
  goalBReset();
  claw::score(250, 700);
=======
  moveLiftDelayed(0, 500, 1500);                       // lift down 0.5 s into the back-away
  driveTo(-12, 700, false, 12, 3);                     // back away, no stop (hands off 3 in early)
  swing(swingDownTo(270), left, -1, 1300, false, 12, 0.2); // swing onto the loader's line, no settle
  claw::intake();                                      // intake (rollers run until the next claw command)
  moveToPoint(-61.5, -58, 1, 750);                   // into the loader
  {
    // Wall resets IN the loader, at least 250 ms -- doubles as the load time:
    //   left sensor  -> right wall -> fixes y
    //   front sensor -> near wall  -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
>>>>>>> 081db60a1e6296beb244e1dd2362d5d310112a1e

  moveToPoint(-50, y_pos, -1, 750, false);             // back straight out of the loader
  cascade::moveTo(20, 2000);                           // lift
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.2);  // swing onto goal B's line, no settle
  moveToPoint(-27.5, -48, 1, 1200);                    // into goal B: touching spot + 1 in

<<<<<<< HEAD
  moveToPoint(-50, y_pos, -1, 750, false);
  cascade::moveTo(40, 2000);
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.2);
  moveToPoint(-27.5, -47, 1, 1200);
  cascade::moveTo(30, 850, 12, true);
  goalBReset();
  claw::score(250, 700);
=======
  cascade::moveTo(10, 850, 12, true);                  // lower onto the goal
  claw::score(250, 700);                               // let go (waits >= 250 ms for it to open)
#pragma endregion
>>>>>>> 081db60a1e6296beb244e1dd2362d5d310112a1e


<<<<<<< HEAD
  moveToPoint(-50, y_pos, -1, 750, false);
  cascade::moveTo(45, 2000);
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.2);
  moveToPoint(-27.5, -47, 1, 1200);
  cascade::moveTo(35, 850, 12, true);
  goalBReset();
  claw::score(250, 700);
=======
#pragma region DELIVERY 8 -- loader load onto goal B (stack 3: lift 25, drop 15)
  // ==========================================================================
  // DELIVERY 8 -- loader load onto goal B (stack 3: lift 25, drop 15)
  // ==========================================================================
>>>>>>> 081db60a1e6296beb244e1dd2362d5d310112a1e

  moveLiftDelayed(0, 500, 1500);                       // lift down 0.5 s into the back-away
  driveTo(-12, 700, false, 12, 3);                     // back away, no stop (hands off 3 in early)
  swing(swingDownTo(270), left, -1, 1300, false, 12, 0.2); // swing onto the loader's line, no settle
  claw::intake();                                      // intake (rollers run until the next claw command)
  moveToPoint(-62, -57.5, 1, 750);                   // into the loader
  {
    // Wall resets IN the loader, at least 250 ms -- doubles as the load time:
    //   left sensor  -> right wall -> fixes y
    //   front sensor -> near wall  -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }

<<<<<<< HEAD
  moveToPoint(-50, y_pos, -1, 750, false);
  cascade::moveTo(50, 2000);
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.25);
  moveToPoint(-27.5, -47, 1, 1600, true, 5);
  cascade::moveTo(40, 850, 6, true);
  goalBReset();
  wait(300, msec);
  claw::score(350, 700);

  // delivery 12: loader -> right toggle -> center goal
  moveLiftDelayed(0, 500, 1500);
  driveTo(-12, 900, false, 6, 3);
  swing(swingDownTo(270), left, -1, 1300, false, 12, 0.1);
  claw::intake();
  moveToPoint(-61.5, -56.5, 1, 650);
  loaderReset();
=======
  moveToPoint(-50, y_pos, -1, 750, false);             // back straight out of the loader
  cascade::moveTo(35, 2000);                           // lift
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.2);  // swing onto goal B's line, no settle
  moveToPoint(-27.5, -48, 1, 1200);                    // into goal B: touching spot + 1 in

  cascade::moveTo(15, 850, 12, true);                  // lower onto the goal
  claw::score(250, 700);                               // let go (waits >= 250 ms for it to open)
#pragma endregion
>>>>>>> 081db60a1e6296beb244e1dd2362d5d310112a1e


#pragma region DELIVERY 9 -- loader load onto goal B (stack 4: lift 35, drop 30)
  // ==========================================================================
  // DELIVERY 9 -- loader load onto goal B (stack 4: lift 35, drop 30)
  // ==========================================================================

  moveLiftDelayed(0, 500, 1500);                       // lift down 0.5 s into the back-away
  driveTo(-12, 700, false, 12, 3);                     // back away, no stop (hands off 3 in early)
  swing(swingDownTo(270), left, -1, 1300, false, 12, 0.2); // swing onto the loader's line, no settle
  claw::intake();                                      // intake (rollers run until the next claw command)
  moveToPoint(-61.5, -57.5, 1, 750);                   // into the loader
  {
    // Wall resets IN the loader, at least 250 ms -- doubles as the load time:
    //   left sensor  -> right wall -> fixes y
    //   front sensor -> near wall  -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }

  moveToPoint(-50, y_pos, -1, 750, false);             // back straight out of the loader
  cascade::moveTo(40, 2000);                           // lift
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.2);  // swing onto goal B's line, no settle
  moveToPoint(-27.5, -48, 1, 1200);                    // into goal B: touching spot + 1 in

  cascade::moveTo(30, 850, 12, true);                  // lower onto the goal
  claw::score(250, 700);                               // let go (waits >= 250 ms for it to open)
#pragma endregion


#pragma region DELIVERY 10 -- loader load onto goal B (stack 5: lift 45, drop 35)
  // ==========================================================================
  // DELIVERY 10 -- loader load onto goal B (stack 5: lift 45, drop 35)
  // ==========================================================================

  moveLiftDelayed(0, 500, 1500);                       // lift down 0.5 s into the back-away
  driveTo(-12, 700, false, 12, 3);                     // back away, no stop (hands off 3 in early)
  swing(swingDownTo(270), left, -1, 1300, false, 12, 0.2); // swing onto the loader's line, no settle
  claw::intake();                                      // intake (rollers run until the next claw command)
  moveToPoint(-61.5, -57.5, 1, 750);                   // into the loader
  {
    // Wall resets IN the loader, at least 250 ms -- doubles as the load time:
    //   left sensor  -> right wall -> fixes y
    //   front sensor -> near wall  -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }

  moveToPoint(-50, y_pos, -1, 750, false);             // back straight out of the loader
  cascade::moveTo(45, 2000);                           // lift
  swing(swingDownTo(90), left, -1, 1300, false, 12, 0.25);  // swing onto goal B's line, no settle
  moveToPoint(-27.5, -48, 1, 1200);                    // into goal B: touching spot + 1 in

  cascade::moveTo(35, 850, 12, true);                  // lower onto the goal
  claw::score(250, 700);                               // let go (waits >= 250 ms for it to open)
#pragma endregion


#pragma region DELIVERY 11 -- last loader load: right toggle, then the center goal
  // ==========================================================================
  // DELIVERY 11 -- last loader load: right toggle, then the center goal
  // ==========================================================================

  moveLiftDelayed(0, 500, 1500);                       // lift down 0.5 s into the back-away
  driveTo(-12, 700, false, 12, 3);                     // back away, no stop (hands off 3 in early)
  swing(swingDownTo(270), left, -1, 1300, false, 12, 0.1); // swing onto the loader's line, no settle
  claw::intake();                                      // intake (rollers run until the next claw command)
  moveToPoint(-61.5, -57.5, 1, 750);                   // into the loader
  {
    // Wall resets IN the loader, at least 250 ms -- doubles as the load time:
    //   left sensor  -> right wall -> fixes y
    //   front sensor -> near wall  -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }

  // Back out of the loader along the right wall, without stopping at (-24, -58).
  moveToPoint(-24, -58, -1, 1000, false);
  moveToPoint(0, -58, -1, 1000);

  // Face 0 (your left) so the back points at the toggle, and back into it.
  turnToAngle(0, 800);
  driveTo(-20, 600);

  cascade::moveTo(20, 1500);                           // lift while driving
  moveToPoint(0, -10, 1, 2000);                        // to the center goal: touching spot + 1 in

  cascade::moveTo(10, 800, 12, true);                  // lower onto the goal
  claw::score();                                       // let go
#pragma endregion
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
  // (claw::onCupClosed removed with the claw lidar)  // the driver-only "lift 10 in after a pin" is off in auton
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
