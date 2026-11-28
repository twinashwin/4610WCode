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
  if (st != claw::State::Intaking && st != claw::State::Closed &&
      st != claw::State::Holding) return;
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
    double d = claw::sensorIn();  // -1 = sees nothing
    bool lidar_sees_cup = grab_use_lidar && claw_open && d >= grab_min_in && d <= grab_max_in;

    // Distance left to the stopping point. The cup is grab_past_in before
    // it, so this dropping to grab_past_in means the robot is level with it.
    bool at_cup = hypot(grab_end_x - x_pos, grab_end_y - y_pos) <= grab_past_in + grab_early_in;

    if (lidar_sees_cup || at_cup) {
      claw::intake(-1, true);  // intake; switches to closed once the cup is inside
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
    claw::intake(-1, true);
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

// Runs in its own thread: wait 0.5 s, then lower the lift to the bottom.
// Started right as the robot begins backing off a goal, so the lift clears
// the stack first and then comes down while the robot is still backing up --
// one motion, and the robot isn't driving far with the lift up (tippy).
static void lowerLiftAfterHalfSecond() {
  wait(500, msec);
  cascade::moveTo(0, 1500);
}

/*
 * skills
 *
 * The skills autonomous, top to bottom.
 *
 * FIELD COORDINATES (inches, (0, 0) = field center, walls at +-70)
 *   From the driver's spot, with the robot starting at heading 90:
 *     +x = away from you        -x = toward you (the "near wall")
 *     +y = to your left         -y = to your right (the "right wall")
 *   Heading: 0 = +y, 90 = +x, 180 = -y, 270 = -x (toward you).
 *
 * THE ROUTE
 *   Goal A (-48, -24): delivery 1 = preload, 2 = cup at (-24, -24),
 *                      3 = cup at (-48, -48), 4 = loader load,
 *                      5 = cup from the left-wall row.
 *   Goal B (-24, -48): six loader loads, each stacked 5 in higher.
 *   Loader: on the near wall at about (-67, -60).
 *
 * READING THE MOTION CALLS (the last number is always a time limit in ms;
 * a move ends as soon as it arrives, the limit only cuts it short)
 *   moveToPoint(x, y, dir, ms, ...)  drive to a point. dir 1 = forward,
 *                                    -1 = backward. A 'false' after the time
 *                                    means "don't stop, roll into the next move".
 *   turnToPoint(x, y, dir, ms)       turn in place to face a point.
 *   turnToAngle(heading, ms)         turn in place to a heading.
 *   swingToPoint(x, y, dir, side, ms) turn by driving one side only.
 *   boomerang(x, y, dir, heading, curve, ms)  curve to a point and arrive on
 *                                    a heading (curve .4 = how wide the arc is).
 *   driveTo(inches, ms, ...)         drive straight; negative = backward.
 *
 * LIFT AND CLAW
 *   cascade::moveTo(h, ms)           start lifting to h inches (doesn't wait).
 *   cascade::moveTo(h, ms, volts, true)  lower/raise to h and WAIT until
 *                                    there (ms max). Used for every drop.
 *   claw::open() / claw::intake()    open / close with the rollers spinning.
 *   claw::intake(-1, true)           intake, then switch to closed (rollers
 *                                    off) the moment the lidar sees a cup.
 *   claw::score()                    open to release (waits 350-700 ms
 *                                    for the claw to open), re-close after
 *                                    the next drive.
 *
 * WALL RESETS
 *   resetPositionLeft() fixes ONE coordinate using the distance sensor on the
 *   robot's left side, from whichever wall it sees. It skips itself if the
 *   reading looks wrong (bad angle, too near a corner, more than 8 in off).
 */
void skills() {
  // Print when this program was built, so the terminal shows which version
  // is actually on the brain.
  printf("# skills: built %s %s\n", __DATE__, __TIME__);

  // ==========================================================================
  // START
  // ==========================================================================

  // The robot starts against the near wall, facing 90 (away from the driver).
  // The back distance sensor then corrects the starting x.
  setPos(-68, -6, 90);
  resetPositionBack();

  // The lift starts at the bottom, so call that height 0 (nothing moves).
  cascade::zeroHere();


  // ==========================================================================
  // DELIVERY 1 -- score the preload on goal A
  // ==========================================================================

  // Lift the preload to 10 in. This runs in the background while the robot
  // drives.
  cascade::moveTo(10, 2000, 12);

  // Arc into goal A with two chained drives:
  //   1. Short drive forward to (-59, -7). 'false' + the 4 at the end mean it
  //      hands off to the next drive 4 in early without slowing down.
  //   2. Curve into goal A at 8 V (not 12) so it doesn't ram the goal and
  //      rock front to back. Still rocking -> lower the 8.
  // Wider arc: move point 1's x further from the wall. Tighter: closer.
  moveToPoint(-59, -7, 1, 500, false, 12, false, 4);
  moveToPoint(-51, -22, 1, 650, true, 12);  // touching spot + 1 in, so it seats on the goal

  // Lower the preload onto goal A and let go.
  cascade::moveTo(0, 150, 12, true);          // lower to 0 in at 12 V, wait until there (150 ms max)
  claw::score();                               // let go (waits for the claw to open)

  // Back away from goal A.
  driveTo(-19, 600);

  // Re-zero the lift on its bottom stop in the background (the robot keeps
  // moving), and open the claw for the next cup.
  thread zero_lift(zeroLiftInBackground);
  claw::open();


  // ==========================================================================
  // DELIVERY 2 -- grab the cup at (-24, -24)
  // ==========================================================================

  // Face the cup.
  turnToPoint(-24, -24, 1, 300);

  // Drive THROUGH the cup and close on it as the robot passes, based on the
  // robot's position (see driveThroughGrab above). The numbers:
  //   (-30.4, -23) = where to aim, 7 = drive this many inches past it,
  //   9 = max volts, 1500 = time limit.
  driveThroughGrab(-30.4, -22.25, 7, 9, 900, 5);  // closes 5 in before the cup (was the default 3)


  // ==========================================================================
  // DELIVERY 2 -- score the cup on goal A
  // ==========================================================================

  // Face goal A, start lifting to 20 in, and drive in. The lift rises while
  // the robot drives.
  turnToPoint(-48, -26, 1, 720);
  cascade::moveTo(20, 2000);
  moveToPoint(-47.5, -26, 1, 700);             // touching spot (logs: x -46.3) + 1 in, so it seats

  // Lower onto the goal and let go.
  cascade::moveTo(10, 300, 12, true);         // lower to 10 in at 12 V, wait until there (300 ms max)
  claw::score();                               // let go (waits for the claw to open)

  // Back away from goal A and lower the lift.
  driveTo(-10, 500);
  cascade::moveTo(0, 500);


  // ==========================================================================
  // DELIVERY 3 -- grab the cup at (-48, -48)
  // ==========================================================================

  // Open the claw and turn in place to face the cup.
  claw::open();
  turnToPoint(-48, -47.5, 1, 380);

  // Drive through the cup and close on it as the robot passes.
  //   (-48, -48) = aim point, 6 = inches past it, 10 = max volts,
  //   900 = time limit, 8 = close this many inches early.
  //   Robot passes LEFT of the cup  -> make the y more negative.
  //   Robot passes RIGHT of the cup -> make the y less negative.
  driveThroughGrab(-48, -47.25, 6, 8, 900, 9);


  // ==========================================================================
  // DELIVERY 3 -- score the cup on goal A
  // ==========================================================================

  // Face goal A, start lifting to 25 in, and drive in at 8 V (slower) so the
  // robot doesn't bounce off the goal.
  turnToPoint(-50.5, -22, 1, 660);
  cascade::moveTo(25, 1500);
  moveToPoint(-50.5, -30.5, 1, 780, true, 8);      // touching spot (logs: y -29 to -31) + 1 in, so it seats

  // Lower onto the goal and let go.
  cascade::moveTo(15, 200, 12, true);         // lower to 15 in at 12 V, wait until there (200 ms max)
  claw::score();                               // let go (waits for the claw to open)

  // Back away on a slight diagonal toward the loader, so the next drive into
  // the loader is short. Then lower the lift.
  moveToPoint(-53, -62, -1, 900, true, 12);
  cascade::moveTo(0, 500);


  // ==========================================================================
  // DELIVERY 4 -- pick up a load from the loader
  // ==========================================================================

  // Face the near wall (270), start the claw intaking, and drive straight
  // into the loader.
  turnToAngle(270, 700);
  {
    // Two resets, at least 250 ms total, before the drive in so it aims from
    // the corrected position:
    //   left sensor  -> right wall (y = -70) -> fixes y
    //   front sensor -> near wall  (x = -70) -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::intake(-1, true);            
  turnToPoint(-61.5, -58.5, 1, 500);           // intake; closes the moment the lidar sees the cup inside
  moveToPoint(-61.5, -58.5, 1, 750);
  wait(100, msec);                // loader point, measured on the robot


  // ==========================================================================
  // DELIVERY 4 -- score the loader load on goal A
  // ==========================================================================

  // From the loader into goal A:
  //   1. Back straight out to x = -50 ('false' = don't stop).
  //   2. Start lifting to 35 in (background).
  //   3. Turn to face the goal.
  //   4. Drive straight in. (x was already reset at the loader.)
  moveToPoint(-52, y_pos, -1, 750, false);
  cascade::moveTo(35, 2000);
  turnToPoint(-49, -30, 1, 750);

  moveToPoint(-49, -30, 1, 1100);
  wait(100, msec);           // touching spot (log: y -29.1) + 1 in, so it doesn't ram

  // Lower onto the goal. 800 ms: at 400 it timed out with the lift still at
  // 7 in (a 35 in drop takes ~750 ms).
  cascade::moveTo(30, 300, 12, true);         // lower to 30 in at 12 V, wait until there (300 ms max)

  // Let go, back away, and bring the lift all the way down for delivery 5.
  claw::score();
  driveTo(-12, 700);
  cascade::moveTo(0, 500);


  // ==========================================================================
  // DELIVERY 5 -- pick up a cup from the row on the near wall
  // ==========================================================================

  // Face the cup row and start the claw intaking.
  turnToPoint(-64, -27.5, 1, 7500);
  claw::intake(-1, true);                       // intake; closes the moment the lidar sees the cup inside

  // Drive in without stopping, then swing to 270 so the robot is square to
  // the wall. Fast-then-slow so it doesn't knock the pin over:
  //   1. 12 V until 10 in from the pin (the 10 at the end = hand off there,
  //      'false' = don't slow down first).
  //   2. The last 10 in at 6 V, rolling straight into the swing.
  //   3. The swing at 6 V too.
  moveToPoint(-64, -27.5, 1, 700, false, 9, false, 17);
  moveToPoint(-64, -27.5, 1, 800, false, 5);
  swing(270, right, 1, 500, true, 12);

  // Hold at the wall while the claw picks up the cup.
  wait(350, msec);


  // Leave the wall in two straight pieces:
  //   1. Turn to heading 340, so the BACK of the robot points mostly to your
  //      right, angled 20 deg toward the far wall.
  //   2. Back straight up 13 in along that line. From about (-62, -19) that
  //      ends near (-58, -31).
  // Was 315 (a 45 deg line), but that line runs ~7 in from goal A and the
  // robot clipped the goal. 340 clears it by ~11 in. Still clips -> raise 340
  // toward 360 (straight down the wall). Longer back-up -> bigger 13.
  turnToAngle(330, 650);
  cascade::moveTo(45, 1500);
  driveTo(-19, 800);


  // ==========================================================================
  // DELIVERY 5 -- score the cup on goal A
  // ==========================================================================

  // Turn so the FRONT faces goal A, then drive in.
  turnToPoint(-48, -24, 1, 800);
  moveToPoint(-48, -24, 1, 1050);

  // X reset: the left sensor looks at the near wall (x = -70).
  // Pauses at least 250 ms (longer only if the reset needs it).
  {
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }

  // Lower onto the goal and let go.
  cascade::moveTo(35, 450, 12, true);         // lower to 35 in at 12 V, wait until there (450 ms max)
  claw::score();


  // ==========================================================================
  // GOAL B -- go to the loader for the first goal B load
  // ==========================================================================

  // Back away from goal A, face the near wall, start intaking, and drive
  // straight into the loader (same as delivery 4).
  // The lift can't drop on the goal (full stack below), but backing up with
  // it high is tippy: start backing up, and 0.5 s in, the thread starts
  // lowering it -- so it comes down during the back-up.
  thread lower_lift(lowerLiftAfterHalfSecond);
  moveToPoint(-50, -59, -1, 900, true, 12);
  turnToAngle(270, 700);
  {
    // Two resets, at least 250 ms total, before the drive in so it aims from
    // the corrected position:
    //   left sensor  -> right wall (y = -70) -> fixes y
    //   front sensor -> near wall  (x = -70) -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::intake(-1, true);            
  turnToPoint(-63, -59, 1, 500);           // intake; closes the moment the lidar sees the cup inside
  moveToPoint(-63, -59, 1, 750);
  wait(150, msec);              // drive into the loader (sits here while it loads)


  // ==========================================================================
  // GOAL B, TRIPS 1-5
  // All five trips are the same; only the lift and drop heights change so
  // each load stacks on the one before. The loader part copies
  // delivery 4 (which works). Each trip starts with the robot sitting in the
  // loader, intaking:
  //   1. Back straight out to x = -50, then start lifting.
  //   2. Swing 180 on the right wheels to face 90. Pivoting on one side
  //      shifts the robot ~12 in to your left, onto goal B's line (y = -48),
  //      so the drive in is straight.
  //   3. Lower onto goal B and let go.
  //   4. Reload: back away, then the reverse swing -- 180 on the right
  //      wheels to face 270, shifting ~12 in to your right onto the loader's
  //      line -- then the resets (250 ms), intake, and drive straight in.
  // ==========================================================================

  // ---- GOAL B, TRIP 1 (lift 10 in, drop to 0 in) -------------------------------------
  moveToPoint(-50, y_pos, -1, 750, false);      // back straight out of the loader to x = -50
  cascade::moveTo(10, 2000);                    // then start lifting to 10 in
  // ONE 180 swing, 270 -> 90. Left side backs up, right side spins forward
  // at 0.3 of it (the last number) -- a tighter circle, so it doesn't shift
  // too far left. Shifts too far -> raise 0.3.
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  moveToPoint(-24, -48, 1, 1200);               // drive to goal B

  cascade::moveTo(0, 850, 12, true);            // lower to 0 in at 12 V, wait until there (850 ms max)
  claw::score();
  thread lower_lift_b1(lowerLiftAfterHalfSecond);  // 0.5 s into the back-away, lower the lift
  
                                  // let go

  driveTo(-12, 700);                            // reload: back away
  // reverse: ONE 180 swing, 90 -> 270, same tighter circle (0.3).
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  {
    // Two resets, at least 250 ms total, before the drive in so it aims from
    // the corrected position:
    //   left sensor  -> right wall (y = -70) -> fixes y
    //   front sensor -> near wall  (x = -70) -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::intake(-1, true);                       // intake; closes the moment the lidar sees the cup inside
  turnToPoint(-61.5, -58.5, 1, 500);            // face the loader point
  moveToPoint(-61.5, -58.5, 1, 750);            // drive into the loader (point measured on the robot)
  wait(100, msec);                              // sit in the loader while it loads


  // ---- GOAL B, TRIP 2 (lift 20 in, drop to 10 in) ------------------------------------
  moveToPoint(-50, y_pos, -1, 750, false);      // back straight out of the loader to x = -50
  cascade::moveTo(20, 2000);                    // then start lifting to 20 in
  // ONE 180 swing, 270 -> 90. Left side backs up, right side spins forward
  // at 0.3 of it (the last number) -- a tighter circle, so it doesn't shift
  // too far left. Shifts too far -> raise 0.3.
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  moveToPoint(-24, -48, 1, 1200);               // drive to goal B

  cascade::moveTo(10, 850, 12, true);           // lower to 10 in at 12 V, wait until there (850 ms max)
  claw::score();                                // let go
  thread lower_lift_b2(lowerLiftAfterHalfSecond);  // 0.5 s into the back-away, lower the lift

  driveTo(-12, 700);                            // reload: back away
  // reverse: ONE 180 swing, 90 -> 270, same tighter circle (0.3).
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  {
    // Two resets, at least 250 ms total, before the drive in so it aims from
    // the corrected position:
    //   left sensor  -> right wall (y = -70) -> fixes y
    //   front sensor -> near wall  (x = -70) -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::intake(-1, true);                       // intake; closes the moment the lidar sees the cup inside
  turnToPoint(-61.5, -58.5, 1, 500);            // face the loader point
  moveToPoint(-61.5, -58.5, 1, 750);            // drive into the loader (point measured on the robot)
  wait(100, msec);                              // sit in the loader while it loads


  // ---- GOAL B, TRIP 3 (lift 25 in, drop to 15 in) ------------------------------------
  moveToPoint(-50, y_pos, -1, 750, false);      // back straight out of the loader to x = -50
  cascade::moveTo(25, 2000);                    // then start lifting to 25 in
  // ONE 180 swing, 270 -> 90. Left side backs up, right side spins forward
  // at 0.3 of it (the last number) -- a tighter circle, so it doesn't shift
  // too far left. Shifts too far -> raise 0.3.
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  moveToPoint(-24, -48, 1, 1200);               // drive to goal B

  cascade::moveTo(15, 850, 12, true);           // lower to 15 in at 12 V, wait until there (850 ms max)
  claw::score();                                // let go
  thread lower_lift_b3(lowerLiftAfterHalfSecond);  // 0.5 s into the back-away, lower the lift

  driveTo(-12, 700);                            // reload: back away
  // reverse: ONE 180 swing, 90 -> 270, same tighter circle (0.3).
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  {
    // Two resets, at least 250 ms total, before the drive in so it aims from
    // the corrected position:
    //   left sensor  -> right wall (y = -70) -> fixes y
    //   front sensor -> near wall  (x = -70) -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::intake(-1, true);                       // intake; closes the moment the lidar sees the cup inside
  turnToPoint(-61.5, -58.5, 1, 500);            // face the loader point
  moveToPoint(-61.5, -58.5, 1, 750);            // drive into the loader (point measured on the robot)
  wait(100, msec);                              // sit in the loader while it loads


  // ---- GOAL B, TRIP 4 (lift 35 in, drop to 30 in) ------------------------------------
  moveToPoint(-50, y_pos, -1, 750, false);      // back straight out of the loader to x = -50
  cascade::moveTo(35, 2000);                    // then start lifting to 35 in
  // ONE 180 swing, 270 -> 90. Left side backs up, right side spins forward
  // at 0.3 of it (the last number) -- a tighter circle, so it doesn't shift
  // too far left. Shifts too far -> raise 0.3.
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  moveToPoint(-24, -48, 1, 1200);               // drive to goal B

  cascade::moveTo(30, 850, 12, true);           // lower to 30 in at 12 V, wait until there (850 ms max)
  claw::score();                                // let go
  thread lower_lift_b4(lowerLiftAfterHalfSecond);  // 0.5 s into the back-away, lower the lift

  driveTo(-12, 700);                            // reload: back away
  // reverse: ONE 180 swing, 90 -> 270, same tighter circle (0.3).
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  {
    // Two resets, at least 250 ms total, before the drive in so it aims from
    // the corrected position:
    //   left sensor  -> right wall (y = -70) -> fixes y
    //   front sensor -> near wall  (x = -70) -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::intake(-1, true);                       // intake; closes the moment the lidar sees the cup inside
  turnToPoint(-61.5, -58.5, 1, 500);            // face the loader point
  moveToPoint(-61.5, -58.5, 1, 750);            // drive into the loader (point measured on the robot)
  wait(100, msec);                              // sit in the loader while it loads


  // ---- GOAL B, TRIP 5 (lift 45 in, drop to 35 in) ------------------------------------
  moveToPoint(-50, y_pos, -1, 750, false);      // back straight out of the loader to x = -50
  cascade::moveTo(45, 2000);                    // then start lifting to 45 in
  // ONE 180 swing, 270 -> 90. Left side backs up, right side spins forward
  // at 0.3 of it (the last number) -- a tighter circle, so it doesn't shift
  // too far left. Shifts too far -> raise 0.3.
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  moveToPoint(-24, -48, 1, 1200);               // drive to goal B

  cascade::moveTo(35, 850, 12, true);           // lower to 35 in at 12 V, wait until there (850 ms max)
  claw::score();                                // let go
  thread lower_lift_b5(lowerLiftAfterHalfSecond);  // 0.5 s into the back-away, lower the lift

  driveTo(-12, 700);                            // reload: back away
  // reverse: ONE 180 swing, 90 -> 270, same tighter circle (0.3).
  swing(getInertialHeading() - 179.5, left, -1, 1200, true, 12, 0.3);
  {
    // Two resets, at least 250 ms total, before the drive in so it aims from
    // the corrected position:
    //   left sensor  -> right wall (y = -70) -> fixes y
    //   front sensor -> near wall  (x = -70) -> fixes x
    double t0 = Brain.timer(msec);
    resetPositionLeft();
    resetPositionFront();
    double left_ms = 250 - (Brain.timer(msec) - t0);
    if (left_ms > 0) wait(left_ms, msec);
  }
  claw::intake(-1, true);                       // intake; closes the moment the lidar sees the cup inside
  turnToPoint(-61.5, -58.5, 1, 500);            // face the loader point
  moveToPoint(-61.5, -58.5, 1, 750);            // drive into the loader (point measured on the robot)
  wait(100, msec);
  
  // sit in the loader while it loads

  // ==========================================================================
  // RIGHT TOGGLE, THEN THE CENTER GOAL -- with the last loader load
  // ==========================================================================

  // Back out of the loader through (-24, -58) to (0, -58). Backward the whole
  // way (the robot is facing the loader), chained so it doesn't stop at the
  // pass-through point.
  moveToPoint(-24, -58, -1, 1000, false);       // pass through (-24, -58), roll on
  moveToPoint(0, -58, -1, 1000);                // to (0, -58)

  // Flip the right toggle with the BACK of the robot: face 0 (your left), so
  // the back points at the toggle on the right wall, and back 12 in into it.
  turnToAngle(0, 800);
  driveTo(-12, 600);                            // back into the toggle

  // Lift to 20 in and drive forward all the way to the center goal.
  cascade::moveTo(20, 1500);                    // start lifting to 20 in (background)
  moveToPoint(0, 0, 1, 2000);                   // straight ahead to the center goal

  // Lower to 10 in and score the pin.
  cascade::moveTo(10, 800, 12, true);           // lower to 10 in at 12 V, wait until there (800 ms max)
  claw::score();                                // let go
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
