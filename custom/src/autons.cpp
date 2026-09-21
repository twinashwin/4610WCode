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
/*    turnToAngle(deg, ms)             turn in place                          */
/*    moveToPoint(x, y, dir, ms)       drive to a coordinate; dir 1 = forward, */
/*                                     -1 = backward                          */
/*    boomerang(x, y, dir, angle, ...) arrive at a coordinate on a heading     */
/*    swing(deg, side, dir, ms)        turn around one side of the drive       */
/*    curveCircle(deg, radius, dir, ms) arc on a fixed radius to a heading;    */
/*                                     +radius = center on the robot's right;  */
/*                                     see docs/curve-circle.md                */
/*    resetPosition*()                 snap the pose off a field wall          */
/*  The trailing `exit` argument on several of them means "settle before       */
/*  returning"; passing false chains straight into the next movement.          */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "motion/mcl.h"
#include "pid.h"
#include "utils.h"
#include "autons.h"
#include "selector.h"
#include "telemetry.h"
#include "subsystems/cascade.h"
#include "subsystems/chassis.h"
#include "subsystems/claw.h"
#include "subsystems/intake.h"
#include "path/trajectory.h"
#include "path/ramsete.h"
#include "path/ltv.h"
#include "path/follower.h"
#include "tuner/sysid.h"
#include "tuner/sweep.h"
#include "tuner/autotune.h"
#include "tuner/pidtune.h"
#include <cmath>

namespace autons {

// ============================================================================
// PID tuning wrappers
//
// The table needs plain void() functions, so each tuning mode gets one.
// ============================================================================

static void tuneDrive() { calibratePID(1); }
static void tuneTurn() { calibratePID(2); }
static void tuneCascade() { calibratePID(3); }

// ============================================================================
// pathTest
//
// The demo for the trajectory generator and whichever follower `path_follower`
// selects. Debug-only.
//
// Needs a clear area roughly 30 in either side of the centre line and from
// y = -60 to y = +15. Set debug = true and default_routine = Routine::PathTest.
// ============================================================================

static void pathTest() {
  setPos(0, -60, 0);
  correct_angle = 0;

  // An S-curve: both signs of curvature in one run, which is the only shape
  // that catches a sign error in the steering feedforward. A single arc would
  // look fine with the sign inverted.
  //
  // Headings are in the PROJECT's compass convention (0 = +Y, clockwise
  // positive), the same as every setPos() and turnToAngle() above.
  const path::Waypoint route[] = {
    { 0,  -60, 0, 0 },
    { 24, -24, 0, 0 },
    { 0,   12, 0, 0 },
  };

  path::Limits lim = path::defaultLimits();
  path::Trajectory& tr = path::build(route, 3, lim, 1);

  // Print the whole trajectory before driving anything. Every generation bug is
  // obvious in this CSV -- plot x vs y, v vs t, and k vs s -- and invisible on
  // the field, where it just looks like the robot drove somewhere odd.
  path::print(tr);

  // And the gains it is about to be followed with. Same idea one layer up: a
  // wrong gain table is obvious in this CSV -- k2 and k3 should rise smoothly
  // with speed and nothing should be negative -- and invisible on the field.
  if (path_follower == Follower::LTV) path::ltvPrintTable();

  if (!tr.ok) return;

  // exit_radius rather than running the path to its end: the last few inches
  // are where the reference speed is lowest and the follower's authority with
  // it, so the settle belongs to a move built for settling.
  path::follow(tr, 6000, false, 12, 3);
  moveToPoint(0, 12, 1, 1200);
}

// ============================================================================
// The routine table
//
// This is the list the selector screen draws, in this order. The grid in
// selector.cpp holds 10 cells and this table fills all 10 -- the next routine
// means growing GRID_ROWS there first.
//
// The fourth column is which path follower the routine drives its trajectories
// with. Follower::Default means "whatever `path_follower` in config/tuning.cpp
// says", which is what every row says today and what nearly every row should
// keep saying -- a routine that names a controller is making a claim about
// itself, and an unexplained one is worse than none. When you do change one,
// put the reason on the row. docs/path-followers.md is the how-to-decide.
// ============================================================================

const Entry table[] = {
    {Routine::Skills,       "Skills",       skills,       Follower::Default},
    {Routine::AWP,          "AWP",          awpAuto,      Follower::Default},
    {Routine::TwoWallCups,  "Two Wall Cups", twoWallCups, Follower::Default},
    {Routine::OtherQuadrant, "Other Quadrant", otherQuadrant, Follower::Default},
    {Routine::OneEach,      "One Each",     oneEach,      Follower::Default},
    {Routine::DoubleWall,   "Double Wall",  doubleWall,   Follower::Default},
    {Routine::TrackingTest, "Tracking",     trackingTest, Follower::Default},
    {Routine::TuneDrive,    "Tune: Drive",  tuneDrive,    Follower::Default},
    {Routine::TuneTurn,     "Tune: Turn",   tuneTurn,     Follower::Default},
    {Routine::TuneCascade,  "Tune: Lift",   tuneCascade,  Follower::Default},
};

const int count = sizeof(table) / sizeof(table[0]);

void run(Routine id) {
  // The debug-only routines are dispatched here rather than added to the table,
  // so the table stays at exactly the 10 rows the selector grid can draw. See
  // the comment on these values in config/types.h.
  //
  // None of them gets a routine-level follower, deliberately. The tuners each
  // force the controller they are measuring and restore it themselves, and
  // pathTest() is the A/B harness -- it is supposed to show you whatever
  // `path_follower` is currently set to.
  switch (id) {
    case Routine::TuneSysId:    tuner::characterize(); return;
    case Routine::TuneRamsete:  tuner::sweepRamsete(); return;
    case Routine::TuneLTV:      tuner::sweepLTV();     return;
    case Routine::TuneAutoLTV:  tuner::autotune();     return;
    case Routine::TunePidTurn:    tuner::tunePidTurn();    return;
    case Routine::TunePidHeading: tuner::tunePidHeading(); return;
    case Routine::TunePidDrive:   tuner::tunePidDrive();   return;
    case Routine::TunePidCascade: tuner::tunePidCascade(); return;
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
    case Routine::TuneSysId:    return "Tune: SysId";
    case Routine::TuneRamsete:  return "Tune: Ramsete";
    case Routine::TuneLTV:      return "Tune: LTV";
    case Routine::TuneAutoLTV:  return "Tune: LTV Auto";
    case Routine::TunePidTurn:    return "Tune: Turn PID";
    case Routine::TunePidHeading: return "Tune: Heading PID";
    case Routine::TunePidDrive:   return "Tune: Drive PID";
    case Routine::TunePidCascade: return "Tune: Lift PID";
    case Routine::PathTest:     return "Path Test";
    default: break;
  }
  for (int i = 0; i < count; i++) {
    if (table[i].id == id) return table[i].name;
  }
  return "?";
}

// ============================================================================
// Shared opening
// ============================================================================

/*
 * startFromBackWall
 * The opening oneEach uses: seed the pose,
 * snap it off the back wall, drive back into the toggle mech twice to trip it,
 * then drive onto the first goal and open the claw on it.
 *
 * The hits into the wall are SCORING moves, not pose moves: they exist to hit
 * the toggle mech, and nothing about the heading depends on them. The pose and
 * the heading are already set by setPos() / resetPositionBack() /
 * correct_angle above, and the wall resets later in each routine are what keep
 * them honest. Do not delete or shorten the hits on the theory that odometry
 * no longer needs them -- odometry never needed them.
 *
 * The routines that shared it differed only in their starting Y and heading,
 * which are the arguments. awpAuto deliberately does NOT use this -- it seeds off the FRONT
 * sensor, hits the toggle on the opposite side, and runs the intake through
 * the opening, so folding it in here would mean four flags and a helper that
 * does nothing recognisable.
 *
 * - label: what the motion log calls this run
 * - start_y, start_heading: the pose to seed, x is always 60
 */
static void startFromBackWall(const char* label, double start_y,
                              double start_heading) {
  telemetry::startMotionRun(label);

  setPos(60, start_y, start_heading);

  resetPositionBack();
  correct_angle = start_heading;
  telemetry::motionMark("seeded off the back wall");
  cascade::moveTo(2, 5000);

  // Hit the toggle mech. The short forward move backs off the wall, the long
  // reverse move drives into it hard; the pair runs twice because one hit is
  // not reliable enough to count on. This is not a squaring-up move -- the
  // heading is already handled -- so the 1.8 s it costs buys the toggle, not
  // the pose.
  telemetry::motionMark("toggle mech hits");
  driveTo(4, 500, false);
  driveTo(-15, 400, true, 12);
  driveTo(4, 500, false);
  driveTo(-15, 400, true, 12);
  cascade::moveTo(-2, 5000);

  telemetry::motionMark("to the first goal");
  // Target the goal itself, deliberately. The robot cannot reach (46, 21) --
  // its rear meets the goal about 12 inches out and it stops there -- and that
  // is the point: driving into the goal is how the claw ends up on it. A target
  // at the contact point instead leaves the robot parked a foot short, which
  // arrives beautifully and scores nothing.
  moveToPoint(46, 21, -1, 1500, false, 8);
  driveTo(-1, 1500, true, 4);
  claw::down();
  wait(750, msec);
  claw::open();
  wait(500, msec);
}

// ============================================================================
// Match routines
// ============================================================================

/*
 * skills
 * Programming skills run. Starts at (-66, -4) facing 270, seeded off the front
 * and left walls.
 *
 * Scores the preload onto the first goal, works round to the match loader with
 * a series of swings, then runs six pin cups: load a pin, lift, carry it to a
 * goal (cups #1-#4) or to the center (cups #5-#6), set it down and release.
 * Each cup is marked "pin cup #N" below, and every lift call is tagged with the
 * cup it belongs to.
 *
 * THE LIFT RUNS ON TIMES HERE, not heights -- cascade::moveFor(msec), positive
 * up and negative down. The sensor only sees the bottom few inches, so a height
 * move above that could only ever end on its own timeout; every call below says
 * in milliseconds what the old one was doing in practice, and the old target is
 * kept in the comment so the intent is not lost.
 *
 * WHAT TO RE-TIME, and in this order:
 *   - the raises. Every one of them was capped at its 1000 ms timeout, so the
 *     lift went to the SAME place whether the call asked for 12 or 40. If these
 *     goals are meant to stack progressively higher, that is done here, by
 *     giving each raise a longer duration than the one before.
 *   - moveFor(-450), the only descent that must stop part-way. Every other
 *     descent runs into the floor and ends there, which is self-correcting; this
 *     one sets the goal down on the stack, so it is the one worth a stopwatch.
 * Descents are deliberately over-long: they end on the floor, not on the clock.
 */
void skills() {
  setPos(-66, -4, 270);
  resetPositionFront();
  resetPositionLeft();
  telemetry::printPos();
  wing.set(true);
  cascade::moveFor(500);         // preload
  driveTo(-2, 500, false);
  driveTo(15, 400, true, 12);
  intake_motor.stop();
  driveTo(-4, 700, false);
  driveTo(15, 400, true, 12);
   turnToPoint(-46, -24, -1, 1000);
  moveToPoint(-46, -24, -1, 1000, true, 3);
 // moveToPoint(-50, -20, -1, 1500, trfalseue, 12);
  wait(300, msec);
  cascade::moveFor(-500);       // preload
  wait(250, msec);
  claw::open();
wait(250, msec);
 // moveToPoint(-50, -20, -1, 1500, trfalseue, 12);
  telemetry::printPos();
std::cout << "Goal pos ^" << std::endl;
   driveTo(12, 1000, false);
  cascade::moveFor(-1000);       // preload

  swing(280, left, -1, 2000, false);
  driveTo(-15, 2000, true);
  swing(0, right, -1, 2000, true);
  //cascade::moveTo(1.5, 1000);
  driveTo(-15, 1000, true);
  boomerang(-52, -59, -1, 90, 0.2, 3000, true, 9);

  turnToAngle(90, 1000);
    telemetry::printPos();
    cascade::moveTo(2, 1000);
  std::cout << "Match loader pos ^" << std::endl;

  // pin cup #1
  moveToPoint(-70, -58, -1, 2000);

  driveTo(-12, 1000);
  claw::close();

  wait(500, msec);
  driveTo(7, 1000);
  cascade::moveFor(1000);        // pin cup #1
  wait(500, msec);
  resetPositionRight();
  resetPositionBack();
  turnToPoint(-48, -26, -1, 1000, 7);
  moveToPoint(-48, -26, -1, 1500, true, 5);
  resetPositionRight();
  telemetry::printPos();
  std::cout << "Goal pos ^" << std::endl;
  cascade::moveFor(-450);        // pin cup #1
  wait(1, sec);
  claw::open();

  // pin cup #2
  driveTo(5, 1000);
  turnToAngle(180, 1000);
  telemetry::printPos();
  cascade::moveFor(-1000);       // pin cup #2
  moveToPoint(-52, -60, 1, 2000);
   cascade::moveTo(2, 1000);
  turnToAngle(90, 1000);
  driveTo(-12, 1000);
  claw::close();
  driveTo(-3, 400);
  wait(500, msec);
  
  driveTo(7, 1000);
  resetPositionRight();
  resetPositionBack();
  cascade::moveFor(1750);   
    wait(1000, msec);
     // pin cup #2
  turnToPoint(-48, -26, -1, 1000, 7);
  moveToPoint(-48, -26, -1, 2000, true, 5);
    telemetry::printPos();
  std::cout << "Goal pos ^" << std::endl;
  cascade::moveFor(-750);       // pin cup #2
  wait(1, sec);
  claw::open();
  
  // pin cup #3
   driveTo(5, 1000);
  turnToAngle(180, 1000);
  telemetry::printPos();
    cascade::moveFor(-1000);       // pin cup #2

  moveToPoint(-52, -60, 1, 2000);
      cascade::moveTo(2, 1000);
  turnToAngle(90, 1000);
  driveTo(-12, 1000);
  claw::close();
    driveTo(-3, 400);

  wait(500, msec);
  driveTo(7, 1000);
  resetPositionRight();
  resetPositionBack();
  cascade::moveFor(2000); 
    wait(750, msec);
       // pin cup #3
  turnToPoint(-48, -26, -1, 1000, 7);
  moveToPoint(-48, -26, -1, 2000, true, 5);
    telemetry::printPos();
  std::cout << "Goal pos ^" << std::endl;
  cascade::moveFor(-600);       // pin cup #3
  wait(1, sec);
  claw::open();

  // pin cup #4
   driveTo(5, 1000);
  turnToAngle(180, 1000);
    cascade::moveFor(-1000);       //
  telemetry::printPos();
  moveToPoint(-52, -60, 1, 2000);
  wait(500, msec);
      cascade::moveTo(2, 1000);

  turnToAngle(90, 1000);
  driveTo(-12, 1000);
  claw::close();
    driveTo(-3, 400);

  wait(500, msec);
  driveTo(7, 1000);
  resetPositionRight();
  resetPositionBack();
  cascade::moveFor(2000);
    wait(1250, msec);
        // pin cup #4
  turnToPoint(-48, -26, -1, 1000, 7);
  moveToPoint(-48, -26, -1, 2000, true, 5);
    telemetry::printPos();
  std::cout << "Goal pos ^" << std::endl;
  cascade::moveFor(-300);       // pin cup #4
  wait(1, sec);
  claw::open();

   // pin cup #5
   driveTo(5, 1000);
  turnToAngle(180, 1000);
    cascade::moveFor(-1000);       //
  telemetry::printPos();
  moveToPoint(-52, -60, 1, 2000);
    cascade::moveTo(2, 1000);
  turnToAngle(90, 1000);
  driveTo(-12, 1000);
  claw::close();
    driveTo(-3, 400);

  wait(500, msec);
  driveTo(7, 1000);
  resetPositionRight();
  resetPositionBack();
  cascade::moveFor(2500);        // pin cup #4
  wait(1750, msec);
  turnToPoint(-48, -26, -1, 1000, 7);
  moveToPoint(-48, -26, -1, 2000, true, 5);
    telemetry::printPos();
  std::cout << "Goal pos ^" << std::endl;
  cascade::moveFor(-300);       // pin cup #4
  wait(1, sec);
  claw::open();
  driveTo(12, 1000);
   cascade::moveFor(-1000);
   turnToPoint(0, 0, -1, 1000);
   moveToPoint(0, 0, -1, 1000, false, 12);
// match load upsidedown
  //  driveTo(5, 1000);
  // turnToAngle(180, 1000);
  // cascade::moveFor(-1000);       //
  // telemetry::printPos();
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(86, 1000);
  // driveTo(-12, 1000);
  // claw::close();
  // wait(500, msec);
  // driveTo(7, 1000, false, 12);
  
  // cascade::moveFor(1000);        // mid goal #1
  // turnToPoint(0, 0, -1, 1000);
  // moveToPoint(-24, -24, -1, 2000, false, 12);
  //   turnToPoint(0, 0, -1, 1000);
  //   moveToPoint(0, 0, -1, 2000, true, 6);

  // cascade::moveFor(-1000);       // mid goal #1
  // wait(1, sec);
  // claw::open();

//   // mid goal #2
//   turnToPoint(-48, -60, 1, 1000);
//  moveToPoint(-48, -60, 1, 2000);
//  cascade::moveFor(-1000);   
//   turnToAngle(90, 1000);
//   cascade::moveTo(2, 1000);
//   driveTo(-12, 1000);
//   claw::close();
//   wait(500, msec);
//   driveTo(7, 1000);
//   cascade::moveFor(1000);        // mid goal #2
//   turnToPoint(0, 0, -1, 1000);
//   moveToPoint(-24, -24, -1, 2000, false);
//     turnToPoint(0, 0, -1, 1000);
//     moveToPoint(0, 0, -1, 2000, false);
//   cascade::moveFor(-1000);       // mid goal #2
//   wait(1, sec);
//   claw::open();
}


void awpAuto() {
    setPos(-66, -4, 270);
  resetPositionFront();
  resetPositionLeft();
  telemetry::printPos();
  wing.set(true);

  cascade::moveFor(300);         // preload
  driveTo(-2, 500, false);
  driveTo(15, 400, true, 12);
  driveTo(-4, 700, false);
  driveTo(15, 400, true, 12);
  wing.set(false);
  turnToPoint(-46, -24, -1, 1000);
  moveToPoint(-46, -24, -1, 750);
 // moveToPoint(-50, -20, -1, 1500, trfalseue, 12);
  wait(300, msec);
  cascade::moveFor(-500);       // preload
  wait(250, msec);
  claw::open();
wait(250, msec);
  telemetry::printPos();
std::cout << "Goal pos ^" << std::endl;
   driveTo(12, 1000, true);
  cascade::moveFor(-1000);    
  claw::open();
   // swing(180, right, 1, 1000, false);
   turnToPoint(-69, -24, -1, 1000);
    moveToPoint(-69, -24, -1, 1000, false, 6);
    swing(90, right, -1, 1000, true, 6);
    //intake_motor.stop();
  //   driveTo(-8, 1000, true, 8);
  claw::close();
  cascade::moveFor(700, 9);
  telemetry::motionMark("across to the corner");

    //swing(270, right, -1, 800, true, 12);
turnToAngle(270, 1000, false, 6);
  moveToPoint(-48, -22, -1, 1000, true, 6);
  driveTo(-1, 500, false, 12);
  cascade::moveFor(-500);
  resetPositionFront();
  resetPositionLeft();
  claw::open();
  wait(400, msec);
  driveTo(8, 1000, false, 12);
  swing(315, left, 1, 1000, false, 12);
  cascade::moveFor(150);
  driveTo(-5, 1000, true, 12);
  turnToPoint(-51, -40, -1, 1000, 12);
  moveToPoint(-51, -40, -1, 1000, true, 5);
  //moveToPoint(-53, -42, -1, 4000, true, 4);
  //driveTo(-5, 1000, true, 3);
  claw::close();
  wait(250, msec);

  cascade::moveFor(1000);
  turnToAngle(315, 1000, false, 12);
  driveTo(5, 1000, false, 12);
  swing(15, left, 1, 1000, false, 12);
  driveTo(20, 1000, false, 12);
  moveToPoint(-49, 18, -1, 2000, true, 8);
  cascade::moveFor(-1000);
  claw::open();


    
 //driveTo(3, 1000, false, 12);
//resetPositionBack();
//resetPositionLeft();
telemetry::printPos();

// (The rest of this routine -- a second-goal sequence and several earlier
// attempts -- is in docs/auton-archive.md.)
}
/*
 * twoWallCups
 * Two wall cups auton. A copy of awpAuto: starts at (-66, -4) facing 270,
 * seeded off the front and left walls.
 */
void twoWallCups() {
    setPos(-66, -4, 270);
  resetPositionFront();
  resetPositionLeft();
  telemetry::printPos();
  intake_motor.spin(fwd, 12, volt);
  cascade::moveFor(300);         // preload
  driveTo(-2, 500, false);
  driveTo(15, 400, true, 12);
  intake_motor.stop();
  driveTo(-4, 700, false);
  driveTo(15, 400, true, 12);
  turnToPoint(-46, -24, -1, 1000);
  moveToPoint(-46, -24, -1, 750);
 // moveToPoint(-50, -20, -1, 1500, trfalseue, 12);
  wait(300, msec);
  cascade::moveFor(-500);       // preload
  wait(250, msec);
  claw::open();
wait(250, msec);
  telemetry::printPos();
std::cout << "Goal pos ^" << std::endl;
   driveTo(12, 1000, true);
  cascade::moveFor(-1000);    
  claw::open();
   // swing(180, right, 1, 1000, false);
   turnToPoint(-69, -24, -1, 1000);
    moveToPoint(-69, -24, -1, 1000, false, 6);
    swing(90, right, -1, 1000, true, 6);
    //intake_motor.stop();
  //   driveTo(-8, 1000, true, 8);
  claw::close();
  cascade::moveFor(1000);
  telemetry::motionMark("across to the corner");

    //swing(270, right, -1, 800, true, 12);
    driveTo(-1, 500, false, 12);
turnToAngle(270, 1000, false, 6);
  moveToPoint(-48, -24, -1, 750, true, 6);
  driveTo(-1, 500, false, 12);
  cascade::moveFor(-500);
  resetPositionFront();
  resetPositionLeft();
  claw::open();
  wait(400, msec);
  driveTo(8, 1000, false, 12);
turnToPoint(-58, 13, -1, 1000);
moveToPoint(-58, 13, -1, 1000, true, 12);
   turnToPoint(-69, 28, -1, 1000);
    moveToPoint(-69, 28, -1, 1000, false, 6);
    swing(90, right, -1, 1000, true, 6);
    claw::close();
  cascade::moveFor(800);
  turnToAngle(270, 1000, false, 6);
  moveToPoint(-55, 26, -1, 1000, true, 6);
  driveTo(-1, 500, false, 12);
  cascade::moveFor(-500);


    
 //driveTo(3, 1000, false, 12);
//resetPositionBack();
//resetPositionLeft();
telemetry::printPos();
}

/*
 * otherQuadrant
 * Auton for the other quadrant of the field. Took bottomCup's slot on the
 * selector. Starts at (-4, -66) facing 180, seeded off the front and right
 * walls.
 */
void otherQuadrant() {
  setPos(-4, -66, 180);
  resetPositionRight();
  resetPositionFront();
  telemetry::printPos();
  wing.set(true);
  cascade::moveFor(300);         // preload
driveTo(-2, 500, false);
  driveTo(15, 400, true, 12);
  intake_motor.stop();
  wing.set(false);
  driveTo(-4, 700, false);
  driveTo(15, 400, true, 12);
  turnToPoint(-24, -48, -1, 1000);
  moveToPoint(-24, -48, -1, 1000);
 // moveToPoint(-50, -20, -1, 1500, trfalseue, 12);
  wait(300, msec);
  resetPositionRight();
  cascade::moveFor(-500);       // preload
  claw::open();
wait(250, msec);
  telemetry::printPos();
std::cout << "Goal pos ^" << std::endl;
   driveTo(12, 1000, true);
  cascade::moveFor(-1000);    
  claw::open();
  
  turnToPoint(-28, -72, -1, 1000);
    moveToPoint(-28, -72, -1, 1000, false, 6);
    swing(0, left, -1, 1000, true, 6);
    //intake_motor.stop();
  //   driveTo(-8, 1000, true, 8);
  claw::close();
  cascade::moveFor(1250);
  telemetry::motionMark("across to the corner");

    //swing(270, right, -1, 800, true, 12);
    driveTo(-1, 500, false, 12);
turnToAngle(180, 1000, false, 6);
  moveToPoint(-24, -48, -1, 750, true, 6);
  driveTo(-1, 500, false, 12);
  cascade::moveFor(-750, 8);
  resetPositionFront();
  resetPositionLeft();
  claw::open();
  wait(400, msec);

  driveTo(8, 1000, false, 12);
  cascade::moveFor(-500);
turnToPoint(12, -58, -1, 600);
moveToPoint(12, -58, -1, 1000, true, 12);
resetPositionRight();
   turnToPoint(26, -69, -1, 600);
    moveToPoint(26, -69, -1, 1000, false, 6);
    swing(0, right, -1, 500, true, 6);
    claw::close();
  cascade::moveFor(1000);
  turnToAngle(180, 1000, false, 6);
  moveToPoint(24, -55, -1, 750, true, 6);
  driveTo(-1, 500, false, 12);
  cascade::moveFor(-500);


    
 //driveTo(3, 1000, false, 12);
//resetPositionBack();
//resetPositionLeft();
telemetry::printPos();
}

/*
 * oneEach
 * One goal on each cup. Starts at (60, 4) facing 270, backed against the wall.
 * Opens with startFromBackWall(), then crosses for the second.
 */
void oneEach() {
  startFromBackWall("oneEach", 4, 270);
  driveTo(12, 1000, false, 12);
  turnToAngle(110, 1000);
  moveToPoint(31, 15, -1, 2000, true, 4);
  swing(135, left, -1, 1000);
  driveTo(-2, 1000, true, 4);
  claw::close();
  wait(500, msec);
  cascade::moveTo(15, 1000);
  boomerang(47, -20, -1, -45, 0.4, 2000);
  cascade::moveTo(0, 1000);

}

/*
 * doubleWall
 * Double wall auton. Starts at (-66, -4) facing 270, seeded off the front and
 * left walls.
 */
void doubleWall() {
  setPos(-66, -4, 270);
  resetPositionFront();
  resetPositionLeft();
  telemetry::printPos();
wing.set(true);
  cascade::moveFor(300);         // preload
  driveTo(-2, 500, false);
  driveTo(15, 400, true, 12);
  intake_motor.stop();
  driveTo(-4, 700, false);
  driveTo(15, 400, true, 12);
  turnToPoint(-46, -24, -1, 1000);
  moveToPoint(-46, -24, -1, 750);
 // moveToPoint(-50, -20, -1, 1500, trfalseue, 12);
  wait(300, msec);
  cascade::moveFor(-500);       // preload
  wait(250, msec);
  claw::open();
  wait(250, msec);
  telemetry::printPos();
std::cout << "Goal pos ^" << std::endl;
   driveTo(12, 1000, true);
  cascade::moveFor(-1000);    
  claw::open();
   // swing(180, right, 1, 1000, false);
   turnToPoint(-67, -24, -1, 1000);
   cascade::moveFor(100);
    moveToPoint(-67, -24, -1, 1000, false, 6);
    swing(90, right, -1, 1000, true, 6);
    //intake_motor.stop();
  //   driveTo(-8, 1000, true, 8);
  claw::close();
  cascade::moveFor(700, 9);
  telemetry::motionMark("across to the corner");

    //swing(270, right, -1, 800, true, 12);
turnToAngle(270, 1000, false, 6);
  moveToPoint(-48, -22, -1, 1000, true, 6);
  driveTo(-1, 500, false, 12);
  cascade::moveFor(-500);
  resetPositionFront();
  resetPositionLeft();
  claw::open();
  wait(100, msec);
  driveTo(5, 1000, false, 12);
  swing(180, left, 1, 1000, false, 12);
  moveToPoint(-55, 7, -1, 2000, true, 12);
  wait(100, msec);
  resetPositionFront();
  turnToPoint(-69, 24, -1, 1000);
  moveToPoint(-69, 24, -1, 1000, false, 6);
  swing(90, left, -1, 1000, true, 6);
  claw::close();
  cascade::moveFor(1000);
}

// ============================================================================
// Test and tuning routines
// ============================================================================

void trackingTest() {
  // setPos(), not a direct write: the odom thread is already running, and
  // assigning x_pos/y_pos underneath it races its own integration. setPos hands
  // the request to the tracker, which applies it and re-seeds its prev_* state
  // in one iteration.
  //
  // It also uses setRotation() internally. setHeading() -- which this used to
  // call -- moves a DIFFERENT accumulator to the one getInertialHeading() and
  // all of odometry read, so the heading here never actually zeroed. See the
  // same note in calibratePID() below.
  setPos(0, 48, 0);
  while (true) {
    telemetry::printPos();
    wait(3, sec);
  }
}

void calibratePID(int mode) {
  // Zero the pose so the readout is relative to the start of the test: a clean
  // 48" drive reads ~(0, 48); a 90 degree turn ends at heading 90.
  //
  // Use setRotation, not setHeading: getInertialHeading() (and the odom / turn
  // code) read inertial_sensor.rotation(), a separate accumulator that
  // setHeading() does not touch. setPos() does exactly that internally, and
  // routes the pose change through the running odom thread rather than writing
  // x_pos/y_pos out from under it.
  setPos(0, 0, 0);
  resetChassis();  // zero drive encoders so the readouts reflect only this move

  if (mode == 1) {
    driveTo(48, 5000);

  } else if (mode == 2) {
    /**
        turnToAngle(90, 5000);
        wait(1, sec); // let the robot settle before reading the pose
        telemetry::printPos();           // console log
        turnToAngle(0, 5000); // return to 0 so you can run the test again without moving the bot
        wait(1, sec); // let the robot settle before reading the pose
        telemetry::printPos();           // console log
        turnToAngle(-90, 5000); // turn to 90 again so you can read the controller screen
        wait(1, sec); // let the robot settle before reading the pose
        telemetry::printPos();           // console log
        turnToAngle(0, 5000); // return to 0 so you can run the test again without moving the bot
        wait(1, sec); // let the robot settle before reading the pose
        telemetry::printPos();           // console log
        turnToAngle(180, 5000); // turn to 90 again so you can read the controller screen
        wait(1, sec); // let the robot settle before reading the pose
        telemetry::printPos();           // console log
        turnToAngle(0, 5000); // return to 0 so you can
    */
    telemetry::printPos();  // console log
    setPos(24, -24, 180);
    moveToPoint(48, -48, 1, 5000);
    wait(1, sec);  // let the robot settle before reading the pose
    telemetry::printPos();
    // turnToAngle(90, 1000);
    wait(1, sec);
    telemetry::printPos();
    resetPositionFront();
    resetPositionRight();

  } else if (mode == 3) {
    // Cascade lift PID tune. The moves are non-blocking, so watchCascadeMove
    // polls the subsystem while streaming telemetry.
    cascade::start();
    cascade::moveTo(6);  // large up-move
    telemetry::watchCascadeMove("up 6");
    cascade::moveTo(2);  // down-move: exposes gravity asymmetry
    telemetry::watchCascadeMove("down 2");
    cascade::moveBy(3);  // relative move from wherever it settled
    telemetry::watchCascadeMove("rel +3");
    cascade::moveTo(28, 6000);  // near-full travel: the lidar has to see it
    telemetry::watchCascadeMove("top 28");
    cascade::moveTo(0, 6000);   // full drop back to the bottom
    telemetry::watchCascadeMove("home 0");
  }

  wait(1.5, sec);  // let the robot settle before reading the pose
  telemetry::printPos();            // console log
  telemetry::printPosController();  // controller screen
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

  double auton_start = Brain.timer(msec);
  autons::run(selector::routine());
  double auton_time = (Brain.timer(msec) - auton_start) / 1000.0;

  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("%s: %.2f s", autons::name(selector::routine()),
                            auton_time);
}
