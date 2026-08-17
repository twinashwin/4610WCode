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
// selector.cpp holds 10 cells and this table now fills all 10 -- an eleventh
// entry will not be reachable on the screen without growing the grid there.
//
// The fourth column is which path follower the routine drives its trajectories
// with. Follower::Default means "whatever `path_follower` in config/tuning.cpp
// says", which is what every row says today and what nearly every row should
// keep saying -- a routine that names a controller is making a claim about
// itself, and an unexplained one is worse than none. When you do change one,
// put the reason on the row. docs/path-followers.md is the how-to-decide.
// ============================================================================

const Entry table[] = {
    {Routine::QualRight,    "Qual Right",   qualRight,    Follower::Default},
    {Routine::AWP,          "AWP",          awpAuto,      Follower::Default},
    {Routine::TopCup,       "Top Cup",      topCup,       Follower::Default},
    {Routine::BottomCup,    "Bottom Cup",   bottomCup,    Follower::Default},
    {Routine::OneEach,      "One Each",     oneEach,      Follower::Default},
    {Routine::Skills,       "Skills",       skills1,      Follower::Default},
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
 * The opening topCup, bottomCup and oneEach all share, verbatim: seed the pose,
 * snap it off the back wall, slam into the wall twice to square up, then drive
 * onto the first goal and open the claw on it.
 *
 * The three differed only in their starting Y and heading, which are the
 * arguments. awpAuto deliberately does NOT use this -- it seeds off the FRONT
 * sensor, slams in the opposite direction, and runs the intake through the
 * opening, so folding it in here would mean four flags and a helper that does
 * nothing recognisable.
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

  // Square up on the wall. Two slams, not one: the first takes out most of the
  // angle and the second confirms it, and a routine that starts crooked loses
  // far more time later than the 1.8 s this costs.
  telemetry::motionMark("wall slams");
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
 * qualRight
 * Right-side qualification auton. Starts at (63, 6.5) facing 90 degrees, with
 * the claw closed and up.
 *
 * Scores two goals: drives out to the first goal, drops onto the pin and grabs
 * it, works it into the corner with a series of swings, releases, then repeats
 * on a second goal and carries it back across the field.
 */
void qualRight() {
  setPos(63, 6.5, 90);
  resetPositionFront();
  correct_angle = 90;
  claw::close();

  // go to first goal
  moveToPoint(49, 19, -1, 1000);
  claw::open();
  moveToPoint(45, 12, 1, 2000, false);
  wing.set(true);
  moveToPoint(63, 15, -1, 1000);

  // work the goal into the corner
  swing(270, right, -1, 750);
  turnToAngle(320, 1000);
  swing(230, right, 1, 1000);
  driveTo(-4, 750);
  swing(270, right, -1, 500);
  driveTo(-3, 500);
  claw::close();
  wing.set(false);

  // second goal
  cascade::moveTo(9, 1000);
  turnToAngle(200, 1000);
  moveToPoint(50, 5, 1, 1000);
  moveToPoint(48, 17, -1, 1000);
  cascade::dropToPin();
  claw::open();
  driveTo(12, 1000, false);
  boomerang(27, 19, -1, 135, 0.4, 1000, true, 12, false);
  wait(500, msec);
  driveTo(-6, 1000, true, 5);
  claw::close();

  // carry back across the field
  cascade::moveBy(18, 1000);
  boomerang(43, -19, -1, -43, 0.4, 4000, false, 12, true);
  driveTo(-6, 1000);
  cascade::dropToPin();
}

/*
 * awpAuto
 * Autonomous win point. Starts at (60, 4) facing 90, backed against the wall so
 * the pose can be snapped off it.
 *
 * Deliberately does NOT use startFromBackWall(): it seeds off the FRONT sensor,
 * slams the opposite way, and runs the intake through the opening.
 */
void awpAuto() {
  // Motion log run banner. No-op unless motion_log is true in config/tuning.cpp
  // -- see the notes there. The motionMark() calls below label the moves in the
  // capture and record the pose going into each phase, including across the
  // swings and the claw work, which the motion log cannot see by itself.
    telemetry::startMotionRun("awpAuto");

    setPos(60, 4, 90);

    resetPositionFront();
    correct_angle = 90;
    intake_motor.spin(fwd, 12, volt);
    wait(500, msec);
    telemetry::motionMark("seeded off the back wall");
    telemetry::motionMark("wall slams");
    driveTo(-2, 500, false);
    driveTo(15, 400, true, 12);
    driveTo(-2, 700, false);
    driveTo(15, 400, true, 12);
  //intake_motor.spin(fwd, 12, volt);

    telemetry::motionMark("to the first goal");
    // Target the goal itself, deliberately. The robot cannot reach (46, 21) --
    // its rear meets the goal about 12 inches out and it stops there -- and that
    // is the point: driving into the goal is how the claw ends up on it. A target
    // at the contact point instead leaves the robot parked a foot short, which
    // arrives beautifully and scores nothing.
    moveToPoint(50, 20, -1, 1500, false, 12);
  cascade::moveTo(1, 1000);
    driveTo(1, 1000);

  wait(500, msec);
      //swing(180, right, -1, 1000);
    claw::open();
    wait(750, msec);
    intake_motor.stop();

    telemetry::motionMark("turn and clear");
    swing(180, right, 1, 1000, false);
    driveTo(12, 1000);
  cascade::moveTo(0, 1000);

    //intake_motor.stop();
    swing(230, right, -1, 1000);
  //   driveTo(-8, 1000, true, 8);
  claw::close();

  telemetry::motionMark("across to the corner");

  driveTo(-8, 1000, false, 8);
    swing(270, right, -1, 800, true, 6);

  driveTo(-4, 1000, true, 6);
  wait(500, msec);
  claw::close();
  driveTo(1, 1000);
  wait(500, msec);
  cascade::moveTo(12, 1000);

    turnToAngle(210, 1000);
  driveTo(14, 1000, false);
  boomerang(47, 22, -1, 180, 0.4, 2500, true, 8);
  driveTo(-1, 1000, true, 12);
  cascade::moveTo(0, 1000);
  wait(250, msec);
  claw::open();
  wait(500, msec);
  //swing(235, left, 1, 1000);
  driveTo(20, 1000);

 //driveTo(3, 1000, false, 12);
//resetPositionBack();
//resetPositionLeft();
telemetry::printPos();

// (The rest of this routine -- a second-goal sequence and several earlier
// attempts -- is in docs/auton-archive.md.)
}
/*
 * topCup
 * Top cup auton. Starts at (60, -4) facing 90, backed against the wall. Shares
 * startFromBackWall()'s opening with bottomCup and oneEach, then works the goal
 * into the corner and goes back out for a second one.
 */
void topCup() {
  startFromBackWall("topCup", -4, 90);

   telemetry::motionMark("turn and clear");
   swing(180, right, 1, 1000, false);
   driveTo(12, 1000);

   //intake_motor.stop();
  swing(210, right, -1, 1000);
//   driveTo(-8, 1000, true, 8);
 //claw::close();

telemetry::motionMark("across to the corner");

driveTo(-7, 1000, false, 6);
  swing(270, right, -1, 1000, true, 6);

 driveTo(-4, 1000, true, 6);
 wait(500, msec);
 claw::close();
 driveTo(1, 1000);
 wait(500, msec);
 cascade::moveTo(12, 1000);

  turnToAngle(210, 1000);
 driveTo(14, 1000, false);
 boomerang(47, 22, -1, 135, 0.4, 4000, true, 8);
 driveTo(-1, 1000, true, 12);
 cascade::moveTo(0, 1000);
 wait(500, msec);
 claw::open();
 wait(500, msec);
 driveTo(10, 1000, false, 12);
 swing(110, left, -1, 1000);
 moveToPoint(26, 20, -1, 2000, true);
 swing(135, left, -1, 1000);
 driveTo(-2, 1000, true, 4);
 claw::close();
 wait(500, msec);
 cascade::moveTo(15, 1000);
 boomerang(47, -20, -1, -45, 0.4, 2000);
 cascade::moveTo(0, 1000);
 claw::open();

 

}

/*
 * bottomCup
 * Bottom cup auton. Starts at (60, 4) facing 270, backed against the wall.
 * Same opening as topCup (see startFromBackWall), through the first goal and
 * the corner, then stops.
 */
void bottomCup() {
  startFromBackWall("bottomCup", 4, 270);

   telemetry::motionMark("turn and clear");
   swing(180, right, 1, 1000, false);
   driveTo(12, 1000);

   //intake_motor.stop();
  swing(210, right, -1, 1000);
//   driveTo(-8, 1000, true, 8);
 //claw::close();

telemetry::motionMark("across to the corner");

driveTo(-7, 1000, false, 6);
  swing(270, right, -1, 1000, true, 6);

 driveTo(-4, 1000, true, 6);
 wait(500, msec);
 claw::close();
 driveTo(1, 1000);
 wait(500, msec);
 cascade::moveTo(12, 1000);

  turnToAngle(210, 1000);
 driveTo(14, 1000, false);
 boomerang(47, 22, -1, 135, 0.4, 4000, true, 8);
 driveTo(-1, 1000, true, 12);
 cascade::moveTo(0, 1000);
 wait(500, msec);
 claw::open();
 wait(500, msec);

}
/*
 * oneEach
 * One goal on each cup. Starts at (60, 4) facing 270, backed against the wall.
 * Same opening as topCup (see startFromBackWall), then crosses for the second.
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
 * skills1
 * Programming skills run. Starts at (60, 4) facing 90, seeded off the front
 * sensor -- the same opening as awpAuto -- then match-loads and cycles.
 */
void skills1() {
  // (An earlier route for this slot is in docs/auton-archive.md.)
    setPos(60, 4, 90);

    resetPositionFront();
    correct_angle = 90;

    // MCL rides along for the whole skills run: seed the cloud off the best
    // pose we have (the wall snap above), then let it fuse the wall sensors
    // continuously. The wall resets further down still run; MCL follows them.
    mcl::initialize(x_pos, y_pos, mcl_seed_spread_in);
    mcl::setEnabled(true);

    intake_motor.spin(fwd, 12, volt);
    wait(500, msec);
    telemetry::motionMark("seeded off the back wall");
    telemetry::motionMark("wall slams");
    driveTo(-2, 500, false);
    driveTo(15, 400, true, 12);
    driveTo(-2, 700, false);
    driveTo(15, 400, true, 12);
   // cascade::moveTo(3, 1000);
  //intake_motor.spin(fwd, 12, volt);

    telemetry::motionMark("to the first goal");
    // Target the goal itself, deliberately. The robot cannot reach (46, 21) --
    // its rear meets the goal about 12 inches out and it stops there -- and that
    // is the point: driving into the goal is how the claw ends up on it. A target
    // at the contact point instead leaves the robot parked a foot short, which
    // arrives beautifully and scores nothing.
    moveToPoint(50, 20, -1, 1500, false, 12);
  claw::down();
  cascade::moveTo(0, 1000);
  driveTo(1, 1000);
  wait(500, msec);
      //swing(180, right, -1, 1000);
      //driveTo(1, 1000);
      wait(300, msec);
    claw::open();
    wait(750, msec);
    intake_motor.stop();
  driveTo(10, 1000, false);
    cascade::moveTo(0, 1000);

  swing(110, left, -1, 2000, false);
  driveTo(-6, 2000, false);
  swing(180, right, -1, 2000, false);
  driveTo(-15, 1000, false);
  boomerang(60, 58, -1, 270, 0.15, 3000, true, 6);


  // matchloading
  driveTo(-12, 1000);
  claw::close();
  driveTo(7, 1000);
  turnToAngle(270, 1000, true, 8);
  driveTo(-15, 1500, true, 12);
  wait(500, msec);
  driveTo(10, 1000);
  cascade::moveTo(12, 1000);
//  boomerang(50, 22, -1, 0, 0.4, 1500, true, 8);
turnToAngle(0, 1000);
moveToPoint(50, 22, -1, 2000, true, 7);
  cascade::moveTo(0, 1000);
  wait(500, msec);
  claw::open();


moveToPoint(50, 60, 1, 1000);
cascade::moveTo(5, 1000);
cascade::moveTo(0, 1000);
turnToAngle(270, 1000);
  driveTo(-10, 1000);
  claw::close();

  driveTo(7, 1000);
    turnToAngle(270, 1000, true, 8);

  driveTo(-15, 1500, true, 12);
    cascade::moveTo(0, 1000);
  driveTo(15, 1000);
  resetPositionRight();
      telemetry::printPos();


  cascade::moveTo(25, 2000);
  wait(1, sec);

turnToAngle(0, 1000);
resetPositionFront();
moveToPoint(50, 22, -1, 2000, true, 7);

  cascade::moveTo(8, 1000);
    wait(3000, msec);

  claw::open();



  moveToPoint(50, 60, 1, 1000);
      cascade::moveTo(0, 2000);
      cascade::moveTo(5, 1000);
cascade::moveTo(0, 1000);

turnToAngle(270, 1000, true, 7);
  driveTo(-12, 1000);
  claw::close();
  driveTo(7, 1000);
    turnToAngle(270, 1000, true, 8);

  driveTo(-15, 1500, true, 12);
      telemetry::printPos();

      telemetry::printPos();
  driveTo(10, 1000);
  cascade::moveTo(20, 1500);
    wait(1, sec);
turnToAngle(0, 1000);
moveToPoint(50, 22, -1, 2000, true, 7);  

cascade::moveTo(15, 1000);
    wait(2000, msec);

  claw::open();


  //
  driveTo(5, 1000);
  turnToAngle(0, 1000);
  driveTo(10, 1000);
  turnToPoint(0, 0, 1, 1000);
  driveTo(75, 1500);
  cascade::moveTo(0,2000);

  mcl::setEnabled(false);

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
    cascade::moveTo(28, 6000);  // near-full travel: also checks cascade_in_per_rev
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
