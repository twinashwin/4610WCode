/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  archive/custom/src/autons-2026-11-16.cpp -- NOT COMPILED                  */
/*                                                                            */
/*  The match routines that were in custom/src/autons.cpp until 2026-11-16,   */
/*  cut out verbatim (lines 170-808 of that file) when the selector was reset */
/*  to ten new, empty routine slots. Below them: their declarations from      */
/*  autons.h, their rows in the routine table, and their minimap previews     */
/*  from selector.cpp.                                                        */
/*                                                                            */
/*  WRITTEN FOR A DIFFERENT ROBOT. Since these were written, the same day:    */
/*    - the drive's forward was turned round (config/devices.cpp): every      */
/*      driveTo / moveToPoint / swing direction below now drives the other    */
/*      end first, and every heading means the other end faces it;            */
/*    - the claw became a ratchet claw: claw::forward() / claw::reverse()     */
/*      below no longer exist -- the live API is claw::open() / close() /     */
/*      stop() (subsystems/claw.h);                                           */
/*    - the odom pods' direction flags and offsets were flipped.              */
/*  Treat them as a record of the paths, not as code to paste back.           */
/*                                                                            */
/*----------------------------------------------------------------------------*/

namespace autons {

// ============================================================================
// Match routines
// ============================================================================

/*
 * skills
 */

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
  setPos(-60, -24, 90);
  resetPositionBack();
  telemetry::printPos();
  thread([] { wait(350, msec); cascade::moveTo(25, 1000); });
  driveTo(5, 750, true, 12);
  claw::forward();
  wait(500, msec);
  cascade::moveTo(0, 1000, 12);
  wait(500, msec);
  claw::forward();
  driveTo(-14, 500);
  wait(250, msec);
  cascade::moveTo(20, 1000);
  turnToAngle(270, right, 500);
  wait(250, msec);
  moveToPoint(-48, -24, -1, 750);
  cascade::moveTo(0, 500);
  wait(300, msec);
  claw::reverse();
  turnToAngle(270, 500);
  cascade::moveTo(24, 1000);
  driveTo(8, 500);
  cascade::moveTo(0, 1000);
  turnToPoint(-48, -48, -1, 1500);
  claw::forward();
  claw::grabOnSight(false, 2.5);
  moveToPoint(-48, -48, -1, 1000, true, 6);
  // claw::forward();
  claw::forward();
  cascade::moveTo(14, 1000);
  wait(250, msec);
  turnToPoint(-48,-30,-1, 750);
  moveToPoint(-48, -30, -1, 1000);
  wait(1000,msec);
  claw::reverse();
  driveTo(12, 500, false, 12);
  cascade::moveTo(0, 1000);
  claw::reverse();
  driveTo(5, 1000);
  turnToAngle(180, 1000);
  claw::forward();
  cascade::moveTo(0, 1000);
  moveToPoint(-52, -58, 1, 2000);
  turnToAngle(90, 1000);
  driveTo(-12, 1000);
  wait(500, msec);
  driveTo(6,1000);
  swing(180, right, -1, 1000);
  turnToPoint(-48,-30,-1, 750);
  moveToPoint(-48, -30, -1, 1000);
  wait(10000,msec);
  cascade::moveTo(34, 1000);
  wait(500, msec);
  moveToPoint(-48, -33, 1, 2000);
  turnToPoint(-48,-30,-1, 750);
  moveToPoint(-48, -30, -1, 1000);
  /*
  // Preload
 setPos(-60, -24, 90);
  resetPositionBack();
  telemetry::printPos();
  claw::forward();
  driveTo(8, 1000, false, 6);
  wait(250, msec);
  cascade::moveTo(24, 1000);
  wait(500, msec);
  cascade::moveTo(0, 1000, 12);
  wait(500, msec);
  claw::forward();
  driveTo(-12, 500);
  wait(250, msec);
  cascade::moveTo(20, 1000);
  turnToAngle(270, right, 1000, true, 6);
  wait(500, msec);
  moveToPoint(-48, -24, -1, 1000, true, 6);
  cascade::moveTo(0, 500);
  wait(250, msec);
  claw::reverse();
  turnToAngle(270, 500);
  driveTo(8, 1000);
  turnToPoint(-48, -48, -1, 1000, 6);
  claw::forward();
  claw::grabOnSight(false, 5);
  moveToPoint(-48, -48, -1, 1500, true, 5);
  // claw::forward();
  wait(250, msec);
  cascade::moveTo(28, 1000, 12);
  turnToPoint(-48, -24, -1, 1000);
  moveToPoint(-48, -24, -1, 1000, true, 8);
  wait(750, msec);
  cascade::moveTo(0, 1000);
  wait(500, msec);
  claw::reverse();
  driveTo(12, 500, false, 12);
  cascade::moveTo(0, 1000);
  claw::reverse();
  driveTo(5, 1000);
  turnToAngle(180, 1000);
  claw::forward();
  cascade::moveTo(0, 1000);
  moveToPoint(-52, -58, 1, 2000);
  turnToAngle(90, 1000);
  driveTo(-12, 1000);
  wait(500, msec);
  driveTo(10, 1000);
  cascade::moveTo(34, 1000);
  wait(500, msec);
  turnToPoint(-48, -24, -1, 1000);
  moveToPoint(-48, -24, -1, 2000, true, 6);
  wait(500, msec);
  cascade::moveTo(0, 1000);
  claw::reverse(); */

  // wait(5000000, sec);

  // // Pin cup #1 - Line Cup #1
 // moveToPoint(-70, -58, -1, 2000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(12, 1000);
  // turnToPoint(-48, -24, -1, 1000);
  // moveToPoint(-48, -24, -1, 1500, true);
  // telemetry::printPos();
  // std::cout << "Goal pos ^" << std::endl;
  // cascade::moveTo(0, 1000);
  // claw::reverse();
  // // Pin cup #2 - Line Cup #2
  // turnToPoint(-48, -24, -1, 1000);
  // moveToPoint(-48, -24, -1, 1000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();
  // driveTo(15, 1000, true);
  // claw::forward();
  // turnToPoint(-48, -48, -1, 1000);
  // moveToPoint(-48, -48, -1, 1000, true);
  // claw::forward();
  // cascade::moveTo(9, 1000);
  // turnToPoint(-48, -24, -1, 1000);
  // moveToPoint(-48, -24, -1, 1000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();
  // boomerang(-52, -59, -1, 90, 0.2, 3000, true);

  // turnToAngle(90, 1000);
  // claw::forward();
  // telemetry::printPos();

  // // Pin cup #3 - Match load #1
  // driveTo(5, 1000);
  // turnToAngle(180, 1000);
  // claw::forward();
  // cascade::moveTo(0, 1000);
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(90, 1000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(18, 1000);
  // wait(500, msec);
  // turnToPoint(-48, -24, -1, 1000);
  // moveToPoint(-48, -24, -1, 2000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();

  // // Pin cup #4 - Match load #2
  // driveTo(5, 1000);
  // turnToAngle(180, 1000);
  // claw::forward();
  // cascade::moveTo(0, 1000);
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(90, 1000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(24, 1000);
  // wait(500, msec);
  // turnToPoint(-48, -24, -1, 1000);
  // moveToPoint(-48, -24, -1, 2000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();

  // // Pin cup #5 - Match load #3
  // driveTo(5, 1000);
  // turnToAngle(180, 1000);
  // claw::forward();
  // cascade::moveTo(0, 1000);
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(90, 1000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(30, 1000);
  // wait(500, msec);
  // turnToPoint(-48, -24, -1, 1000);
  // moveToPoint(-48, -24, -1, 2000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();

  // // Cup pin #1 - Match load #4
  // driveTo(5, 1000);
  // turnToAngle(180, 1000);
  // claw::forward();
  // cascade::moveTo(0, 1000);
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(90, 1000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(6, 1500);
  // wait(500, msec);
  // turnToPoint(-24, -48, -1, 1000);
  // moveToPoint(-24, -48, -1, 2000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();

  // // Pin cup #2 - Match load #5
  // driveTo(5, 1000);
  // turnToAngle(270, 1000);
  // claw::forward();
  // cascade::moveTo(0, 1000);
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(90, 1000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(6, 1500);
  // wait(500, msec);
  // turnToPoint(-24, -48, -1, 1000);
  // moveToPoint(-24, -48, -1, 2000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();

  // // Pin cup #3 - Match load #6
  // driveTo(5, 1000);
  // turnToAngle(270, 1000);
  // claw::forward();
  // cascade::moveTo(0, 1000);
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(90, 1000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(6, 1500);
  // wait(500, msec);
  // turnToPoint(-24, -48, -1, 1000);
  // moveToPoint(-24, -48, -1, 2000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();

  // // Pin cup #4 - Match load #7
  // driveTo(5, 1000);
  // turnToAngle(270, 1000);
  // claw::forward();
  // cascade::moveTo(0, 1000);
  // moveToPoint(-52, -60, 1, 2000);
  // turnToAngle(90, 1000);
  // driveTo(-12, 1000);
  // resetPositionBack();
  // resetPositionRight();
  // wait(500, msec);
  // driveTo(7, 1000);
  // cascade::moveTo(6, 1500);
  // wait(500, msec);
  // turnToPoint(-24, -48, -1, 1000);
  // moveToPoint(-24, -48, -1, 2000, true);
  // cascade::moveTo(0, 1000);
  // claw::reverse();

  // // Toggle and park
  // driveTo(15, 1000, false, 12);
  // swing(240, left, -1, 1000, false, 12);
  // driveTo(-30, 1000, false, 12);
  // turnToAngle(270, 1000, false, 12);
  // moveToPoint(0, -80, 1, 2000, true, 12);
  // driveTo(-5, 1000, false, 12);
  // driveTo(15, 1000, true, 12);
  // driveTo(-50, 1000, false, 12);

  
  
  
}

/*
 * awpAuto
 */void awpAuto() {
  setPos(-60, -24, 90);
  resetPositionBack();
  telemetry::printPos();
  thread([] { wait(350, msec); cascade::moveTo(25, 1000); });
  driveTo(5, 750, true, 12);
  claw::forward();
  wait(500, msec);
  cascade::moveTo(0, 1000, 12);
  wait(500, msec);
  claw::forward();
  driveTo(-14, 500);
  wait(250, msec);
  cascade::moveTo(20, 1000);
  turnToAngle(270, right, 500);
  wait(250, msec);
  moveToPoint(-48, -24, -1, 750);
  cascade::moveTo(0, 500);
  wait(300, msec);
  claw::reverse();
  turnToAngle(270, 500);
  cascade::moveTo(24, 1000);
  driveTo(8, 500);
  cascade::moveTo(0, 1000);
  turnToPoint(-48, -48, -1, 750);
  claw::forward();
  claw::grabOnSight(false, 3);
  moveToPoint(-48, -48, -1, 1000, true, 6);
  // claw::forward();
  claw::forward();
  wait(250, msec);
  cascade::moveTo(20, 1000, 12);
  turnToPoint(-24, -48, -1, 500);
  moveToPoint(-24, -48, -1, 750, true, 8);
  cascade::moveTo(0, 750);
  resetPositionLeft();
  wait(600, msec);
  claw::reverse();
  cascade::moveTo(24, 1000);
  driveTo(8, 500, false, 12);
  cascade::moveTo(0, 1000);
  turnToPoint(-24, -24, -1, 750);
  claw::forward();
  claw::grabOnSight(false, 5);
  moveToPoint(-24, -24, -1, 1000, true, 6);
  claw::forward();
  thread([] { wait(200, msec); cascade::moveTo(21, 1000); });
  moveToPoint(-50, 24, -1, 1400, true, 10);
  cascade::moveTo(0, 500);  
  driveTo(-5, 500);
  wait(250, msec);
  claw::reverse();
  swing(270, left, 1, 750, false, 12);
  driveTo(40, 750, false, 12);
  driveTo(-4, 500, false, 12);
  driveTo(15, 400, false, 12);
  driveTo(-3, 500, false, 12);

  // claw::stop();
  // moveToPoint(-65, 15, 1, 1000, false, 12);
  // swing(270, right, 1, 750, false, 12);
  // driveTo(30, 1000, false, 12);
  // turnToPoint(-48, 24, -1, 750);
  // moveToPoint(-48, 24, -1, 1000, true, 12);
  // cascade::moveTo(0, 1000);
  // wait(250, msec);
  // claw::reverse();






  // wait(50000000, sec);
  // setPos(-66, -4, 270);
  // telemetry::printPos();
  // cascade::moveFor(300);
  // driveTo(-2, 500, false);
  // driveTo(15, 400, true, 12);
  // driveTo(-4, 700, false);
  // driveTo(15, 400, true, 12);
  // turnToPoint(-46, -24, -1, 1000);
  // moveToPoint(-46, -24, -1, 750);
  // wait(300, msec);
  // cascade::moveFor(-500);
  // wait(250, msec);
  // claw::reverse();
  // wait(250, msec);
  // telemetry::printPos();
  // std::cout << "Goal pos ^" << std::endl;
  // driveTo(12, 1000, true);
  // cascade::moveFor(-1000);
  // claw::reverse();

  // turnToPoint(-69, -24, -1, 1000);
  // moveToPoint(-69, -24, -1, 1000, false, 6);
  // swing(90, right, -1, 1000, true, 6);
  // claw::forward();
  // cascade::moveFor(700);
  // turnToAngle(270, 1000, false, 6);
  // moveToPoint(-48, -22, -1, 1000, true, 6);
  // driveTo(-1, 500, false, 12);
  // cascade::moveFor(-500);
  // claw::reverse();
  // wait(400, msec);

  // driveTo(8, 1000, false, 12);
  // swing(315, left, 1, 1000, false, 12);
  // cascade::moveFor(150);
  // driveTo(-5, 1000, true, 12);
  // turnToPoint(-51, -40, -1, 1000, 12);
  // moveToPoint(-51, -40, -1, 1000, true, 5);
  // claw::forward();
  // wait(250, msec);

  // cascade::moveFor(1000);
  // turnToAngle(315, 1000, false, 12);
  // driveTo(5, 1000, false, 12);
  // swing(15, left, 1, 1000, false, 12);
  // driveTo(20, 1000, false, 12);
  // moveToPoint(-49, 18, -1, 2000, true, 8);
  // cascade::moveFor(-1000);
  // claw::reverse();
  // telemetry::printPos();
}

/*
 * twoWallCups
 */
void twoWallCups() {
  setPos(-60, -24, 90);
  resetPositionBack();
  telemetry::printPos();
  driveTo(6, 750, false, 6);
  wait(250, msec);
  claw::forward();
  cascade::moveTo(25, 1000);
  wait(500, msec);
  cascade::moveTo(0, 1000, 12);
  wait(500, msec);
  claw::forward();
  driveTo(-14, 500);
  wait(250, msec);
  cascade::moveTo(20, 1000);
  turnToAngle(90, 500);
  wait(250, msec);
  moveToPoint(-48, -24, -1, 750);
  cascade::moveTo(0, 500);
  wait(300, msec);
  claw::reverse();
  cascade::moveTo(24, 1000);
  driveTo(8, 500);
  cascade::moveTo(0, 1000);

  turnToPoint(-56, 17, 1, 1000);
  claw::forward();
  moveToPoint(-51, 11, 1, 1000, true, 12);
  wait(500, msec);
  turnToPoint(-69, 24, -1, 600);
  moveToPoint(-69, 24, -1, 1000, false, 6);
  swing(0, right, -1, 500, true, 6);
  cascade::moveTo(18, 1000);
  turnToAngle(270, 750);
  moveToPoint(-48, 24, -1, 1000, true, 6);
  cascade::moveTo(0, 1000);
  wait(500, msec);
  claw::reverse();
  boomerang(-68, 6, 1, 270, 0.2, 1000, false, 12);
  driveTo(-5, 500, false, 12);
  driveTo(15, 500, false, 12);
  turnToPoint(-61, 46, 1, 1000);
  moveToPoint(-61, 46, 1, 1000);
}

/*
 * otherQuadrant
 */
void otherQuadrant() {
 setPos(-24, -60, 0);
 resetPositionBack();
  telemetry::printPos();
  driveTo(6, 1000, true, 12);
  wait(500, msec);
  claw::forward();
  //cascade::moveTo(25, 1000);
  wait(500, msec);
  //cascade::moveTo(0, 1000, 12);
  wait(500, msec);
  claw::forward();
  driveTo(-14, 1000);
  wait(250, msec);
  cascade::moveTo(20, 1000);
  turnToAngle(180, right, 500);
  wait(250, msec);
  moveToPoint(-48, -24, -1, 750);
  cascade::moveTo(0, 500);
  wait(300, msec);
  claw::reverse();
  cascade::moveTo(24, 1000);
  driveTo(8, 500);
  cascade::moveTo(0, 1000);


  turnToPoint(10, -53, -1, 1000);
  claw::forward();
  moveToPoint(10, -53, -1, 1000, true, 12);
  wait(500, msec);
  turnToPoint(26, -69, -1, 600);
  moveToPoint(26, -69, -1, 1000, false, 6);
  swing(0, right, -1, 500, true, 6);
  claw::forward();
  cascade::moveTo(24, 1000);
  turnToPoint(25, -48, -1, 500);
  moveToPoint(25, -48, -1, 1000, true, 6);
  cascade::moveTo(0, 1000);
  wait(500, msec);
  claw::reverse();
  turnToPoint(11, -56, 1, 500);
  driveTo(8, 500, false, 12);
  swing(180, right, 1, 500, false, 12);
  driveTo(20, 750, false, 12);
  driveTo(-6, 500, false, 12);
  driveTo(20, 750, false, 12);
  driveTo(-6, 500, false, 12);

}

/*
 * oneEach
 */
void oneEach() {
  setPos(60, 4, 270);
  correct_angle = 270;
  cascade::moveTo(2, 5000);
  driveTo(4, 500, false);
  driveTo(-15, 400, true, 12);
  driveTo(4, 500, false);
  driveTo(-15, 400, true, 12);
  cascade::moveTo(0, 5000);
  moveToPoint(46, 21, -1, 1500, false, 8);
  driveTo(-1, 1500, true, 4);
  claw::reverse();
  wait(500, msec);

  driveTo(12, 1000, false, 12);
  turnToAngle(110, 1000);
  moveToPoint(31, 15, -1, 2000, true, 4);
  swing(135, left, -1, 1000);
  driveTo(-2, 1000, true, 4);
  claw::forward();
  wait(500, msec);
  cascade::moveTo(15, 1000);
  boomerang(47, -20, -1, -45, 0.4, 2000);
  cascade::moveTo(0, 1000);
}

/*
 * doubleWall
 */
void doubleWall() {
  setPos(-66, -4, 270);
  telemetry::printPos();
  cascade::moveFor(300);
  driveTo(-2, 500, false);
  driveTo(15, 400, true, 12);
  driveTo(-4, 700, false);
  driveTo(15, 400, true, 12);
  turnToPoint(-46, -24, -1, 1000);
  moveToPoint(-46, -24, -1, 750);
  wait(300, msec);
  cascade::moveFor(-500);
  wait(250, msec);
  claw::reverse();
  wait(250, msec);
  telemetry::printPos();
  std::cout << "Goal pos ^" << std::endl;
  driveTo(12, 1000, true);
  cascade::moveFor(-1000);
  claw::reverse();

  turnToPoint(-67, -24, -1, 1000);
  cascade::moveFor(100);
  moveToPoint(-67, -24, -1, 1000, false, 6);
  swing(90, right, -1, 1000, true, 6);
  claw::forward();
  cascade::moveFor(700);
  turnToAngle(270, 1000, false, 6);
  moveToPoint(-48, -22, -1, 1000, true, 6);
  driveTo(-1, 500, false, 12);
  cascade::moveFor(-500);
  claw::reverse();
  wait(100, msec);

  driveTo(5, 1000, false, 12);
  swing(180, left, 1, 1000, false, 12);
  moveToPoint(-55, 7, -1, 2000, true, 12);
  wait(100, msec);
  turnToPoint(-69, 24, -1, 1000);
  moveToPoint(-69, 24, -1, 1000, false, 6);
  swing(90, left, -1, 1000, true, 6);
  claw::forward();
  cascade::moveFor(1000);
}

}  // namespace autons

/* ---- From autons.h ---------------------------------------------------------

// Programming skills run. Starts at (-66, -4) facing 270.
void skills();

// Autonomous win point. Starts at (12, -60) facing 180.
void awpAuto();

// Two wall cups auton. A copy of awpAuto; starts at (-66, -4) facing 270.
void twoWallCups();

// Auton for the other quadrant of the field. Starts at (-4, -66) facing 180.
void otherQuadrant();

// One goal on each cup. Starts at (60, 4) facing 270, backed against the wall.
void oneEach();

// Double wall auton. Starts at (-66, -4) facing 270.
void doubleWall();

---- From the routine table in autons.cpp, and config/types.h ---------------

    {Routine::Skills,       "Skills",       skills,       Follower::Default},
    {Routine::AWP,          "AWP",          awpAuto,      Follower::Default},
    {Routine::TwoWallCups,  "Two Wall Cups", twoWallCups, Follower::Default},
    {Routine::OtherQuadrant, "Other Quadrant", otherQuadrant, Follower::Default},
    {Routine::OneEach,      "One Each",     oneEach,      Follower::Default},
    {Routine::DoubleWall,   "Double Wall",  doubleWall,   Follower::Default},

  enum class Routine { Skills, AWP, TwoWallCups, OtherQuadrant, OneEach,
                       DoubleWall, ... };

---- Minimap previews, from selector.cpp --------------------------------------

static const RoutePt kSkills[] = {
  {-66, -4}, {-64, -4}, {-66, -4}, {-62, -4}, {-66, -4}, {-46, -24},
  {-54, -16}, {-37, -20}, {-33, -22}, {-32, -25}, {-32, -40}, {-46, -56},
  {-52, -59}, {-60, -59}, {-53, -59}, {-48, -26}, {-52, -60}, {-60, -60},
  {-53, -60}, {-48, -26}, {-52, -60}, {-60, -60}, {-53, -60}, {-48, -26},
  {-52, -60}, {-60, -60}, {-53, -60}, {-48, -26}, {-52, -60}, {-60, -60},
  {-53, -60}, {-48, -26}, {-52, -60}, {-60, -61}, {-53, -60}, {-24, -24},
  {0, 0}};
static const RoutePt kAwp[] = {
  {-66, -4}, {-64, -4}, {-66, -4}, {-62, -4}, {-66, -4}, {-45, -24},
  {-54, -16}, {-61, -20}, {-47, -22}, {-55, -21}, {-58, -19}, {-55, -23},
  {-51, -40}, {-56, -34}, {-51, -12}, {-49, 18}};
static const RoutePt kTwoWallCups[] = {
  {-66, -4}, {-64, -4}, {-66, -4}, {-62, -4}, {-66, -4}, {-45, -24},
  {-54, -16}, {-61, -20}, {-47, -22}, {-55, -21}, {-58, 10}, {-64, 18},
  {-59, 15}, {-47, 23}};
static const RoutePt kOtherQuadrant[] = {
  {-4, -66}, {-4, -64}, {-4, -66}, {-4, -62}, {-4, -66}, {-24, -45},
  {-16, -54}, {-20, -61}, {-19, -58}, {-22, -47}, {-20, -55}, {-25, -49},
  {-40, -51}, {-36, -55}, {-39, -53}, {-42, -53}, {-23, -48}, {18, -49}};
static const RoutePt kOneEach[] = {
  {60, 4}, {56, 4}, {60, 4}, {56, 4}, {60, 4}, {45, 22}, {53, 13}, {31, 15},
  {34, 13}, {33, 15}, {39, -8}, {47, -20}};
static const RoutePt kDoubleWall[] = {
  {-66, -4}, {-64, -4}, {-66, -4}, {-62, -4}, {-66, -4}, {-45, -24},
  {-54, -16}, {-62, -21}, {-47, -22}, {-52, -22}, {-47, -19}, {-46, -16},
  {-55, 7}, {-64, 18}, {-60, 20}};
*/
