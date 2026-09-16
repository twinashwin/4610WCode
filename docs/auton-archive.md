# Auton archive

Routes and route fragments that were commented out inside `custom/src/autons.cpp`.
They are kept because the coordinates in them are real -- somebody drove the robot
to those points and wrote them down -- and re-deriving a route is much more work
than reading one.

**None of this is live code.** Nothing here has been run against the current
robot, the current tuning, or the current `swing()` (which was rewritten; see the
note at the bottom). Treat every line as a starting point to re-test, not as a
route to paste back in.

The motion calls are the ones declared in `include/motor-control.h`:

    driveTo(inches, ms)               straight line
    turnToAngle(deg, ms)              turn in place
    moveToPoint(x, y, dir, ms)        drive to a coordinate; dir 1 = fwd, -1 = back
    boomerang(x, y, dir, angle, ...)  arrive at a coordinate on a heading
    swing(deg, side, dir, ms)         turn around one side of the drive
    curveCircle(deg, radius, dir, ms) arc on a fixed radius to a heading

Field coordinates are inches from the centre of the field, +Y toward the far
side, +X to the right. Headings are degrees, 0 = facing +Y, increasing clockwise.

---

## awpAuto -- second goal and later attempts

Sat at the end of `awpAuto()`. The live routine now ends after the first goal and
the corner work; everything below was the continuation.

```cpp
 turnToAngle(210, 1000);
 intake_motor.spin(fwd, 12, volt);
 moveToPoint(31, -20, 1, 1000);
 intake::loadUntilPiece();
 // moveToPoint(43, -12, -1, 1000, false, 12);
 // moveToPoint(64, -16, -1, 1250);
 boomerang(64, -22, -1, 310, 0.6, 2000, false);
 swing(270, left, -1, 1000);
 driveTo(-1, 1000);
 claw::close();
 wait(500, msec);
 claw::up();
 intake_motor.spin(fwd, 12, volt);
 cascade::moveTo(12, 1000);
 swing(340, left, 1, 1000, false, 12);
 driveTo(10, 1000, false, 12);
 claw::down();
 boomerang(48, -20, -1, 0, 0.4, 1000);
 cascade::moveTo(0, 1000);

 claw::open();
 intake_motor.spin(fwd, 12, volt);

 // driveTo(57, 3500, true, 12);
 // swing(270, right, -1, 1000);
 // driveTo(-6, 1000, true, 12);
 //   claw::close();
 //  wait(500, msec);
 //  claw::up();
 //  cascade::moveTo(12, 1000);
 //  moveToPoint(52, -26, -1, 1000, true, 12);
 //  cascade::dropToPin();


   telemetry::motionMark("end of run");
  swing(210, right, -1, 1000);


 //  cascade::dropToPin();
   //driveTo(-10, 750);
   claw::down();
   claw::open();

   swing(270, right, -1, 750);
   turnToAngle(320, 1000);
   swing(230, right, 1, 1000);
   driveTo(-4, 750);
   swing(270, right, -1, 500);
   driveTo(-3, 500);
   claw::close();
   wing.set(false);

   // second goal
  // cascade::moveTo(9, 1000);
   turnToAngle(200, 1000);
   moveToPoint(50, 5, 1, 1000);
   moveToPoint(48, 17, -1, 1000);
 //  cascade::dropToPin();
   claw::open();
```

---

## skills1 -- the earlier programming-skills route

Sat at the top of `skills1()`, above the route that was live then. (`skills1()`
itself has since been deleted; the current programming-skills routine is
`skills()`.) A different opening entirely: it starts at `(-4, -60)` on the other
side of the field.

```cpp
     setPos(-4, -60, 0);
     telemetry::printPos();
     cascade::moveTo(6.5, 1000);
     driveTo(3.5, 500, true, 12);
     wing.set(true);
     wait(1000, msec);
     swing(305, left, -1, 250, true, 12);
     swing(0, left, 1, 500, true, 12);
     swing(315, left, -1, 250, true, 12);
     resetPositionBack();
     telemetry::printPos();
     boomerang(0, -48, 1, 45, .4, 2000, false);
     moveToPoint(-21, -48, -1, 2000, true, 12);
     // driveTo(-20, 1000, true, 10);
     cascade::moveTo(3, 1000);
     while (cascade::isPidActive()) wait(10, msec);
     claw::open();
     // 22, 38
     //
     boomerang(0, -48, 1, 65, .4, 2500, true);
     telemetry::printPos();
     cascade::moveTo(0, 1000);
     driveTo(-30, 1000, true, 8);
     swing(0, left, 1, 500, true, 12);
     claw::close();
     // swing(315, right, 1, 500, true, 12);
     turnToAngle(315, 500);
     boomerang(-44, -44, 1, 90, .3, 3000);
     driveTo(-24, 1000);
     stopChassis(coast);
```

---

## A warning about `swing()` in these routes

`swing()` was rewritten to fix a real defect: its chained (`exit = false`) branch
and its settling branch drove the same case with **opposite signs**, and the
(left, reverse) case drove the same side as (left, forward). Any `swing()` call
below was tuned against that behaviour, so it will not reproduce today. Re-test
every one of them individually before trusting a sequence that contains one.
