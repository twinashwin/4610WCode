// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: no distance sensors mounted (wall-reset calls), no wing piston,
// no intake motor, no claw position piston, and no lidar cascade tuner.
// Lines are numbered as they were in custom/src/autons.cpp before the cut;
// a '// ->' suffix shows what a changed line became.

   24: /*    resetPosition*()                 snap the pose off a field wall          */
   32: #include "motion/mcl.h"
   41: #include "subsystems/intake.h"
   62: static void tuneCascade() { calibratePID(3); }
  137:     {Routine::TuneCascade,  "Tune: Lift",   tuneCascade,  Follower::Default},
  159:     case Routine::TunePidCascade: tuner::tunePidCascade(); return;
  187:     case Routine::TunePidCascade: return "Tune: Lift PID";
  229:   resetPositionBack();
  244:   cascade::moveTo(-2, 5000);    // -> cascade::moveTo(0, 5000);
  254:   claw::down();
  255:   wait(750, msec);
  293:   resetPositionFront();
  294:   resetPositionLeft();
  296:   wing.set(true);
  300:   intake_motor.stop();
  339:   resetPositionRight();
  340:   resetPositionBack();
  343:   resetPositionRight();
  364:   resetPositionRight();
  365:   resetPositionBack();
  392:   resetPositionRight();
  393:   resetPositionBack();
  421:   resetPositionRight();
  422:   resetPositionBack();
  448:   resetPositionRight();
  449:   resetPositionBack();
  508:   resetPositionFront();
  509:   resetPositionLeft();
  511:   wing.set(true);
  518:   wing.set(false);
  536:     //intake_motor.stop();
  539:   cascade::moveFor(700, 9);    // -> cascade::moveFor(700);
  547:   resetPositionFront();
  548:   resetPositionLeft();
  574: //resetPositionBack();
  575: //resetPositionLeft();
  588:   resetPositionFront();
  589:   resetPositionLeft();
  591:   intake_motor.spin(fwd, 12, volt);
  595:   intake_motor.stop();
  615:     //intake_motor.stop();
  627:   resetPositionFront();
  628:   resetPositionLeft();
  647: //resetPositionBack();
  648: //resetPositionLeft();
  660:   resetPositionRight();
  661:   resetPositionFront();
  663:   wing.set(true);
  667:   intake_motor.stop();
  668:   wing.set(false);
  675:   resetPositionRight();
  688:     //intake_motor.stop();
  699:   cascade::moveFor(-750, 8);    // -> cascade::moveFor(-750);
  700:   resetPositionFront();
  701:   resetPositionLeft();
  709: resetPositionRight();
  723: //resetPositionBack();
  724: //resetPositionLeft();
  755:   resetPositionFront();
  756:   resetPositionLeft();
  758: wing.set(true);
  762:   intake_motor.stop();
  783:     //intake_motor.stop();
  786:   cascade::moveFor(700, 9);    // -> cascade::moveFor(700);
  794:   resetPositionFront();
  795:   resetPositionLeft();
  802:   resetPositionFront();
  873:     resetPositionFront();
  874:     resetPositionRight();
  876:   } else if (mode == 3) {
  877:     // Cascade lift PID tune. The moves are non-blocking, so watchCascadeMove
  878:     // polls the subsystem while streaming telemetry.
  879:     cascade::start();
  880:     cascade::moveTo(6);  // large up-move
  881:     telemetry::watchCascadeMove("up 6");
  882:     cascade::moveTo(2);  // down-move: exposes gravity asymmetry
  883:     telemetry::watchCascadeMove("down 2");
  884:     cascade::moveBy(3);  // relative move from wherever it settled
  885:     telemetry::watchCascadeMove("rel +3");
  886:     cascade::moveTo(28, 6000);  // near-full travel: the lidar has to see it
  887:     telemetry::watchCascadeMove("top 28");
  888:     cascade::moveTo(0, 6000);   // full drop back to the bottom
  889:     telemetry::watchCascadeMove("home 0");
