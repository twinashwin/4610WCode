/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  telemetry.cpp                                                             */
/*                                                                            */
/*  Debug output: the live brain screen, pose printing, and the cascade PID    */
/*  move watcher. See telemetry.h -- none of this changes robot behavior.      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "telemetry.h"
#include "subsystems/cascade.h"
#include "subsystems/colorsort.h"
#include <cmath>
#include <iostream>

namespace telemetry {

// ============================================================================
// The live debug screen
// ============================================================================

/*
 * debugScreenTask
 * THREAD. Redraws the pose, the cascade state, and the color sorter's view
 * about 20 times a second. Runs for the whole session when `debug` is true, so
 * it is also live during autonomous -- handy for watching an auton drift.
 */
static void debugScreenTask() {
  Brain.Screen.setFont(mono20);
  while (true) {
    Brain.Screen.clearScreen(black);
    Brain.Screen.setPenColor(white);

    // Odometry pose. Heading is the inertial's free-running rotation, which is
    // what every motion function actually steers by.
    Brain.Screen.printAt(20, 30, "X:     %.2f", x_pos);
    Brain.Screen.printAt(20, 60, "Y:     %.2f", y_pos);
    Brain.Screen.printAt(20, 90, "Theta: %.2f", getInertialHeading());

    // Cascade. "valid" going false up high means the lidar lost its target and
    // height() is holding a stale value.
    Brain.Screen.printAt(250, 30, "Lift:  %.2f", cascade::height());
    Brain.Screen.printAt(250, 60, "Tgt:   %.2f", cascade::targetHeight());
    Brain.Screen.printAt(250, 90, "Out:   %.1fV", cascade::lastOutput());
    // The explicit `false` on the lines below is printAt's bOpaque argument.
    // It has to be spelled out whenever the first format argument is itself a
    // string, or the call is ambiguous between printAt's two overloads.
    Brain.Screen.printAt(250, 120, false, "Valid: %s",
                         cascade::sensorValid() ? "yes" : "NO");
    // "BOTTOM" means down commands are being refused so the string cannot
    // re-spool and haul the lift back up. Driving up clears it.
    Brain.Screen.printAt(250, 150, false, "Btm:   %s",
                         cascade::atBottom() ? "BOTTOM" : "-");

    // Color sort: what it is keeping, and what it sees right now.
    Brain.Screen.printAt(20, 150, false, "Keep:  %s",
                         colorsort::name(colorsort::expected()));
    Brain.Screen.printAt(20, 180, false, "Sees:  %-6s hue %.0f",
                         colorsort::name(colorsort::detectedColor()),
                         colorsort::hue());
    Brain.Screen.printAt(20, 210, "Intake: %.0f%%", colorsort::intakePower());

    wait(50, msec);
  }
}

void startDebugScreen() {
  if (!debug) return;
  // `static thread` initializes exactly once, so repeat calls are no-ops.
  static thread screen = thread(debugScreenTask);
}

// ============================================================================
// Pose printing
// ============================================================================

void printPos() {
  std::cout << "(" << x_pos << ", " << y_pos << ", " << getInertialHeading()
            << ")\n";
}

/*
 * printPosController
 * Prints the pose to the controller screen after a tuning move has settled, so
 * you can read how far the robot actually went without a laptop.
 *
 * The console line underneath compares the two ways of turning drive encoders
 * into inches, which is how you tell an odometry problem from a drivetrain
 * problem:
 *   grp = the MOTOR GROUP average, which is what driveTo() uses to decide it
 *         arrived. Because the middle motors are geared up ~2.25x, their output
 *         shafts spin far slower per inch and drag the group average LOW.
 *   one = a single full-geared motor, which should agree with odometry and
 *         with a tape measure.
 * Expect grp to read short of odomY. If they agree, the gearing assumption
 * above no longer holds.
 */
void printPosController() {
  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("X:%.1f Y:%.1f", x_pos, y_pos);
  controller_1.Screen.setCursor(2, 1);
  controller_1.Screen.print("H:%.1f", getInertialHeading());
  controller_1.Screen.setCursor(3, 1);
  controller_1.Screen.print("M:%d V:%.0f", (int)left_chassis1.position(degrees),
                            vertical_tracker.position(degrees));

  double grp = (fabs((getLeftRotationDegree() / 360.0) * wheel_distance_in) +
                fabs((getRightRotationDegree() / 360.0) * wheel_distance_in)) / 2.0;
  double one = (fabs((left_chassis1.position(degrees) / 360.0) * wheel_distance_in) +
                fabs((right_chassis1.position(degrees) / 360.0) * wheel_distance_in)) / 2.0;
  std::cout << "grp(driveTo)=" << grp << "  one(full motor)=" << one
            << "  odomY=" << y_pos << "\n";
}

// ============================================================================
// Cascade PID move watcher
// ============================================================================

void watchCascadeMove(const char* label) {
  double start = Brain.timer(msec);

  // The 10 s ceiling is a safety net: if a move somehow never clears
  // isPidActive(), this still returns instead of hanging the tuning routine.
  while (cascade::isPidActive() && Brain.timer(msec) - start < 10000) {
    double height = cascade::height();
    double error = cascade::targetHeight() - height;

    Brain.Screen.setCursor(1, 1);
    Brain.Screen.clearLine(1);
    Brain.Screen.print("tgt %.2f  ht %.2f", cascade::targetHeight(), height);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.clearLine(2);
    Brain.Screen.print("err %.2f  out %.1fV", error, cascade::lastOutput());

    printf("%s t=%.0f tgt=%.2f ht=%.2f err=%.2f out=%.2f\n", label,
           Brain.timer(msec) - start, cascade::targetHeight(), height, error,
           cascade::lastOutput());
    wait(50, msec);
  }

  wait(1, sec);  // settle on the brake-hold before reading the final error
  printf("%s FINAL tgt=%.2f ht=%.2f err=%.2f\n", label, cascade::targetHeight(),
         cascade::height(), cascade::targetHeight() - cascade::height());
}

}  // namespace telemetry
