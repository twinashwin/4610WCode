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

    // The cascade's bottom stop. It lives in this column because the lift
    // column is full. "BOTTOM" means down commands are being refused so the
    // string cannot unspool and haul the lift back up; driving up clears it.
    // "RESEAT" means the landing overshot past the limit switch and the lift is
    // creeping back up to find it -- brief and normal at the end of a descent,
    // stuck on means the switch is not closing.
    Brain.Screen.printAt(20, 120, false, "Btm:   %s",
                         cascade::reseating() ? "RESEAT"
                                              : cascade::atBottom() ? "BOTTOM" : "-");

    // Cascade. "Lift" is the fused height: encoders carrying, lidar anchoring.
    // With the lift on the floor it should read ~0 -- if it does not, the robot
    // was powered on with the lift up and pre-auton zeroed it in the wrong place.
    Brain.Screen.printAt(250, 30, "Lift:  %.2f", cascade::height());
    Brain.Screen.printAt(250, 60, "Tgt:   %.2f", cascade::targetHeight());
    Brain.Screen.printAt(250, 90, "Out:   %.1fV", cascade::lastOutput());

    // Which sensor the height is actually resting on, and what each one says.
    // LIDAR = anchored to the sensor; ENC = dead-reckoning, either below the
    // sensor's minimum range, above the band where the cascade bends, or on a
    // dropout. Watch this flip as the lift crosses cascade_lidar_max_in: "Lift"
    // must NOT jump when it does. A jump means cascade_in_per_rev is off.
    // The explicit `false` below is printAt's bOpaque argument. It has to be
    // spelled out whenever the first format argument is itself a string, or the
    // call is ambiguous between printAt's two overloads.
    Brain.Screen.printAt(250, 120, false, "Src:   %s",
                         cascade::lidarAnchored() ? "LIDAR" : "ENC  ");
    // The raw sensor reading (-1 = nothing to report) and the raw encoder
    // position, so a disagreement between them is visible directly.
    Brain.Screen.printAt(250, 150, "Lidr:  %.2f", cascade::lidarInches());
    Brain.Screen.printAt(250, 180, "Rev:   %.2f", cascade::revolutions());
    // Live cascade_in_per_rev measurement, in lidar inches per motor revolution.
    // Raise and lower the lift through the middle of the range and copy what
    // this settles on into config/tuning.cpp.
    Brain.Screen.printAt(250, 210, "in/rev:%.3f", cascade::measuredInPerRev());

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
// Full cascade sensor log
//
// For diagnosing the SENSORS, not the gains. Everything about the lift, as CSV,
// 20 lines a second, with both sensors raw and side by side so a disagreement
// between them can be read straight off the capture.
//
// The three columns that answer most questions:
//   det/valid  the sensor's own view -- det is isObjectDetected(), valid adds
//              the ~9999 mm "I see nothing" filter. If these go 0 mid-travel,
//              the beam is losing its target.
//   src        what the control path did about it. ENC while det=1 means the
//              reading was thrown out for being outside the trusted band, which
//              is a completely different problem from the beam dropping.
//   size       the sensor's raw signal strength. Falling as the lift rises is
//              the beam sliding off its target rather than the target moving.
// ============================================================================

static void cascadeLogTask() {
  // Blank line first: the terminal usually has boot chatter in it, and this
  // makes the start of a capture unambiguous when it gets pasted somewhere.
  printf("\n# cascade log -- drive the lift up and down on L1/L2, then copy all of this\n");
  printf("# in_per_rev=%.3f lidar_band=%.2f..%.2f limit=%s\n",
         cascade_in_per_rev, cascade_lidar_min_in, cascade_lidar_max_in,
         cascade_limit_installed ? "installed" : "PLACEHOLDER");
  printf("t,lift,tgt,out,lidar_in,raw_mm,det,valid,size,src,rev,off,inrev,btm,drops,rej,amps,floor,lim,rsl,swr\n");

  double start = Brain.timer(msec);
  while (true) {
    // Read the sensor directly here, deliberately: this is the one place that
    // wants the raw truth rather than what cascade::height() made of it.
    bool det = cascade_height_sensor.isObjectDetected();
    double raw_mm = cascade_height_sensor.objectDistance(mm);
    double raw_in = cascade_height_sensor.objectDistance(distanceUnits::in);

    // The three that describe a landing: lim is the debounced switch, rsl is
    // the creep back up after an overshoot re-opened it, and floor is the
    // encoder position the switch last closed at. A descent should end
    // lim=1 rsl=0, with at most a short burst of rsl=1 just before.
    //
    // swr is the switch read RAW, right here, every sample. It exists because
    // lim is only refreshed inside driveLift(), i.e. while something is actually
    // commanding the motors -- so with the lift parked, lim shows whatever it
    // last saw during a move, not what the switch is doing now. Push the lever
    // by hand and watch swr: that is the honest wiring test, and it works with
    // the robot sitting still.
    bool sw_raw = cascade_bottom.pressing();
    printf("%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%d,%d,%d,%s,%.3f,%.2f,%.3f,%d,%d,%d,%.2f,%.3f,%d,%d,%d\n",
           Brain.timer(msec) - start, cascade::height(), cascade::targetHeight(),
           cascade::lastOutput(), raw_in, raw_mm, det ? 1 : 0,
           cascade::sensorValid() ? 1 : 0,
           (int)cascade_height_sensor.objectRawSize(),
           cascade::lidarAnchored() ? "LIDAR" : "ENC", cascade::revolutions(),
           cascade::encoderOffset(), cascade::measuredInPerRev(),
           cascade::atBottom() ? 1 : 0, cascade::lidarDropouts(),
           cascade::lidarRejects(), cascade::motorAmps(), cascade::floorRev(),
           cascade::limitPressed() ? 1 : 0, cascade::reseating() ? 1 : 0,
           sw_raw ? 1 : 0);

    wait(50, msec);
  }
}

void startCascadeLog() {
  if (!debug) return;
  // `static thread` initializes exactly once, so repeat calls are no-ops.
  static thread logger = thread(cascadeLogTask);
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

    // Everything needed to reconstruct the fusion after the fact: ht is the
    // fused height the PID actually ran on, lidar is the raw sensor (-1 = no
    // reading), rev is the raw encoder, and src says which one ht was anchored
    // to. Plotting lidar against rev over a run is how cascade_in_per_rev gets
    // measured, and a step in ht where src flips is how a wrong one shows up.
    printf("%s t=%.0f tgt=%.2f ht=%.2f err=%.2f out=%.2f lidar=%.2f rev=%.2f src=%s\n",
           label, Brain.timer(msec) - start, cascade::targetHeight(), height,
           error, cascade::lastOutput(), cascade::lidarInches(),
           cascade::revolutions(), cascade::lidarAnchored() ? "LIDAR" : "ENC");
    wait(50, msec);
  }

  wait(1, sec);  // settle on the brake-hold before reading the final error
  printf("%s FINAL tgt=%.2f ht=%.2f err=%.2f lidar=%.2f rev=%.2f inrev=%.3f btm=%s\n",
         label, cascade::targetHeight(), cascade::height(),
         cascade::targetHeight() - cascade::height(), cascade::lidarInches(),
         cascade::revolutions(), cascade::measuredInPerRev(),
         cascade::atBottom() ? "yes" : "no");
}

}  // namespace telemetry
