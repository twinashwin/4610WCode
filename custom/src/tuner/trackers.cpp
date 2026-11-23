/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/trackers.cpp                                                        */
/*                                                                            */
/*  Tracking-wheel offset calibration. See tuner/trackers.h for the math and   */
/*  what limits the accuracy.                                                  */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "tuner/trackers.h"
#include <cmath>
#include <cstdio>

namespace tuner {

// What one spin measured.
struct Pass {
  double turned_deg;    // what the inertial saw, signed (+ = clockwise)
  double h_travel_in;   // how far the horizontal tracker rolled, signed
  double v_travel_in;   // ... and the vertical one
  double h_offset_in;   // -travel / theta: the answer, in tuning.cpp's sign
  double v_offset_in;
  bool aborted;
};

static bool abortRequested() { return controller_1.ButtonB.pressing(); }

static void controllerLines(const char* l1, const char* l2, const char* l3) {
  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("%s", l1);
  controller_1.Screen.setCursor(2, 1);
  controller_1.Screen.print("%s", l2);
  controller_1.Screen.setCursor(3, 1);
  controller_1.Screen.print("%s", l3);
}

/*
 * spinPass
 * One spin of tracker_cal_turn_deg in the given direction (+1 clockwise, the
 * direction the heading grows in), then a settle and a read.
 *
 * Driven through driveChassis() directly: there is no target to close a loop
 * on, the exact angle does not matter, and a PID's deceleration would only add
 * a chance for a wheel to scrub. The last tracker_cal_slow_deg run at the slow
 * voltage so the stop is gentle -- a tracking wheel that bounces at the stop
 * skips counts, and skipped counts are exactly what this is measuring.
 */
static Pass spinPass(int dir) {
  Pass p = {0, 0, 0, 0, 0, false};

  double th0 = getInertialHeading();
  double h0 = horizontal_tracker.position(degrees);
  double v0 = vertical_tracker.position(degrees);

  while (true) {
    double turned = (getInertialHeading() - th0) * dir;
    if (turned >= tracker_cal_turn_deg) break;
    if (abortRequested()) { p.aborted = true; break; }
    double remaining = tracker_cal_turn_deg - turned;
    double volts = (remaining < tracker_cal_slow_deg) ? tracker_cal_slow_volts
                                                      : tracker_cal_volts;
    driveChassis(dir * volts, -dir * volts);
    wait(motion_tick_msec, msec);
  }
  stopChassis(vex::hold);
  wait(tracker_cal_settle_msec, msec);

  double th1 = getInertialHeading();
  double h1 = horizontal_tracker.position(degrees);
  double v1 = vertical_tracker.position(degrees);

  p.turned_deg = th1 - th0;
  double theta = degToRad(p.turned_deg);
  p.h_travel_in = (h1 - h0) * horizontal_tracker_diameter * M_PI / 360.0;
  p.v_travel_in = (v1 - v0) * vertical_tracker_diameter * M_PI / 360.0;
  if (fabs(theta) > 1e-6) {
    // Odometry integrates travel / dtheta + offset, so this is the offset that
    // makes a pure spin integrate to zero translation. See trackers.h.
    p.h_offset_in = -p.h_travel_in / theta;
    p.v_offset_in = -p.v_travel_in / theta;
  }
  return p;
}

static void printPass(const char* name, const Pass& p) {
  printf("# %s: turned %.1f deg; horizontal rolled %.3f in -> offset %.4f in; "
         "vertical rolled %.3f in -> offset %.4f in\n",
         name, p.turned_deg, p.h_travel_in, p.h_offset_in, p.v_travel_in,
         p.v_offset_in);
}

void calibrateTrackerOffsets() {
  printf("\n# ============ TRACKING-WHEEL OFFSET CALIBRATION ============\n");
  printf("# Spins %.0f deg clockwise, then back. Needs one robot-length clear\n",
         tracker_cal_turn_deg);
  printf("# all round. Note where the robot points now: it should point the\n");
  printf("# same way when this finishes. Press controller B to abort.\n");
  printf("# diameters in use: horizontal %.4f in, vertical %.4f in\n",
         horizontal_tracker_diameter, vertical_tracker_diameter);

  bool have_h = horizontal_tracker.installed();
  bool have_v = vertical_tracker.installed();
  if (!have_h) printf("# >> horizontal_tracker NOT INSTALLED -- its result will be 0\n");
  if (!have_v) printf("# >> vertical_tracker NOT INSTALLED -- its result will be 0\n");

  controllerLines("Tracker cal", "spinning...", "B = abort");
  printf("# starting in 3 s\n");
  controller_1.rumble("---");
  wait(3000, msec);

  // The heading-hold thread self-gates on is_turning, exactly as every motion
  // function does; setting it keeps the hold off the chassis for the spin.
  is_turning = true;
  Pass cw = spinPass(+1);
  Pass ccw = {0, 0, 0, 0, 0, true};
  if (!cw.aborted) {
    wait(1000, msec);
    ccw = spinPass(-1);
  }
  stopChassis(vex::hold);
  is_turning = false;

  if (cw.aborted || ccw.aborted) {
    printf("# ABORTED\n");
    if (!cw.aborted) printPass("clockwise", cw);
    controllerLines("Tracker cal", "ABORTED", "");
    return;
  }

  printPass("clockwise", cw);
  printPass("counter-clockwise", ccw);

  double h_avg = (cw.h_offset_in + ccw.h_offset_in) / 2.0;
  double v_avg = (cw.v_offset_in + ccw.v_offset_in) / 2.0;
  double h_spread = fabs(cw.h_offset_in - ccw.h_offset_in);
  double v_spread = fabs(cw.v_offset_in - ccw.v_offset_in);

  printf("# spread between passes: horizontal %.4f in, vertical %.4f in\n",
         h_spread, v_spread);
  if (h_spread > tracker_cal_max_spread_in || v_spread > tracker_cal_max_spread_in) {
    printf("# >> spread above %.3f in: a wheel slipped or skipped. Lower\n",
           tracker_cal_max_spread_in);
    printf("#    tracker_cal_volts, check the wheel is on the floor, run again.\n");
  }
  printf("#\n# paste into the \"Tracking wheels\" section of config/tuning.cpp:\n");
  printf("double horizontal_tracker_dist_from_center = %.4f;\n", h_avg);
  printf("double vertical_tracker_dist_from_center = %.4f;\n", v_avg);
  printf("# (the inertial says the robot is back on its start heading; if it\n");
  printf("#  visibly is not, the inertial's scale is off by that angle / %.0f)\n",
         2 * tracker_cal_turn_deg);
  printf("# ===========================================================\n\n");

  // Hold the numbers on the controller until A is pressed, because
  // runAutonomous() prints over the screen the moment this returns.
  char l1[24], l2[24];
  snprintf(l1, sizeof(l1), "H %.3f  V %.3f", h_avg, v_avg);
  snprintf(l2, sizeof(l2), "spread %.3f %.3f", h_spread, v_spread);
  controllerLines(l1, l2, "A = done");
  controller_1.rumble("..-");
  while (!controller_1.ButtonA.pressing()) wait(50, msec);
}

}  // namespace tuner
