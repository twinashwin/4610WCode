/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/wall-sensors.cpp                                                    */
/*                                                                            */
/*  Wall distance sensor offset calibration. See tuner/wall-sensors.h.        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "tuner/wall-sensors.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace tuner {

// One sensor's turn at the wall.
struct WallRead {
  const char* name;
  vex::distance* dev;
  double moved_in;    // how far the center is from where it started, off the wall
  double read_in;     // median reading, squared up to the wall
  double spread_in;   // max - min over the samples
  int got;            // usable samples
};

static const int SAMPLES = 25;

static bool aborted() { return controller_1.ButtonB.pressing(); }

static void show(const char* l1, const char* l2, const char* l3) {
  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("%s", l1);
  controller_1.Screen.setCursor(2, 1);
  controller_1.Screen.print("%s", l2);
  controller_1.Screen.setCursor(3, 1);
  controller_1.Screen.print("%s", l3);
}

// Heading minus target, -180..180.
static double off(double target) {
  double e = fmod(getInertialHeading() - target, 360.0);
  if (e > 180) e -= 360;
  if (e < -180) e += 360;
  return e;
}

// Median of SAMPLES readings 20 ms apart, squared up for the few degrees the
// robot may be off `facing`.
static void takeRead(WallRead& r, double facing, double moved_in) {
  double v[SAMPLES];
  r.got = 0;
  for (int i = 0; i < SAMPLES; i++) {
    if (r.dev->installed() && r.dev->isObjectDetected()) {
      v[r.got++] = r.dev->objectDistance(inches);
    }
    wait(20, msec);
  }
  r.moved_in = moved_in;
  r.read_in = 0;
  r.spread_in = 0;
  if (r.got == 0) return;
  std::sort(v, v + r.got);
  r.read_in = v[r.got / 2] * cos(degToRad(off(facing)));
  r.spread_in = v[r.got - 1] - v[0];
}

void calibrateWallSensors() {
  printf("\n# ============ WALL SENSOR OFFSET CALIBRATION ============\n");
  printf("# Start: back flat on a wall, lift down, claw closed, 3 ft clear.\n");
  printf("# Drives %.0f in off the wall, then faces each sensor at it in turn.\n",
         sensor_cal_drive_in);
  printf("# Tape numbers in use: front-to-back faces %.2f in, left-to-right "
         "faces %.2f in (0 = not measured)\n",
         sensor_cal_front_to_back_in, sensor_cal_left_to_right_in);
  show("Sensor cal", "back on the wall", "B = abort");
  controller_1.rumble("---");
  wait(3000, msec);

  double h0 = getInertialHeading();
  double x0 = x_pos, y0 = y_pos;
  double ux = sin(degToRad(h0)), uy = cos(degToRad(h0));

  // driveTo() holds correct_angle, which is whatever the last turn left it
  // at; point it at the heading the robot has now so it drives straight out.
  correct_angle = h0;
  driveTo(sensor_cal_drive_in, 2500, true, 4);

  // Facing h0 the back sensor looks at the wall; each quarter turn clockwise
  // brings round the right, the front, then the left.
  WallRead reads[4] = {
    {"back", &back_sensor, 0, 0, 0, 0},
    {"right", &right_sensor, 0, 0, 0, 0},
    {"front", &front_sensor, 0, 0, 0, 0},
    {"left", &left_sensor, 0, 0, 0, 0},
  };
  for (int k = 0; k < 4; k++) {
    if (aborted()) {
      stopChassis(vex::hold);
      printf("# ABORTED\n");
      show("Sensor cal", "ABORTED", "");
      return;
    }
    double facing = h0 + 90.0 * k;
    if (k > 0) turnToAngle(facing, 2000, true, 6);
    wait(700, msec);
    takeRead(reads[k], facing,
             (x_pos - x0) * ux + (y_pos - y0) * uy);
  }
  turnToAngle(h0 + 360.0, 2000, true, 6);

  const WallRead& b = reads[0];
  const WallRead& r = reads[1];
  const WallRead& f = reads[2];
  const WallRead& l = reads[3];

  // start_in: wall to robot center with the back on the wall. Each pair gets
  // its own from its tape number; a pair without one uses the tunable.
  double start_fb = sensor_cal_back_to_center_in;
  double start_lr = sensor_cal_back_to_center_in;
  bool tape_fb = sensor_cal_front_to_back_in > 0 && f.got && b.got;
  bool tape_lr = sensor_cal_left_to_right_in > 0 && l.got && r.got;
  if (tape_fb) {
    start_fb = (sensor_cal_front_to_back_in + f.read_in + b.read_in -
                f.moved_in - b.moved_in) / 2.0;
  }
  if (tape_lr) {
    start_lr = (sensor_cal_left_to_right_in + l.read_in + r.read_in -
                l.moved_in - r.moved_in) / 2.0;
  }

  double along[4];
  for (int k = 0; k < 4; k++) {
    const WallRead& s = reads[k];
    double start_in = (k == 0 || k == 2) ? start_fb : start_lr;
    along[k] = start_in + s.moved_in - s.read_in;
    if (s.got == 0) {
      printf("# %-5s: NO READING -- not plugged in, or nothing in range\n", s.name);
      continue;
    }
    printf("# %-5s: center %.2f in from the wall, read %.2f in (%d/%d, spread "
           "%.2f) -> face is %.2f in from center\n",
           s.name, start_in + s.moved_in, s.read_in, s.got, SAMPLES,
           s.spread_in, along[k]);
    if (s.spread_in > sensor_cal_max_spread_in) {
      printf("# >> %s readings spread %.2f in: something moved, or the beam "
             "is catching an edge. Run again.\n", s.name, s.spread_in);
    }
  }

  printf("# wall to center with the back on the wall: %.2f in from front/back "
         "(%s), %.2f in from left/right (%s)\n",
         start_fb, tape_fb ? "tape" : "sensor_cal_back_to_center_in",
         start_lr, tape_lr ? "tape" : "sensor_cal_back_to_center_in");
  if (tape_fb && tape_lr && fabs(start_fb - start_lr) > 0.4) {
    printf("# >> those two differ by %.2f in: check both tape numbers, and "
           "that the back really was flat on the wall.\n",
           fabs(start_fb - start_lr));
  }
  if (!tape_fb || !tape_lr) {
    printf("# >> no tape number for %s: those offsets are only as good as "
           "sensor_cal_back_to_center_in (%.2f in).\n",
           !tape_fb && !tape_lr ? "either pair"
                                : !tape_fb ? "front/back" : "left/right",
           sensor_cal_back_to_center_in);
  }

  printf("#\n# paste into the \"Wall distance sensors\" section of "
         "config/tuning.cpp (the other four offsets stay):\n");
  if (f.got) printf("double front_sensor_offsetY = %.2f;   // was %.2f\n", along[2], front_sensor_offsetY);
  if (b.got) printf("double back_sensor_offsetY = %.2f;   // was %.2f\n", -along[0], back_sensor_offsetY);
  if (l.got) printf("double left_sensor_offsetX = %.2f;   // was %.2f\n", -along[3], left_sensor_offsetX);
  if (r.got) printf("double right_sensor_offsetX = %.2f;   // was %.2f\n", along[1], right_sensor_offsetX);
  printf("# =========================================================\n\n");

  char l1[24], l2[24];
  snprintf(l1, sizeof(l1), "F %.2f  B %.2f", along[2], -along[0]);
  snprintf(l2, sizeof(l2), "L %.2f  R %.2f", -along[3], along[1]);
  show(l1, l2, "A = done");
  controller_1.rumble("..-");
  while (!controller_1.ButtonA.pressing()) wait(50, msec);
}

}  // namespace tuner
