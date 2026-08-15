/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/wall-reset.cpp                                                     */
/*                                                                            */
/*  Snapping the odometry pose back onto a field wall with a distance sensor.  */
/*                                                                            */
/*  Four public entry points -- resetPositionFront/Back/Left/Right() -- all of */
/*  which are thin wrappers over one function that does the geometry. Each     */
/*  corrects ONE axis, X or Y, never both, and never the heading.              */
/*                                                                            */
/*  Every gate these apply is a tunable in the "Wall-reset gates" section of   */
/*  config/tuning.cpp. Turn on motion_log and every rejection prints its       */
/*  reason and its numbers.                                                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "telemetry.h"
#include <cmath>
#include <stdio.h>  // snprintf, for the wall-reset telemetry marks

// Rejection reporting. Every gate below leaves through here, so a rejected
// reset is never silent: returning quietly leaves the pose at whatever
// setPos() guessed and nothing in the log distinguishes that from a reset that
// ran and agreed -- which is how a start position ends up inches out with every
// move after it inheriting the error.
static bool rejectReset(const char* why) {
  char buf[160];
  snprintf(buf, sizeof(buf), "POSE RESET REJECTED (%s)", why);
  telemetry::motionMark(buf);
  return false;
}

/*
 * medianOf
 * Median of the first n entries of v, in place. n is small and bounded, so the
 * insertion sort is the cheap answer.
 */
static double medianOf(double* v, int n) {
  for (int i = 1; i < n; i++) {
    double key = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  return (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

/*
 * resetPositionWithSensor
 * Snaps ONE axis of the odometry pose off a field wall. X or Y, never both --
 * one range to one flat wall constrains the robot's distance from that wall and
 * nothing else, and it says nothing at all about heading.
 *
 * The robot does NOT have to be square to the wall. Three things make an angled
 * reset work, and all three matter:
 *
 *   1. WHICH WALL. The beam is ray-cast from the sensor's estimated field
 *      position, and the wall it actually reaches is the wall used. Bucketing
 *      the heading into 90 degree quadrants -- the obvious version -- picks the
 *      wall the sensor points *toward*, which near a corner is not the wall the
 *      beam *hits*. The ray-cast also knows where along the wall the beam
 *      lands, which is what makes the corner check possible.
 *
 *   2. CONE, NOT RAY. A ToF sensor lights a cone and reports the nearest strong
 *      return in it, so while the incidence angle is inside the cone half-angle
 *      the reading already IS the perpendicular distance. Only past that does
 *      it stretch, as 1/cos(incidence - half_angle). See
 *      wall_reset_cone_half_angle_deg in tuning.cpp; set it to 0 for the naive
 *      reading*cos(incidence) model.
 *
 *   3. KNOWING WHEN TO REFUSE. Angle costs signal and multiplies error, and a
 *      distance sensor cannot tell a wall from a robot parked against one. Each
 *      gate in tuning.cpp's wall-reset block throws out a reading the geometry
 *      cannot vouch for; the pose then stays on odometry, which is the safe
 *      answer. `motion_log` prints every rejection with its numbers.
 *
 * The ray-cast and the corner check read the current pose estimate -- the same
 * estimate being corrected. That is fine for choosing a wall (an error big
 * enough to change the answer is an error big enough to fail
 * wall_reset_max_correction_in) but it is why the corner margin wants to be
 * comfortably larger than the pose error you actually expect.
 *
 * - sensor: distance sensor to read
 * - s_x, s_y: where it sits relative to robot center, inches. X: + = right.
 *   Y: + = toward the front.
 * - sensor_angle_offset: which way it points relative to the robot's front, in
 *   degrees (0 = front, 90 = right, 180 = back, 270 = left)
 * - half_field_in: center to wall, inches. Named to avoid shadowing the global
 *   field_half_size, which is what every caller passes.
 *
 * Returns true only if the pose was actually corrected.
 *
 ** - IMPORTANT NOTE FOR THE USER - **
 * - DO NOT CALL THIS FUNCTION DIRECTLY, use the specific direction functions below instead.
 */
bool resetPositionWithSensor(vex::distance& sensor, double s_x, double s_y, double sensor_angle_offset, double half_field_in) {
  char buf[160];

  // ---- Gate 1: hold still -------------------------------------------------
  // The range, the heading and the pose are read over a few milliseconds. While
  // the robot moves they describe three different instants and the reset
  // quietly absorbs the difference.
  //
  // Wait for the robot to settle rather than refusing outright: these are
  // almost always called the instant a move ends, and the velocity estimate is
  // filtered, so it trails the real stop by a few ticks. Free when the robot is
  // already still.
  double settle_start = Brain.timer(msec);
  while (Brain.timer(msec) - settle_start < wall_reset_settle_msec) {
    bool fast = wall_reset_max_speed_in_s > 0 && fabs(robot_vel_in_s) > wall_reset_max_speed_in_s;
    bool spinning = wall_reset_max_omega_deg_s > 0 && fabs(robot_omega_deg_s) > wall_reset_max_omega_deg_s;
    if (!fast && !spinning) break;
    wait(motion_tick_msec, msec);
  }
  if (wall_reset_max_speed_in_s > 0 && fabs(robot_vel_in_s) > wall_reset_max_speed_in_s) {
    snprintf(buf, sizeof(buf), "moving, %.1f in/s", fabs(robot_vel_in_s));
    return rejectReset(buf);
  }
  if (wall_reset_max_omega_deg_s > 0 && fabs(robot_omega_deg_s) > wall_reset_max_omega_deg_s) {
    snprintf(buf, sizeof(buf), "turning, %.0f deg/s", fabs(robot_omega_deg_s));
    return rejectReset(buf);
  }

  // ---- Gate 2: a reading we can stand behind ------------------------------
  // The median survives a single dropout; the spread catches the robot still
  // rocking on its wheels, or a beam grazing an edge and flicking between the
  // near object and the wall behind it.
  int n_want = wall_reset_samples;
  if (n_want < 1) n_want = 1;
  if (n_want > WALL_RESET_MAX_SAMPLES) n_want = WALL_RESET_MAX_SAMPLES;
  double samples[WALL_RESET_MAX_SAMPLES];
  int n_got = 0;
  for (int i = 0; i < n_want; i++) {
    if (i) wait(motion_tick_msec, msec);
    if (!sensor.isObjectDetected()) continue;
    double r = sensor.objectDistance(inches);
    if (r <= 0 || r > wall_reset_max_range_in) continue;
    if (wall_reset_min_signal > 0 && sensor.objectRawSize() < wall_reset_min_signal) continue;
    samples[n_got++] = r;
  }
  if (n_got < (n_want + 1) / 2) {
    snprintf(buf, sizeof(buf), "only %d/%d readings usable", n_got, n_want);
    return rejectReset(buf);
  }
  double spread = samples[0], lo = samples[0];
  for (int i = 1; i < n_got; i++) {
    if (samples[i] > spread) spread = samples[i];
    if (samples[i] < lo) lo = samples[i];
  }
  spread -= lo;
  if (wall_reset_max_spread_in > 0 && spread > wall_reset_max_spread_in) {
    snprintf(buf, sizeof(buf), "readings spread %.2f in", spread);
    return rejectReset(buf);
  }
  double reading = medianOf(samples, n_got);

  // ---- Where the sensor is, and where it is looking -----------------------
  // Field frame: heading is CLOCKWISE from +Y, so a unit vector at heading h is
  // (sin h, cos h), matching the rest of this library.
  double theta_rad = degToRad(getInertialHeading());
  double off_x = (s_x * cos(theta_rad)) + (s_y * sin(theta_rad));
  double off_y = (-s_x * sin(theta_rad)) + (s_y * cos(theta_rad));
  double sensor_x = x_pos + off_x;
  double sensor_y = y_pos + off_y;

  double beam_rad = degToRad(getInertialHeading() + sensor_angle_offset);
  double dir_x = sin(beam_rad), dir_y = cos(beam_rad);

  // ---- Gate 3: ray-cast to find the wall the beam actually reaches --------
  // Walls in order N(+Y), E(+X), S(-Y), W(-X), each by its OUTWARD normal.
  const double wall_nx[4] = {0, 1, 0, -1};
  const double wall_ny[4] = {1, 0, -1, 0};
  const char* wall_name[4] = {"N", "E", "S", "W"};
  // The beam hits the NEAREST wall it is pointed at; that one is the answer or
  // there is no answer. A wall that fails the corner check must not hand the
  // reset off to the wall behind it -- the beam never gets that far.
  int hit_wall = -1;
  double hit_t = 0, hit_approach = 0;

  for (int w = 0; w < 4; w++) {
    double approach = dir_x * wall_nx[w] + dir_y * wall_ny[w];  // = cos(incidence)
    if (approach <= 1e-6) continue;                             // pointing away
    double gap = half_field_in - (sensor_x * wall_nx[w] + sensor_y * wall_ny[w]);
    if (gap <= 0) continue;                                     // already past it
    double t = gap / approach;
    if (hit_wall >= 0 && t >= hit_t) continue;                  // a nearer wall wins
    hit_wall = w;
    hit_t = t;
    hit_approach = approach;
  }

  if (hit_wall < 0) return rejectReset("beam finds no wall");

  // Where along the wall the beam lands. At an angle this walks a long way
  // sideways, and near the end of the wall the beam slips into the corner and
  // ranges on the adjoining one instead -- plausible-looking and completely
  // wrong.
  double along = (wall_nx[hit_wall] != 0) ? (sensor_y + hit_t * dir_y)
                                          : (sensor_x + hit_t * dir_x);
  if (fabs(along) > half_field_in - wall_reset_corner_margin_in) {
    snprintf(buf, sizeof(buf), "beam lands %.1f in along the %s wall, too near a corner",
             along, wall_name[hit_wall]);
    return rejectReset(buf);
  }

  double hit_incidence_deg = radToDeg(acos(hit_approach > 1.0 ? 1.0 : hit_approach));

  // ---- Gate 4: incidence ---------------------------------------------------
  // Past roughly 40 degrees the return off a smooth wall goes specular and the
  // 1/cos stretch is steep enough that a couple of degrees of inertial drift is
  // worth an inch of pose.
  if (hit_incidence_deg > wall_reset_max_incidence_deg) {
    snprintf(buf, sizeof(buf), "incidence %.0f deg > %.0f", hit_incidence_deg,
             wall_reset_max_incidence_deg);
    return rejectReset(buf);
  }

  // ---- The correction itself ----------------------------------------------
  // Cone model: the nearest return inside the cone is the one the sensor
  // reports, so the effective off-normal angle is the incidence less the cone
  // half-angle, floored at zero.
  double effective_deg = hit_incidence_deg - wall_reset_cone_half_angle_deg;
  if (effective_deg < 0) effective_deg = 0;
  double perpendicular = reading * cos(degToRad(effective_deg));

  // The sensor's coordinate along the wall's outward normal is half_field_in
  // minus its perpendicular distance; back the mounting offset out of that to
  // get robot center.
  bool resetting_x = (wall_nx[hit_wall] != 0);
  double wall_sign = resetting_x ? wall_nx[hit_wall] : wall_ny[hit_wall];
  double new_pos = wall_sign * (half_field_in - perpendicular)
                   - (resetting_x ? off_x : off_y);

  // ---- Gate 5: does the answer make sense? --------------------------------
  double old_pos = resetting_x ? x_pos : y_pos;
  double correction = new_pos - old_pos;
  if (fabs(new_pos) > half_field_in) {
    snprintf(buf, sizeof(buf), "%c=%.1f is off the field", resetting_x ? 'X' : 'Y', new_pos);
    return rejectReset(buf);
  }
  if (wall_reset_max_correction_in > 0 && fabs(correction) > wall_reset_max_correction_in) {
    // Most likely the beam found a robot, a goal or a stack rather than the
    // wall. Trusting it would be worse than keeping the odometry.
    snprintf(buf, sizeof(buf), "%c off by %.1f in, expected %.1f in of wall, read %.1f",
             resetting_x ? 'X' : 'Y', correction, hit_t, reading);
    return rejectReset(buf);
  }

  // ---- Apply, through the odom loop ---------------------------------------
  // As a delta, so anything the tracker integrates between here and the loop
  // picking it up survives. Falls back to a direct write if no tracker is
  // running, mirroring setPos().
  motion::pose_fix_dx = resetting_x ? correction : 0;
  motion::pose_fix_dy = resetting_x ? 0 : correction;
  motion::pose_fix_pending = true;
  double start = Brain.timer(msec);
  while (motion::pose_fix_pending && Brain.timer(msec) - start < odom_request_timeout_msec) {
    wait(5, msec);
  }
  if (motion::pose_fix_pending) {
    if (resetting_x) x_pos += motion::pose_fix_dx; else y_pos += motion::pose_fix_dy;
    motion::pose_fix_dx = 0;
    motion::pose_fix_dy = 0;
    motion::pose_fix_pending = false;
  }

  snprintf(buf, sizeof(buf), "pose reset applied (%c %+.2f in, %s wall, %.0f deg, read %.2f)",
           resetting_x ? 'X' : 'Y', correction, wall_name[hit_wall],
           hit_incidence_deg, reading);
  telemetry::motionMark(buf);
  return true;
}

// ============================================================================
// The four directions
// ============================================================================
//
// Each picks its sensor, that sensor's mounting offsets, and which way it points
// relative to the robot's front. Everything else is the function above.

/*
 * resetPositionFront
 * Resets position using the front distance sensor.
 */
bool resetPositionFront() {
  return resetPositionWithSensor(front_sensor, front_sensor_offsetX,
                                 front_sensor_offsetY, 0.0, field_half_size);
}

/*
 * resetPositionBack
 * Resets position using the back distance sensor.
 */
bool resetPositionBack() {
  return resetPositionWithSensor(back_sensor, back_sensor_offsetX,
                                 back_sensor_offsetY, 180.0, field_half_size);
}

/*
 * resetPositionLeft
 * Resets position using the left distance sensor.
 */
bool resetPositionLeft() {
  return resetPositionWithSensor(left_sensor, left_sensor_offsetX,
                                 left_sensor_offsetY, 270.0, field_half_size);
}

/*
 * resetPositionRight
 * Resets position using the right distance sensor.
 */
bool resetPositionRight() {
  return resetPositionWithSensor(right_sensor, right_sensor_offsetX,
                                 right_sensor_offsetY, 90.0, field_half_size);
}
