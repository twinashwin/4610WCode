/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/odometry.cpp                                                       */
/*                                                                            */
/*  Where the robot thinks it is. Four tracker threads -- one per combination  */
/*  of tracking wheels that might be installed -- plus the velocity estimate    */
/*  they produce and the two ways the pose can be overridden from outside.      */
/*                                                                            */
/*  Exactly ONE tracker ever runs; chassis::startTracking() picks it from the   */
/*  using_*_tracker flags in config/tuning.cpp and spawns it once.              */
/*                                                                            */
/*  FRAME: inches from the center of the field, +Y toward the far side, +X to   */
/*  the right. Headings are degrees, 0 = +Y, increasing CLOCKWISE -- so the     */
/*  unit vector at heading h is (sin h, cos h), which is why x picks up the     */
/*  sine and y the cosine throughout this file.                                 */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "utils.h"
#include "motor-control.h"
#include "motion/internal.h"
#include <cmath>

// ============================================================================
// THE POSE
// ============================================================================

double x_pos = 0, y_pos = 0;
double robot_vel_in_s = 0, robot_omega_deg_s = 0;

// Timestamp of the last velocity update, shared by all four trackers -- only one
// of them ever runs, so there is no contention.
static double prev_vel_t_msec = 0;

// ============================================================================
// POSE OVERRIDE AND CORRECTION
// ============================================================================

// Pose-override request, consumed by whichever track* odom loop is running.
// setPos() posts the target pose here instead of writing x_pos/y_pos/heading
// directly, so the running odom loop can apply the heading change and re-seed
// its own prev_* state in the same iteration. Doing it any other way lets the
// loop see a heading discontinuity and integrate a phantom position shift
// (the tracker offsets from center make a pure rotation look like translation).
static bool odom_set_pending = false;
static double odom_set_x = 0, odom_set_y = 0, odom_set_theta = 0;

namespace motion {
// Pose-CORRECTION request, posted by the wall resets. Declared in
// motion/internal.h; see the long note there for why a reset is a delta rather
// than an absolute write, and why it deliberately does NOT go through
// odom_set_pending.
bool pose_fix_pending = false;
double pose_fix_dx = 0, pose_fix_dy = 0;

// The same again for MCL (mcl.cpp). A separate channel so MCL's steady drip of
// small deltas can never overwrite a wall reset's pending one -- and because
// MCL reads the cleared flag as the receipt that its correction has landed.
bool mcl_fix_pending = false;
double mcl_fix_dx = 0, mcl_fix_dy = 0;
}  // namespace motion

/*
 * applyPendingPoseFix
 * Called once per iteration by every tracker. Pure translation, so unlike the
 * odom_set_pending branch there is nothing to re-seed: a position offset does
 * not change any encoder or heading delta.
 */
static void applyPendingPoseFix() {
  if (motion::pose_fix_pending) {
    x_pos += motion::pose_fix_dx;
    y_pos += motion::pose_fix_dy;
    motion::pose_fix_dx = 0;
    motion::pose_fix_dy = 0;
    motion::pose_fix_pending = false;
  }
  if (motion::mcl_fix_pending) {
    x_pos += motion::mcl_fix_dx;
    y_pos += motion::mcl_fix_dy;
    motion::mcl_fix_dx = 0;
    motion::mcl_fix_dy = 0;
    motion::mcl_fix_pending = false;
  }
}

// ============================================================================
// VELOCITY ESTIMATION
// ============================================================================
//
// Nothing in this project had a velocity before the path follower needed one.
// It comes from the odometry deltas rather than from the drive motors: the
// tracking wheels measure travel over the floor, a driven wheel measures itself,
// and the difference is exactly the slip a velocity should not contain. (The
// original reason was blunter -- the previous drive mixed cartridges, so
// left_chassis.velocity() averaged two different scales. The rebuilt drive is
// all blue, but the tracking-wheel argument stands.) The odometry loop already
// computes the body-frame forward step and the heading step every tick for the
// pose -- the velocity is the same two numbers divided by time.
//
// Called once per tick by whichever track* loop is running, with the same
// deltas that were just integrated into x_pos/y_pos.

/*
 * updateVelocity
 * - delta_fwd_in: body-frame forward travel this tick, in inches. SIGNED --
 *   pass the local-Y component, not hypot(), or reversing reads as driving
 *   forward and the feedforward's sgn(v) term pushes kS the wrong way.
 * - delta_heading_rad: heading change this tick, radians, same sign convention
 *   as the inertial sensor (clockwise positive).
 */
static void updateVelocity(double delta_fwd_in, double delta_heading_rad) {
  double now_msec = Brain.timer(msec);
  double vel_dt = (now_msec - prev_vel_t_msec) / 1000.0;
  // A dt this small means the clock has not ticked between iterations; dividing
  // by it produces a meaningless spike that the filter then takes 30 ms to
  // forget. Skip the sample and let the next one cover both intervals.
  if (vel_dt <= vel_min_dt_s) return;

  // Divide by the MEASURED interval rather than a nominal 10 ms. The dominant
  // error here is not encoder quantization -- a 0.088 degree rotation-sensor
  // count is 0.0015" on a 2.012" wheel, i.e. 0.15 in/s, which is nothing. It is
  // LOOP JITTER: this thread shares one core with the control loop, the
  // telemetry printer and the cascade PID, so a nominal 10 ms tick that
  // actually took 12 ms would report a speed 20% low.
  double raw_v = delta_fwd_in / vel_dt;
  double raw_w = radToDeg(delta_heading_rad) / vel_dt;

  // First-order IIR -- see vel_filter_alpha in config/tuning.cpp for the sizing.
  robot_vel_in_s += vel_filter_alpha * (raw_v - robot_vel_in_s);
  robot_omega_deg_s += vel_filter_alpha * (raw_w - robot_omega_deg_s);
  prev_vel_t_msec = now_msec;
}

/*
 * resetVelocity
 * Call from the odom_set_pending branch of every tracker. A setPos() moves the
 * pose discontinuously, so the deltas either side of it describe nothing the
 * robot did; carrying the old velocity across would leave the feedforward
 * commanding volts for a motion that is not happening.
 */
static void resetVelocity() {
  robot_vel_in_s = 0;
  robot_omega_deg_s = 0;
  prev_vel_t_msec = Brain.timer(msec);
}

// ============================================================================
// SETTING THE POSE
// ============================================================================

/*
 * setPos
 * Overrides the current odometry pose. Sets the tracked (x, y) position (inches,
 * origin = field center) and the heading (theta, degrees, same convention as
 * getInertialHeading(): 0 = +Y, 90 = +X, increasing clockwise). Use it to seed
 * the starting pose at the beginning of autonomous, or to snap the pose after a
 * known landmark.
 *
 * The request is handed to whichever track* odom loop is running, which applies
 * the heading + pose and re-seeds its own prev_* state in a single iteration, so
 * the loop never integrates the heading jump as a phantom translation. If no
 * odom loop consumes it within a short window (e.g. called before tracking has
 * started), it is applied directly here as a fallback.
 */
void setPos(double x, double y, double theta) {
  odom_set_x = x;
  odom_set_y = y;
  odom_set_theta = theta;
  odom_set_pending = true;

  // Wait briefly for the odom loop to apply it (atomic path); fall back to a
  // direct write if nothing consumes the request.
  double start = Brain.timer(msec);
  while (odom_set_pending && Brain.timer(msec) - start < odom_request_timeout_msec) {
    wait(5, msec);
  }
  if (odom_set_pending) {
    inertial_sensor.setRotation(theta, degrees);
    correct_angle = theta;
    x_pos = x;
    y_pos = y;
    odom_set_pending = false;
  }
}

// ============================================================================
// THE TRACKERS
// ============================================================================

/*
 * trackNoOdomWheel
 * Tracks the robot's position using only drivetrain encoders and inertial sensor.
 * Assumes no external odometry tracking wheels.
 */
void trackNoOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_left_deg = getLeftRotationDegree(), prev_right_deg = getRightRotationDegree();
  double delta_local_y_in = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_left_deg = getLeftRotationDegree();
      prev_right_deg = getRightRotationDegree();
      resetVelocity();
      odom_set_pending = false;
      wait(motion_tick_msec, msec);
      continue;
    }
    applyPendingPoseFix();
    double heading_rad = degToRad(getInertialHeading());
    double left_deg = getLeftRotationDegree();
    double right_deg = getRightRotationDegree();
    double delta_heading_rad = heading_rad - prev_heading_rad; // Change in heading (radians)
    double delta_left_in = (left_deg - prev_left_deg) * wheel_distance_in / 360.0;   // Left wheel delta (inches)
    double delta_right_in = (right_deg - prev_right_deg) * wheel_distance_in / 360.0; // Right wheel delta (inches)
    // If no heading change, treat as straight movement
    if (fabs(delta_heading_rad) < odom_heading_epsilon_rad) {
      delta_local_y_in = (delta_left_in + delta_right_in) / 2.0;
    } else {
      // Calculate arc movement for each wheel
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      double delta_local_y_left_in = sin_multiplier * (delta_left_in / delta_heading_rad + distance_between_wheels / 2.0);
      double delta_local_y_right_in = sin_multiplier * (delta_right_in / delta_heading_rad + distance_between_wheels / 2.0);
      delta_local_y_in = (delta_local_y_left_in + delta_local_y_right_in) / 2.0;
    }
    // Update global position using polar coordinates
    double polar_angle_rad = prev_heading_rad + delta_heading_rad / 2.0;
    double polar_radius_in = delta_local_y_in;

    x_pos += polar_radius_in * sin(polar_angle_rad);
    y_pos += polar_radius_in * cos(polar_angle_rad);

    updateVelocity(delta_local_y_in, delta_heading_rad);

    prev_heading_rad = heading_rad;
    prev_left_deg = left_deg;
    prev_right_deg = right_deg;

    wait(motion_tick_msec, msec);
  }
}

/*
 * trackXYOdomWheel
 * Tracks the robot's position using both horizontal and vertical odometry wheels
 * plus inertial heading. This is the one that runs on the current robot.
 */
void trackXYOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_horizontal_pos_deg = horizontal_tracker.position(degrees), prev_vertical_pos_deg = vertical_tracker.position(degrees);
  double delta_local_x_in = 0, delta_local_y_in = 0;
  double local_polar_angle_rad = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_horizontal_pos_deg = horizontal_tracker.position(degrees);
      prev_vertical_pos_deg = vertical_tracker.position(degrees);
      resetVelocity();
      odom_set_pending = false;
      wait(motion_tick_msec, msec);
      continue;
    }
    applyPendingPoseFix();
    double heading_rad = degToRad(getInertialHeading());
    double horizontal_pos_deg = horizontal_tracker.position(degrees);
    double vertical_pos_deg = vertical_tracker.position(degrees);
    double delta_heading_rad = heading_rad - prev_heading_rad;
    double delta_horizontal_in = (horizontal_pos_deg - prev_horizontal_pos_deg) * horizontal_tracker_diameter * M_PI / 360.0; // horizontal tracker delta (inches)
    double delta_vertical_in = (vertical_pos_deg - prev_vertical_pos_deg) * vertical_tracker_diameter * M_PI / 360.0; // vertical tracker delta (inches)

    // Calculate local movement based on heading change
    if (fabs(delta_heading_rad) < odom_heading_epsilon_rad) {
      delta_local_x_in = delta_horizontal_in;
      delta_local_y_in = delta_vertical_in;
    } else {
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      delta_local_x_in = sin_multiplier * ((delta_horizontal_in / delta_heading_rad) + horizontal_tracker_dist_from_center);
      delta_local_y_in = sin_multiplier * ((delta_vertical_in / delta_heading_rad) + vertical_tracker_dist_from_center);
    }

    // Avoid undefined atan2(0, 0)
    if (fabs(delta_local_x_in) < odom_min_delta_in && fabs(delta_local_y_in) < odom_min_delta_in) {
      local_polar_angle_rad = 0;
    } else {
      local_polar_angle_rad = atan2(delta_local_y_in, delta_local_x_in);
    }
    double polar_radius_in = sqrt(pow(delta_local_x_in, 2) + pow(delta_local_y_in, 2));
    // Rotate the local step by the MID-TICK heading, theta_prev + delta/2, which
    // is heading_rad - delta/2 -- the arc formula above describes the chord of a
    // constant-curvature arc, and its direction is the average heading over the
    // tick, not the heading at either end of it.
    //
    // This used to SUBTRACT delta/2, i.e. rotate by theta_prev + 3*delta/2, an
    // error of one whole tick's heading change on every tick. It cancels on a
    // straight line and biases every arc, so it read as scale error that only
    // appeared while turning. trackNoOdomWheel() below has always used
    // prev_heading_rad + delta/2, which is the same angle written the other way
    // round; the two trackers now agree.
    double polar_angle_rad = local_polar_angle_rad - heading_rad + (delta_heading_rad / 2);

    x_pos += polar_radius_in * cos(polar_angle_rad);
    y_pos += polar_radius_in * sin(polar_angle_rad);

    updateVelocity(delta_local_y_in, delta_heading_rad);

    prev_heading_rad = heading_rad;
    prev_horizontal_pos_deg = horizontal_pos_deg;
    prev_vertical_pos_deg = vertical_pos_deg;

    wait(motion_tick_msec, msec);
  }
}

/*
 * trackXOdomWheel
 * Tracks position using only horizontal odometry wheel + drivetrain encoders + inertial heading.
 */
void trackXOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_horizontal_pos_deg = horizontal_tracker.position(degrees);
  double prev_left_deg = getLeftRotationDegree(), prev_right_deg = getRightRotationDegree();
  double delta_local_x_in = 0, delta_local_y_in = 0;
  double local_polar_angle_rad = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_horizontal_pos_deg = horizontal_tracker.position(degrees);
      prev_left_deg = getLeftRotationDegree();
      prev_right_deg = getRightRotationDegree();
      resetVelocity();
      odom_set_pending = false;
      wait(motion_tick_msec, msec);
      continue;
    }
    applyPendingPoseFix();
    double heading_rad = degToRad(getInertialHeading());
    double horizontal_pos_deg = horizontal_tracker.position(degrees);
    double left_deg = getLeftRotationDegree();
    double right_deg = getRightRotationDegree();
    double delta_heading_rad = heading_rad - prev_heading_rad;
    double delta_horizontal_in = (horizontal_pos_deg - prev_horizontal_pos_deg) * horizontal_tracker_diameter * M_PI / 360.0; // horizontal tracker delta (inches)
    double delta_left_in = (left_deg - prev_left_deg) * wheel_distance_in / 360.0;   // Left wheel delta (inches)
    double delta_right_in = (right_deg - prev_right_deg) * wheel_distance_in / 360.0; // Right wheel delta (inches)

    // Calculate local movement based on heading change
    if (fabs(delta_heading_rad) < odom_heading_epsilon_rad) {
      delta_local_x_in = delta_horizontal_in;
      delta_local_y_in = (delta_left_in + delta_right_in) / 2.0;
    } else {
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      delta_local_x_in = sin_multiplier * ((delta_horizontal_in / delta_heading_rad) + horizontal_tracker_dist_from_center);
      double delta_local_y_left_in = sin_multiplier * (delta_left_in / delta_heading_rad + distance_between_wheels / 2.0);
      double delta_local_y_right_in = sin_multiplier * (delta_right_in / delta_heading_rad + distance_between_wheels / 2.0);
      delta_local_y_in = (delta_local_y_left_in + delta_local_y_right_in) / 2.0;
    }

    if (fabs(delta_local_x_in) < odom_min_delta_in && fabs(delta_local_y_in) < odom_min_delta_in) {
      local_polar_angle_rad = 0;
    } else {
      local_polar_angle_rad = atan2(delta_local_y_in, delta_local_x_in);
    }
    double polar_radius_in = sqrt(pow(delta_local_x_in, 2) + pow(delta_local_y_in, 2));
    // Mid-tick heading, theta_prev + delta/2 == heading_rad - delta/2. See the
    // longer note on the same line in trackXYOdomWheel() above.
    double polar_angle_rad = local_polar_angle_rad - heading_rad + (delta_heading_rad / 2);

    x_pos += polar_radius_in * cos(polar_angle_rad);
    y_pos += polar_radius_in * sin(polar_angle_rad);

    updateVelocity(delta_local_y_in, delta_heading_rad);

    prev_heading_rad = heading_rad;
    prev_horizontal_pos_deg = horizontal_pos_deg;
    prev_left_deg = left_deg;
    prev_right_deg = right_deg;

    wait(motion_tick_msec, msec);
  }
}

/*
 * trackYOdomWheel
 * Tracks position using only vertical odometry wheel + inertial heading.
 *
 ** ---------------------------------------------------------------------- **
 ** KNOWN BUG, DELIBERATELY NOT FIXED -- X AND Y ARE SWAPPED IN THIS LOOP.  **
 ** ---------------------------------------------------------------------- **
 *
 * The two integration lines below do
 *     x += r * cos(polar_angle);  y += r * sin(polar_angle);
 * where polar_angle is the mid-tick HEADING. Every other tracker in this file,
 * and the frame convention documented at the top of it, require the opposite:
 * a heading of 0 means +Y, so it must be
 *     x += r * sin(polar_angle);  y += r * cos(polar_angle);
 * -- exactly what trackNoOdomWheel() does with the identical polar_angle.
 *
 * As written, this tracker's pose is MIRRORED about the 45 degree line: drive
 * straight ahead on heading 0 and it reports motion along +X instead of +Y.
 *
 * It is dormant today. chassis::startTracking() only selects it when
 * using_vertical_tracker is true AND using_horizontal_tracker is false, and both
 * are currently true, so trackXYOdomWheel() runs instead. Fixing it is a
 * two-character change; it is left alone because nothing exercises it and the
 * change was not authorized. IF YOU EVER SET using_horizontal_tracker = false,
 * fix this first or odometry will be wrong from the first tick.
 */
void trackYOdomWheel() {
  resetChassis();
  // Seed previous values from live sensors so the first loop iteration
  // computes a zero delta instead of a phantom jump from 0.
  double prev_heading_rad = degToRad(getInertialHeading());
  double prev_vertical_pos_deg = vertical_tracker.position(degrees);
  double delta_local_y_in = 0;

  while (true) {
    if (odom_set_pending) {
      // Apply a setPos() request atomically: set heading + pose, then re-seed
      // prev_* from the NEW state so this iteration integrates a zero delta.
      inertial_sensor.setRotation(odom_set_theta, degrees);
      correct_angle = odom_set_theta;
      x_pos = odom_set_x;
      y_pos = odom_set_y;
      prev_heading_rad = degToRad(getInertialHeading());
      prev_vertical_pos_deg = vertical_tracker.position(degrees);
      resetVelocity();
      odom_set_pending = false;
      wait(motion_tick_msec, msec);
      continue;
    }
    applyPendingPoseFix();
    double heading_rad = degToRad(getInertialHeading());
    double vertical_pos_deg = vertical_tracker.position(degrees);
    double delta_heading_rad = heading_rad - prev_heading_rad;
    double delta_vertical_in = (vertical_pos_deg - prev_vertical_pos_deg) * vertical_tracker_diameter * M_PI / 360.0; // vertical tracker delta (inches)

    // Calculate local movement based on heading change
    if (fabs(delta_heading_rad) < odom_heading_epsilon_rad) {
      delta_local_y_in = delta_vertical_in;
    } else {
      double sin_multiplier = 2.0 * sin(delta_heading_rad / 2.0);
      delta_local_y_in = sin_multiplier * ((delta_vertical_in / delta_heading_rad) + vertical_tracker_dist_from_center);
    }

    double polar_angle_rad = prev_heading_rad + delta_heading_rad / 2.0;
    double polar_radius_in = delta_local_y_in;

    // See the KNOWN BUG block above: these two lines have sin and cos the wrong
    // way round relative to every other tracker here. Left as found.
    x_pos += polar_radius_in * cos(polar_angle_rad);
    y_pos += polar_radius_in * sin(polar_angle_rad);

    updateVelocity(delta_local_y_in, delta_heading_rad);

    prev_heading_rad = heading_rad;
    prev_vertical_pos_deg = vertical_pos_deg;

    wait(motion_tick_msec, msec);
  }
}
