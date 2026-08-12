/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/trajectory.h                                                         */
/*                                                                            */
/*  Turns a short list of waypoints into a time-parameterized trajectory: a    */
/*  cubic Hermite spline through the points, resampled at even arc length,     */
/*  speed-limited by curvature, then run through a trapezoidal acceleration    */
/*  profile. path::follow() in path/ramsete.h tracks the result.               */
/*                                                                            */
/*  ANGLE CONVENTIONS -- read this before touching anything here.              */
/*                                                                            */
/*  The rest of the project uses a COMPASS convention: heading in degrees,     */
/*  0 = +Y, CLOCKWISE POSITIVE, forward unit vector (sin h, cos h), bearings   */
/*  as atan2(dx, dy). Every published Ramsete derivation assumes the opposite  */
/*  -- a standard MATH frame with 0 = +X, counter-clockwise positive, radians. */
/*                                                                            */
/*  Rather than re-derive Ramsete in compass form (one sign error there gives  */
/*  a controller that is stable turning one way and divergent turning the      */
/*  other -- it passes a straight-line test and then leaves the field on the   */
/*  first curve), everything inside path:: works in the math frame and the     */
/*  conversion happens at the boundary, in the three inline functions below.   */
/*                                                                            */
/*  Since forward directions have to agree, cos(theta) = sin(h) and            */
/*  sin(theta) = cos(h), so theta = 90 - h. That is an involution -- the same  */
/*  formula converts both ways, so there is no wrong direction to apply. Being */
/*  a reflection, it flips the sign of every ANGULAR quantity; POSITIONS are   */
/*  untouched and x_pos / y_pos are used raw throughout.                       */
/*                                                                            */
/*  Curvature likewise needs no conversion: (x, y) = (right, far) is already a */
/*  right-handed pair, so k = (x'y" - y'x")/(x'^2+y'^2)^1.5 computed in the    */
/*  project's own coordinates is already math-frame, CCW-positive curvature.   */
/*  Only the HEADING was ever mirrored.                                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __PATH_TRAJECTORY_H__
#define __PATH_TRAJECTORY_H__

#include <cmath>
#include "utils.h"

namespace path {

// ============================================================================
// Frame conversion
// ============================================================================

// Project compass heading (deg, 0 = +Y, CW+) <-> math frame (rad, 0 = +X, CCW+).
// Both directions, because the map is its own inverse.
inline double compassToMath(double h_deg)  { return degToRad(90.0 - h_deg); }
inline double mathToCompass(double th_rad) { return 90.0 - radToDeg(th_rad); }

// Math-frame angular rate (rad/s, CCW+) -> project convention (deg/s, CW+).
inline double omegaToCompass(double w_rad_s) { return -radToDeg(w_rad_s); }
inline double omegaToMath(double w_deg_s)    { return -degToRad(w_deg_s); }

// Wrap to (-pi, pi]. This belongs on an angular ERROR, never on a pose:
// getInertialHeading() is deliberately unwrapped and wrapping it would break
// every heading PID in the project.
inline double wrapPi(double a) {
  while (a >  M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// ============================================================================
// Types
// ============================================================================

// What a pose controller hands back: the chassis motion it wants right now.
// Shared by both followers (path/ramsete.h and path/ltv.h) so that follow() can
// call either one through the same variable.
struct Command {
  double v;  // in/s, signed body-forward
  double w;  // rad/s, math frame
};

struct Waypoint {
  double x, y;          // in, field coordinates -- same frame as x_pos / y_pos
  double heading_deg;   // PROJECT compass convention, so a waypoint list reads
                        // like every setPos() and turnToAngle() call in
                        // autons.cpp. Converted on the way in.
  double tangent_len;   // in; how hard the spline is pulled along heading_deg
                        // at this point. 0 = choose automatically.
};

// One point on the finished trajectory.
//
// FLOATS, not doubles, and the whole reason is memory: 512 of these is 16 KB of
// .bss as floats and 32 KB as doubles. Nothing here needs the precision --
// odometry underneath is good to maybe 0.1 in, and float carries ~7 significant
// digits on values that never exceed a few hundred. (Contrast tuner::Regression,
// which MUST be double; the note there explains why.)
struct Sample {
  float x, y;    // in
  float theta;   // rad, MATH frame. On a reverse trajectory this is the
                 // direction the robot FACES, i.e. the tangent plus pi.
  float k;       // 1/in, math-frame curvature, CCW positive
  float v;       // in/s, SIGNED along the robot's forward axis (negative while
                 // reversing) -- matches robot_vel_in_s
  float w;       // rad/s, math frame
  float a;       // in/s^2, signed, the rate of change of v
  float t;       // s since the start of the trajectory
};

struct Limits {
  double max_vel;        // in/s
  double max_accel;      // in/s^2
  double max_decel;      // in/s^2, magnitude
  double max_lat_accel;  // in/s^2, the slip cap that sets speed through curves
  double resolution;     // in, arc-length spacing between samples
  double v_start;        // in/s, speed the robot already carries entering this
  double v_end;          // in/s, speed left at the end -- see the warning below
};

struct Trajectory {
  static const int CAP = 512;
  Sample s[CAP];
  int n;            // samples actually filled
  float total_t;    // s
  float total_s;    // in of arc length
  int dir;          // +1 forward, -1 the whole path driven in reverse
  bool ok;          // false means DO NOT FOLLOW THIS
  const char* err;  // why, when ok is false
};

// ============================================================================
// API
// ============================================================================

// THE trajectory buffer. One file-static instance in trajectory.cpp, handed out
// by reference. 16 KB will not survive a VEX thread stack, so this must never
// become a local, and there is only one -- building a second trajectory
// overwrites the first.
Trajectory& buffer();

// Reads path_max_vel / path_max_accel / path_max_decel / path_max_lat_accel /
// path_resolution_in / path_v_end from config/tuning.cpp, with v_start seeded
// from the robot's current measured speed so a chained path picks up where the
// last move left off.
Limits defaultLimits();

// Builds into buffer() and returns it. dir is +1 forward, -1 reverse; it applies
// to the whole path, since a cusp needs two trajectories chained with
// exit = false. Cheap enough (well under 1 ms for a normal path) to call live at
// the point of use -- there is no reason to precompute.
//
// ALWAYS check .ok before following.
Trajectory& build(const Waypoint* wp, int count, const Limits& lim, int dir);

// Interpolated state at time t. `cursor` is an in/out hint carried across ticks
// so this stays O(1) in the follower's loop; seed it to 0. Clamps at both ends.
Sample at(const Trajectory& tr, double t, int& cursor);

// Shortest distance from (px, py) to the path itself, searching +/- `window`
// samples either side of `cursor` -- the GEOMETRIC error, which is what a
// following controller should be scored on. Unsigned.
double crossTrack(const Trajectory& tr, double px, double py, int cursor, int window);

// Dumps the whole trajectory to the console as CSV. Paste it into a spreadsheet
// and plot it: every generation bug is obvious there and invisible on the field.
void print(const Trajectory& tr);

}  // namespace path

#endif  // __PATH_TRAJECTORY_H__
