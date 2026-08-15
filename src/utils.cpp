#include "vex.h"
#include "math.h"
#include "utils.h"

double degToRad(double deg) {
  return (deg * M_PI / 180);
}

double radToDeg(double rad) {
  return (rad * 180 / M_PI);
}

/*
 * Radius of the circle through the robot, tangent to its heading, that passes
 * through (x1, y1). This is the pure-pursuit radius the chassis would have to
 * hold to reach the carrot, and boomerang() turns it into a slip-speed cap.
 *
 * The frame is the odometry one (see motion/odometry.cpp): compass degrees,
 * 0 = +Y, clockwise positive, so forward is (sin h, cos h) and the RIGHT-hand
 * normal is (cos h, -sin h). The signed cross-track offset of the carrot is its
 * projection onto that normal, and R = chord^2 / (2 * cross-track).
 *
 * This used to divide by 2 * delta_y * sin(90 - angle), i.e. 2 * delta_y * cos h
 * -- the cross-track term with the -delta_x * sin h half missing. Two ways that
 * bit. With the carrot dead ahead (delta_x = 0, h = 0) the true radius is
 * infinite and nothing should be clamped, but that form returned d/2, so the cap
 * came out at sqrt(9.8 * d) -- 3.1 V at one inch, throttling the drive exactly
 * when it was closest and going straight. And in the quadrants where the
 * denominator went negative the caller's sqrt() produced NaN, every comparison
 * against it was false, and the clamp silently did nothing -- which is why the
 * behaviour changed with the quadrant of the final angle.
 *
 * Returns a magnitude: the caller clamps |output| symmetrically and has no use
 * for the turn direction. 999 stands in for "straight enough", and is also the
 * ceiling, so the cap cannot come back as an infinity.
 */
double getRadius(double x, double y, double x1, double y1, double angle) {
  double delta_x = x1 - x;
  double delta_y = y1 - y;
  double heading_rad = degToRad(angle);
  double cross_track = delta_x * cos(heading_rad) - delta_y * sin(heading_rad);
  if(fabs(cross_track) < 1e-6) {
    return 999;
  }
  double radius = fabs((delta_x * delta_x + delta_y * delta_y) / (2 * cross_track));
  return radius > 999 ? 999 : radius;
}

float deadband(float input, float width) {
  if (fabs(input) < width) {
    return 0;
  }
  return input;
}