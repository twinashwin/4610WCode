/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/field-model.cpp                                                    */
/*                                                                            */
/*  The field as the distance sensors see it: four axis-aligned walls at      */
/*  +/- field_half_size, and the table of which sensor sits where on the      */
/*  robot. Extracted from wall-reset.cpp so the wall resets and MCL (mcl.cpp) */
/*  ray-cast against the SAME geometry -- a fix to one is a fix to both.      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motion/internal.h"

namespace motion {

const char* const wall_names[4] = {"N", "E", "S", "W"};

// Walls in order N(+Y), E(+X), S(-Y), W(-X), each by its OUTWARD normal.
static const double wall_nx[4] = {0, 1, 0, -1};
static const double wall_ny[4] = {1, 0, -1, 0};

WallHit castRayToWall(double sensor_x, double sensor_y, double dir_x,
                      double dir_y, double half_field_in) {
  WallHit hit;
  hit.wall = -1;
  hit.t = 0;
  hit.approach = 0;
  hit.along = 0;
  hit.nx = 0;
  hit.ny = 0;

  for (int w = 0; w < 4; w++) {
    double approach = dir_x * wall_nx[w] + dir_y * wall_ny[w];  // = cos(incidence)
    if (approach <= 1e-6) continue;                             // pointing away
    double gap = half_field_in - (sensor_x * wall_nx[w] + sensor_y * wall_ny[w]);
    if (gap <= 0) continue;                                     // already past it
    double t = gap / approach;
    if (hit.wall >= 0 && t >= hit.t) continue;                  // a nearer wall wins
    hit.wall = w;
    hit.t = t;
    hit.approach = approach;
  }

  if (hit.wall >= 0) {
    // Where along the wall the beam lands. At an angle this walks a long way
    // sideways; the corner checks in the callers read it.
    hit.along = (wall_nx[hit.wall] != 0) ? (sensor_y + hit.t * dir_y)
                                         : (sensor_x + hit.t * dir_x);
    hit.nx = wall_nx[hit.wall];
    hit.ny = wall_ny[hit.wall];
  }
  return hit;
}

WallSensorConfig wallSensorConfig(int which) {
  WallSensorConfig c;
  switch (which) {
    case WS_FRONT:
      c.dev = &front_sensor;
      c.off_x = front_sensor_offsetX;
      c.off_y = front_sensor_offsetY;
      c.angle_offset_deg = 0.0;
      break;
    case WS_RIGHT:
      c.dev = &right_sensor;
      c.off_x = right_sensor_offsetX;
      c.off_y = right_sensor_offsetY;
      c.angle_offset_deg = 90.0;
      break;
    case WS_BACK:
      c.dev = &back_sensor;
      c.off_x = back_sensor_offsetX;
      c.off_y = back_sensor_offsetY;
      c.angle_offset_deg = 180.0;
      break;
    default:  // WS_LEFT
      c.dev = &left_sensor;
      c.off_x = left_sensor_offsetX;
      c.off_y = left_sensor_offsetY;
      c.angle_offset_deg = 270.0;
      break;
  }
  return c;
}

}  // namespace motion
