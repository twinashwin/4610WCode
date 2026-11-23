/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/internal.h                                                         */
/*                                                                            */
/*  Shared internals of the motion library -- the things the files in          */
/*  custom/src/motion/ pass between each other but that no caller outside      */
/*  should touch. The PUBLIC motion API is include/motor-control.h; nothing    */
/*  outside custom/src/motion/ should include this file.                       */
/*                                                                            */
/*  This exists because src/motor-control.cpp used to be one 2,000-line file,  */
/*  so everything below was simply a file-scope static. Splitting the file by  */
/*  concern (chassis-io, odometry, drive, turn, curve, point, stall,           */
/*  wall-reset) made the handful of genuinely shared pieces visible, and this  */
/*  is them.                                                                   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __MOTION_INTERNAL_H__
#define __MOTION_INTERNAL_H__

namespace vex { class distance; }

namespace motion {

// ============================================================================
// Pose-correction handoff  (odometry.cpp <-> wall-reset.cpp)
// ============================================================================

// A wall reset is not a setPos(). It nudges ONE axis and leaves the heading, the
// encoders and the velocity estimate alone, so it must not go through the
// odom_set_pending path -- that one re-seeds the trackers and zeroes the
// velocity, which is exactly the wrong thing to do to a move that is still
// running.
//
// Posted as a DELTA rather than an absolute position on purpose: the reset
// spends a few milliseconds sampling, and anything the odom loop integrates in
// that window is real motion that an absolute write would throw away.
//
// wall-reset.cpp posts these; every tracker in odometry.cpp consumes them once
// per iteration through applyPendingPoseFix().
extern bool pose_fix_pending;
extern double pose_fix_dx, pose_fix_dy;

// The same handoff again for MCL (mcl.cpp). A SEPARATE channel on purpose: the
// wall resets block on pose_fix_pending until the tracker consumes it, and MCL
// posts every few ticks -- sharing one flag would let MCL overwrite a reset's
// delta in the window before the odom loop picks it up. MCL also uses the flag
// as its consumption receipt (it must not post again, and must not count its
// own correction as robot motion, until the previous one has landed).
extern bool mcl_fix_pending;
extern double mcl_fix_dx, mcl_fix_dy;

// ============================================================================
// Shared field model  (field-model.cpp; used by wall-reset.cpp and mcl.cpp)
// ============================================================================

// Result of casting one sensor beam against the four field walls.
struct WallHit {
  int wall;         // 0=N(+Y) 1=E(+X) 2=S(-Y) 3=W(-X); -1 = beam finds no wall
  double t;         // along-beam distance to that wall, inches
  double approach;  // beam dir dot wall outward normal = cos(incidence)
  double along;     // coordinate along the wall where the beam lands
  double nx, ny;    // the hit wall's outward normal (0 if no hit)
};

// "N"/"E"/"S"/"W", indexed by WallHit::wall. For telemetry strings.
extern const char* const wall_names[4];

/*
 * castRayToWall
 * The beam hits the NEAREST wall it is pointed at; that one is the answer or
 * there is no answer. Field frame: heading is CLOCKWISE from +Y, so dir for a
 * beam at heading h is (sin h, cos h). Pure geometry -- no gates, no sensors.
 */
WallHit castRayToWall(double sensor_x, double sensor_y, double dir_x,
                      double dir_y, double half_field_in);

// One wall-facing distance sensor: the device, where it sits on the robot
// (inches from center, X + = right, Y + = front) and which way it points
// relative to the robot's front (degrees, clockwise).
struct WallSensorConfig {
  vex::distance* dev;
  double off_x, off_y;
  double angle_offset_deg;
};

enum { WS_FRONT = 0, WS_RIGHT = 1, WS_BACK = 2, WS_LEFT = 3, WS_COUNT = 4 };

// Returns the sensor table entry for one of the WS_* indices above. Built from
// the live tuning globals on every call, so tuning edits keep working.
WallSensorConfig wallSensorConfig(int which);

// ============================================================================
// Slew and chaining  (drive / curve / point, and path/ramsete.cpp)
// ============================================================================

/*
 * resolveSlew
 * Works out this movement's acceleration limits and whether it needs a minimum
 * output, from the direction it is travelling and whether it settles at the end.
 *
 * A settling move (exit = true) just takes the configured slew rates. A CHAINED
 * move (exit = false) is handing over to the next movement, so whichever end of
 * it does not involve a direction change gets its slew limit removed -- there is
 * nothing to be gentle about if the wheels are not reversing -- and a floor is
 * put under the output so the robot does not stall between two linked moves.
 *
 * - dir: 1 forward, -1 reverse
 * - exit: true settles at the end, false chains
 * Outputs the forward (accelerating) and reverse (decelerating) volt-per-tick
 * caps, and whether scaleToMin() should be applied.
 */
void resolveSlew(int dir, bool exit, double& max_slew_fwd, double& max_slew_rev,
                 bool& min_speed);

/*
 * applySlew
 * Clamp this tick's command so neither side moves more than max_slew_fwd volts
 * up or max_slew_rev volts down from what was last commanded, then record it.
 *
 * Reads and writes the GLOBAL prev_left_output / prev_right_output. That
 * persistence across calls is the whole mechanism behind an exit = false
 * handoff: the next movement picks up from the voltage this one left behind
 * instead of restarting from zero.
 */
void applySlew(double& left_output, double& right_output, double max_slew_fwd,
               double max_slew_rev);

// ============================================================================
// Stop-when handoff  (stop-when.cpp; used by drive, point and path/ramsete.cpp)
// ============================================================================

// Every move that honors stopNextMoveWhen() calls stopWhenBegin() once, beside
// stallReset(), to take the pending condition (and any afterNextMove()
// callback), stopWhenCheck() once per tick, which is true the tick that
// condition fires, and stopWhenEnd() once, after telemetry::motionEnd(), which
// runs the callback. Every exit path past stopWhenBegin() must reach it.
void stopWhenBegin();
bool stopWhenCheck();
void stopWhenEnd();

// ============================================================================
// The live heading graph  (turn.cpp)
// ============================================================================
//
// The brain-screen trace every turning movement draws: a green baseline at the
// target and a red line following the heading. Purely diagnostic.

/*
 * graphBegin
 * Clear the screen and draw the target baseline. Returns the scale factor
 * (pixels per degree) that graphTick() needs.
 */
double graphBegin(double target_angle);

/*
 * graphTick
 * Draw one segment of the heading trace. Deliberately throttled internally to
 * one draw in graph_draw_stride calls: the screen write is the largest single
 * source of loop-period jitter in a turn, and these PIDs take their derivative
 * on a per-tick difference with no dt, so drawing less makes the D term steadier.
 *
 * `index` is the caller's loop counter; it is what the throttle counts.
 */
void graphTick(int index, double prev_heading, double current_heading,
               double scale);

}  // namespace motion

#endif // __MOTION_INTERNAL_H__
