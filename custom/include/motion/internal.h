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
