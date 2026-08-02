/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  telemetry.h                                                               */
/*                                                                            */
/*  Everything that exists purely to tell you what the robot thinks it is      */
/*  doing: the live debug screen, pose printing, and the cascade move watcher  */
/*  used while tuning the lift PID.                                           */
/*                                                                            */
/*  None of this affects how the robot behaves. It is safe to comment any of   */
/*  it out.                                                                   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TELEMETRY_H__
#define __TELEMETRY_H__

namespace telemetry {

// Start the live debug screen as a background thread, if `debug` is true in
// config/tuning.cpp. Returns immediately either way.
//
// This used to block forever, which meant pre-auton never returned and the
// screen kept redrawing straight through autonomous and driver control.
void startDebugScreen();

// Print the current odom pose to the console, as "(x, y, heading)".
void printPos();

// Print the current pose to the controller screen, plus the drive-encoder
// diagnostics used when checking odometry against a tape measure.
void printPosController();

// Watch an active cascade PID move: streams target / height / error / output
// to the brain screen and the console every 50 ms until the move finishes,
// then settles and logs the final error. Blocking; used by the cascade tuning
// routine. `label` tags the console lines so a sequence of moves can be told
// apart.
void watchCascadeMove(const char* label);

// Start streaming EVERYTHING about the lift to the console as CSV, 20 lines a
// second, as a background thread. For diagnosing the sensors rather than the
// gains: it logs both sensors raw, side by side, plus which one the control
// path is actually anchored to and how many times the lidar has dropped out.
//
// Only runs when `debug` is true. Drive the lift up and down on L1/L2 and copy
// the whole capture out of the terminal -- one run over the full travel is
// enough to settle the scale, the trusted band, and any dropout pattern.
void startCascadeLog();

}  // namespace telemetry

#endif // __TELEMETRY_H__
