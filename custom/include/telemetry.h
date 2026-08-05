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

// ----------------------------------------------------------------------------
// Drive motion log
//
// Called by the motion functions in src/motor-control.cpp, not from auton code.
// All three are no-ops unless `motion_log` is true in config/tuning.cpp.
//
// Together they produce, per move, a CSV trace of the control loop and a
// summary line giving how far off the target the robot actually finished --
// split into how far short/past it stopped and how far to the side, which are
// different bugs with different fixes. See the block comment over the
// implementation in telemetry.cpp for what every column means.
// ----------------------------------------------------------------------------

// Print a run banner -- battery, alliance, and every gain the drive uses --
// and restart the move numbering, so a capture says which robot state produced
// it and two runs of the same auton can be read side by side. Call it once at
// the top of an auton.
void startMotionRun(const char* name);

// Drop a labelled marker into the log, with the pose at that instant. Use it
// between phases of an auton: it names the moves that follow, and it records
// the pose going into them, which is what says whether a bad landing was the
// move's fault or the fault of whatever put the robot there.
void motionMark(const char* label);

// Open a capture. `kind` names the motion function. For point moves pass the
// target coordinate, its final angle, and point_target = true; for driveTo /
// turnToAngle pass the scalar target as tx with point_target = false.
void motionBegin(const char* kind, double tx, double ty, double ta,
                 bool point_target, int dir, double max_output,
                 double time_limit_msec);

// One control-loop iteration. `err` and `out` are the main PID's error and its
// unclamped volts; `head_target` is what the heading PID is aiming at (the tick
// subtracts the live heading to get the error); `hout` is its correction, and
// left_v / right_v are the volts actually commanded. Self-throttling to 20 Hz.
void motionTick(double err, double out, double head_target, double hout,
                double left_v, double right_v);

// Close the capture and print the summary. `reason` is which exit fired.
// When `exit` is true this waits 150 ms first so the final pose is read after
// the robot has stopped rolling.
void motionEnd(const char* reason, bool exit);

}  // namespace telemetry

#endif // __TELEMETRY_H__
