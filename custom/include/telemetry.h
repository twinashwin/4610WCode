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
// Called by the motion functions in custom/src/motion/, not from auton code.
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

// ----------------------------------------------------------------------------
// Per-move scoring
//
// Accumulated from the SAME motionBegin/Tick/End hooks above, but -- unlike the
// CSV log -- on every tick and whether or not `motion_log` is on. The log is a
// thing you read; this is a thing a program reads, and tuner/pidtune.cpp is
// what reads it.
//
// Deliberately built on the existing hooks rather than on new instrumentation
// inside the motion functions: every motion primitive already reports its
// primary PID error here once per control tick, which is exactly and only what
// scoring a response needs. Nothing in custom/src/motion/ knows this exists.
//
// The cost when motion_log is off is one multiply-add per tick.
// ----------------------------------------------------------------------------

struct MoveStats {
  // THE score. Integral of time * |error| over the move, in error-units*s^2
  // (inch-seconds^2 for a drive, degree-seconds^2 for a turn).
  //
  // Time-weighted on purpose: error in the first instants is nearly free --
  // the robot cannot teleport -- while error that lingers is charged more the
  // longer it lasts. That single number therefore prefers a response that gets
  // there quickly AND stays there, and it punishes oscillation without needing
  // a separate overshoot term or any weighting to argue about.
  double itae;

  // Untimed integral of |error|, same units * s. Reported alongside because the
  // ratio itae/iae is roughly "when, on average, the error happened" -- a way
  // to see whether a config lost early (slow start) or late (poor settling).
  double iae;

  // The same ITAE for the HEADING channel, degree-seconds^2, from the heading
  // error the move reports alongside its primary one.
  //
  // Every drive carries two loops -- the distance PID and the heading PID that
  // keeps it straight -- and they are tuned against different things. Scoring
  // this separately is what lets tunePidHeading() grade the steering of a
  // straight drive without the distance loop's error drowning it out.
  //
  // Meaningless for turnToAngle(), where the heading IS the primary error.
  double itae_heading;

  double peak_overshoot;  // furthest PAST the target, in error units. 0 = none.
  double settle_msec;     // first time |error| entered and STAYED inside the
                          // settle band; -1 if it never did
  double final_err;       // |error| on the last tick of the move
  double final_err_heading;  // |heading error| on the last tick, degrees
  double elapsed_msec;
  int ticks;
  const char* reason;     // which exit fired
  bool valid;             // a move actually ran and closed
};

// Stats for the most recently completed move. Valid until the next motionBegin.
const MoveStats& lastMove();

// The band |error| must stay inside to count as settled, in the error's own
// units. The tuner sets this per trial -- inches for a drive, degrees for a
// turn -- because it is the only caller that knows which is running.
void setSettleBand(double band);

}  // namespace telemetry

#endif // __TELEMETRY_H__
