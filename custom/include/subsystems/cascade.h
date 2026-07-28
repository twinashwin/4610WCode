/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.h                                                      */
/*                                                                            */
/*  The cascade lift and the intake that is ratcheted to it. Owns three        */
/*  motors (left_cascade, right_cascade, intake_motor) and the                */
/*  cascade_height_sensor lidar.                                              */
/*                                                                            */
/*  HEIGHT CONVENTION: the sensor reads 0 in at the bottom and grows as the    */
/*  lift rises, up to ~40.7 in at the top hard stop, so a height IS a sensor   */
/*  reading. Raising the lift means spin(reverse, ...) on all three motors.    */
/*                                                                            */
/*  WHO OWNS THE MOTORS: only one thing may command the cascade motors at a    */
/*  time. There are three claimants:                                          */
/*    - the PID worker started by cascade::start(), running a moveTo/moveBy    */
/*    - cascade::dropToPin(), which drives down until it stalls on the pin     */
/*    - cascade::manualControl(), the driver's R1/R2 loop                      */
/*  Handoff goes through cascade::isPidActive() and cascade::cancelMove():     */
/*  whoever wants the motors cancels the current move first, and the loser     */
/*  abandons without issuing a final motor command. See cascade.cpp.           */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __CASCADE_H__
#define __CASCADE_H__

namespace cascade {

// ===== Startup =====

// Spawn the PID worker thread. Safe (and a no-op) to call more than once, so
// both autonomous and driver control call it. Nothing moves until a move is
// commanded.
void start();

// ===== Reading the lift =====

// Current lift height in INCHES, with the sensor's blind spots handled:
//   - no reading while we were last near the bottom -> returns 0, because the
//     claw is sitting on top of the lidar, inside its minimum range
//   - no reading while up high -> returns the last good value, so one bad
//     sample cannot corrupt a PID loop or a relative move
// Always read the lift through this, never cascade_height_sensor directly.
double height();

// True if the lidar is currently returning a usable reading. The V5 distance
// sensor reports ~9999 mm when it sees nothing, which would look like a 390"
// error to the PID.
bool sensorValid();

// ===== Commanding a move =====
//
// Both move calls are NON-BLOCKING: they record a target, wake the worker, and
// return immediately. Poll isPidActive() to wait for one to finish:
//     cascade::moveTo(6);
//     while (cascade::isPidActive()) wait(10, msec);
// A newer command supersedes an older one. Every move ends with stop(hold) so
// the lift holds its height.

// Move to an absolute height in inches. Clamped to [0, MAX_HEIGHT_IN] (see
// cascade.cpp) -- the physical hard stop is a little above it, and stopping
// short keeps the PID from stalling the motors at full volts against the stop.
//   timeLimitMsec: give up and hold after this long
//   maxVolts:      output ceiling
void moveTo(double heightIn, double timeLimitMsec = 3000, double maxVolts = 12);

// Move by a delta in inches, relative to the current height. Positive is up.
void moveBy(double deltaIn, double timeLimitMsec = 3000, double maxVolts = 12);

// Abandon the current move WITHOUT touching the motors -- whoever cancels is
// expected to command them next. The worker notices within one 10 ms tick.
void cancelMove();

// True while a PID move owns the motors. Also true during dropToPin().
bool isPidActive();

// BLOCKING. Drive the lift down at a fixed voltage until the height stops
// changing, i.e. until it lands on the pin, then hold. Aborts without a final
// motor command if something else cancels or supersedes it mid-drop.
void dropToPin(double timeLimitMsec = 1500, double dropVolts = 12);

// BLOCKING. Drive the lift up at a fixed voltage until it reaches targetIn (or
// the time limit runs out), then hold. This is the dumb, fast version of
// moveTo() -- no PID, no settling, just "get above this height", which is what
// the driver macros want before they fire a piston.
//
// Claims the motors for the duration exactly like dropToPin(), so the driver's
// idle-stop cannot strobe against it, and aborts without a final motor command
// if something else takes over mid-raise.
void raiseTo(double targetIn, double timeLimitMsec = 1500, double raiseVolts = 12);

// ===== Driver control =====

// THREAD. The driver's cascade/intake loop:
//   R2 -> cascade up at full volts
//   R1 -> intake / cascade down at the color sorter's current intake power
//   neither -> stop, unless a PID move currently owns the motors
// Manual input always wins: pressing either bumper cancels an active PID move.
// Also handles the R1/L1 in-match color-sort override.
void manualControl();

// True while the driver is holding R1 (intaking). Read by the hood subsystem.
bool isIntaking();

// ===== Tuning telemetry =====
//
// Live values for the TuneCascade routine and the debug screen.

double targetHeight();  // in, what the active move is aiming for
double lastOutput();    // V, the most recent PID output

}  // namespace cascade

#endif // __CASCADE_H__
