/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.h                                                      */
/*                                                                            */
/*  The cascade lift. Owns left_cascade, right_cascade and the                */
/*  cascade_height_sensor lidar.                                              */
/*                                                                            */
/*  The intake used to be part of this subsystem, because it was ratcheted to  */
/*  the lift and could only be commanded together with it. That ratchet is     */
/*  gone -- see subsystems/intake.h. Nothing in this file touches              */
/*  intake_motor, and nothing here should start to.                            */
/*                                                                            */
/*  HEIGHT CONVENTION: the sensor reads 0 in at the bottom and grows as the    */
/*  lift rises, up to ~40.7 in at the top hard stop, so a height IS a sensor   */
/*  reading. Raising the lift means spin(reverse, ...) on both motors.         */
/*                                                                            */
/*  WHO OWNS THE MOTORS: only one thing may command the cascade motors at a    */
/*  time. There are three claimants:                                          */
/*    - the PID worker started by cascade::start(), running a moveTo/moveBy    */
/*    - cascade::dropToPin(), which drives down until it stalls on the pin     */
/*    - cascade::manualControl(), the driver's L1/L2 loop                      */
/*  Handoff goes through cascade::isPidActive() and cascade::cancelMove():     */
/*  whoever wants the motors cancels the current move first, and the loser     */
/*  abandons without issuing a final motor command. See cascade.cpp.           */
/*                                                                            */
/*  THE BOTTOM LIMIT: the lift hangs from a string on a spool. If the motors   */
/*  keep driving down after the lift is already on the floor, the string pays  */
/*  out its slack and re-wraps the other way around the spool, which hauls the */
/*  lift back UP. None of the three claimants above may drive down past the    */
/*  bottom, so all three go through one internal choke point that enforces a   */
/*  latched bottom limit -- see atBottom() below and driveLift() in            */
/*  cascade.cpp. Never spin the cascade motors directly.                       */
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

// True while the lift is latched at the bottom. Every down command -- manual,
// PID, or dropToPin -- is ignored until the lift is driven back up, which is
// what keeps the string from re-spooling and lifting the cascade again.
//
// The latch is set from the lidar alone: a sustained dropout while descending
// means the claw is sitting on the sensor, i.e. we are on the floor. One
// consequence worth knowing: if the lidar fails outright the latch engages and
// the lift cannot be driven down at all. That is the safe direction to fail --
// driving down blind is exactly what wrecks the spool.
bool atBottom();

// BLOCKING. Drive the lift down at a fixed voltage until the height stops
// changing, i.e. until it lands on the pin, then hold. Aborts without a final
// motor command if something else cancels or supersedes it mid-drop, and stops
// early if it misses the pin and reaches the bottom instead.
void dropToPin(double timeLimitMsec = 1500, double dropVolts = 12);

// ===== Driver control =====

// THREAD. The driver's lift loop:
//   L2 -> cascade up at full volts
//   L1 -> cascade down at full volts, ignored once atBottom() latches
//   neither -> stop, unless a PID move currently owns the motors
// Manual input always wins: pressing either bumper cancels an active PID move.
void manualControl();

// ===== Tuning telemetry =====
//
// Live values for the TuneCascade routine and the debug screen.

double targetHeight();  // in, what the active move is aiming for
double lastOutput();    // V, the most recent PID output

}  // namespace cascade

#endif // __CASCADE_H__
