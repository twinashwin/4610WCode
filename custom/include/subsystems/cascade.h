/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/cascade.h                                                      */
/*                                                                            */
/*  The cascade lift. Owns left_cascade and right_cascade.                    */
/*                                                                            */
/*  The intake used to be part of this subsystem, because it was ratcheted to  */
/*  the lift and could only be commanded together with it. That ratchet is     */
/*  gone -- see subsystems/intake.h. Nothing in this file touches              */
/*  intake_motor, and nothing here should start to.                           */
/*                                                                            */
/*  HEIGHT CONVENTION: 0 is the lift resting on the floor and grows as the     */
/*  lift rises, in LIDAR inches -- the scale the auton heights were written    */
/*  against. Raising the lift means spin(reverse, ...) on both motors, so the  */
/*  reported motor position falls as the lift rises.                           */
/*                                                                            */
/*  TWO SENSORS, ONE HEIGHT. Neither is good everywhere:                       */
/*    the LIDAR is absolute, but blind below ~3 in (the claw sits inside its   */
/*    minimum range) and untrustworthy near full extension (the cascade bends  */
/*    under its own weight and the beam wanders off target, which returns      */
/*    plausible WRONG numbers rather than no numbers);                         */
/*    the ENCODERS never go blind, but are relative and drift on any slip.     */
/*  So the encoders carry the height and the lidar re-anchors them whenever    */
/*  its reading is inside cascade_lidar_min_in..cascade_lidar_max_in. Outside  */
/*  that band the lift is dead-reckoned until it comes back into it. See the   */
/*  fusion notes in cascade.cpp for why the height is never switched between   */
/*  sources outright.                                                          */
/*                                                                            */
/*  WHERE ZERO COMES FROM: zeroHeight(), called ONCE from runPreAutonomous(),  */
/*  which means THE LIFT MUST BE RESTING ON THE FLOOR AT POWER-ON -- pre-auton */
/*  happens inside the lidar's bottom blind zone, so the sensor cannot seed it. */
/*  After that the lidar corrects the reference on every pass through its good */
/*  band, so a slipped string is forgiven rather than permanent.               */
/*                                                                            */
/*  WHO OWNS THE MOTORS: only one thing may command the cascade motors at a    */
/*  time. There are three claimants:                                          */
/*    - the PID worker started by cascade::start(), running a moveTo/moveBy    */
/*    - cascade::dropToPin(), which is itself a move                          */
/*    - cascade::manualControl(), the driver's L1/L2 loop                      */
/*  Handoff goes through cascade::isPidActive() and cascade::cancelMove():     */
/*  whoever wants the motors cancels the current move first, and the loser     */
/*  abandons without issuing a final motor command. See cascade.cpp.           */
/*                                                                            */
/*  THE BOTTOM LIMIT: the lift hangs from a string on a winch. If the motors   */
/*  keep driving down after the lift is already on the floor, the string pays  */
/*  out its slack and re-wraps the other way around the spool, which hauls the */
/*  lift back UP. None of the three claimants above may drive down past the    */
/*  bottom, so all three go through one internal choke point that enforces it  */
/*  -- see atBottom() below and driveLift() in cascade.cpp. Never spin the     */
/*  cascade motors directly.                                                   */
/*                                                                            */
/*  THE LIMIT SWITCH IS THE BOTTOM. cascade_bottom closes when the lift lands on it, */
/*  and that is the answer -- a physical measurement no reading, drift or      */
/*  offset can argue with. It replaced a stack of estimates that each failed   */
/*  in a logged run, and it re-establishes the encoder floor on every landing, */
/*  which is what stops the drift accumulating. A descent is therefore not a   */
/*  controlled move at all: full volts down until the switch says stop.        */
/*                                                                            */
/*  Landing at speed means the stop is not instant, so the lift can push past  */
/*  the switch and re-open it. That is handled rather than avoided: the        */
/*  landing latches, and the lift creeps back up until the switch closes       */
/*  again -- see reseating(). Every descent therefore ends on the switch's own */
/*  actuation point, which is the same place every time.                       */
/*                                                                            */
/*  Until cascade_limit_installed is set in config/tuning.h, the older        */
/*  sensor-based bottom still runs -- an unwired switch reads "not pressed"    */
/*  forever, and trusting it early would leave descents unstopped.             */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __CASCADE_H__
#define __CASCADE_H__

namespace cascade {

// ===== Startup =====

// Define the current lift position as height 0. Called once from
// runPreAutonomous(), with the lift resting on the floor. Everything else in
// this subsystem is measured from here, and nothing else calls it -- see
// "WHERE ZERO COMES FROM" above.
void zeroHeight();

// Spawn the PID worker thread. Safe (and a no-op) to call more than once, so
// both autonomous and driver control call it. Nothing moves until a move is
// commanded.
void start();

// ===== Reading the lift =====

// Current lift height in LIDAR INCHES. Fused from both sensors: the encoders
// carry the signal and the lidar re-anchors them whenever its reading is inside
// the trusted band (cascade_lidar_min_in .. cascade_lidar_max_in). Continuous
// and monotonic across the handoff in both directions. Always read the lift
// through this.
double height();

// The raw motor position behind height(), in revolutions, counting up as
// positive. Read it off the debug screen when checking the encoder's direction.
double revolutions();

// True if the lidar is currently returning a usable reading at all. The V5
// distance sensor reports ~9999 mm when it sees nothing, which would look like
// a 390" error to the PID. Note this is NOT the same as "the lidar is being
// trusted" -- see lidarAnchored().
bool sensorValid();

// The lidar's raw reading in inches, or -1 when it has nothing to report.
// Diagnostics only: no control path reads the sensor directly.
double lidarInches();

// True while the height is anchored to the lidar rather than dead-reckoned on
// the encoders -- i.e. the sensor is valid AND inside its trusted band. False
// at the bottom (claw inside the sensor's minimum range), near full extension
// (the cascade bends and the beam wanders off target), and on any dropout.
bool lidarAnchored();

// The debounced bottom limit switch: true while the lift is sitting on it. Reads
// false forever if the switch is not wired, which is exactly why
// cascade_limit_installed exists -- check this before flipping that flag.
bool limitPressed();

// True while the lift is creeping back UP to re-close a limit switch it
// overshot past. A descent lands at speed and cannot stop instantly, so the
// switch can trip and re-open in the same landing; this is the recovery. Brief
// and normal -- expect a flicker of it at the end of most descents.
bool reseating();

// Average cascade motor current in amps. Diagnostics only; nothing reads it.
double motorAmps();

// The encoder position, in revolutions, the bottom limit is measured from.
// zeroHeight() sets it to 0 at pre-auton; after that only the limit switch
// closing moves it, which happens on every landing. Watch it in a log: if the
// lift stops high, this is where the floor thinks it is.
double floorRev();

// DIAGNOSTICS. The offset the lidar has pushed the encoders to, in inches, and
// a running count of lidar dropouts (valid -> invalid edges seen while the
// motors were being commanded). The counter catches dropouts too short to
// appear in a sampled log.
double encoderOffset();
int lidarDropouts();

// Readings thrown out for disagreeing with the encoder by more than the jump
// gate -- i.e. the beam seeing something that is not the lift. Expect this to
// climb steadily whenever the cascade is up past ~11"; that is the gate doing
// its job, not a fault. It climbing while the height is visibly WRONG is a
// fault.
int lidarRejects();

// TUNING ONLY. cascade_in_per_rev as measured live off lidar-visible travel:
// lidar inches travelled divided by motor revolutions turned. Independent of
// the configured constant, so it stays honest while that constant is wrong.
// Reads 0 until a stretch of travel long enough to measure has happened.
double measuredInPerRev();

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

// True while the lift is at the bottom. Every down command -- manual, PID, or
// dropToPin -- is ignored while it is, which is what keeps the string from
// paying out slack, re-wrapping, and hauling the cascade back up.
//
// The limit switch answers it: either closed right now, or closed during this
// descent and since re-opened by an overshoot (still the bottom -- the lift is
// BELOW the switch at that point, and reseating() is bringing it back). Under
// that sits a raw-encoder backstop for a switch that never closes at all, which
// no sensor reading can talk out of firing.
//
// Driving up clears it; there is nothing else to reset.
bool atBottom();

// BLOCKING. Lower the claw onto the pin: an ordinary height move to
// cascade_pin_height_in (config/tuning.h). Pass a height to override it for one
// call. Returns early, without a final motor command, if something cancels or
// supersedes the move.
void dropToPin(double heightIn = -1, double timeLimitMsec = 1500,
               double maxVolts = 12);

// ===== Driver control =====

// THREAD. The driver's lift loop:
//   L2 -> cascade up at full volts, all the way to the top. No software
//         ceiling: a manual raise is never blocked at any height, because
//         driveLift() only ever refuses to go DOWN.
//   L1 -> full volts down until the limit switch closes, then a slow creep back
//         up if the landing overshot past it. Identical to an auton moveTo(0),
//         so "go home" is the same motion either way. Goes dead at the bottom.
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
