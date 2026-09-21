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
/*  lift rises, in LIDAR INCHES -- what cascade_height_sensor reads, which is  */
/*  the scale every auton height was written against. See WHAT THE SENSOR      */
/*  MEASURES below: it is the second stage's travel, not the claw's height.    */
/*  Raising the lift means spin(reverse, ...) on both motors.                  */
/*                                                                            */
/*  THE SENSOR IS A BOTTOM DETECTOR. The lidar can only see the lift for the   */
/*  first cascade_lidar_max_in (~3") of travel -- above that, where it ended   */
/*  up mounted, it has nothing to range on and reports nothing at all. That is */
/*  NORMAL, not a fault, and nothing in here treats it as one.                 */
/*                                                                            */
/*  So it answers one question: IS THE LIFT ON THE FLOOR. That is the question */
/*  worth answering, because the floor is the one place the lift can hurt      */
/*  itself by carrying on, and the one place the sensor is at its best (0.04"  */
/*  on the ground, tracking smoothly up from there).                           */
/*                                                                            */
/*  EVERYTHING ABOVE THAT IS OPEN LOOP, and moveFor() is how an auton says so: */
/*  drive up or down for a number of milliseconds. A height move up there is a */
/*  timed move with the units hidden -- it can only ever end on its own        */
/*  timeout -- so moveTo() is kept for the bottom few inches, for dropToPin(), */
/*  and for routines that have not been converted yet.                         */
/*                                                                            */
/*  WHAT THE READING IS. This is a TELESCOPIC cascade -- a stationary section  */
/*  and three moving stages -- and the lidar is aimed at the SECOND moving     */
/*  stage, so a reading is that stage's travel rather than the claw's height.  */
/*  Measured: claw ~= 1.5 * lidar + 1.3 (the claw at 38" reads 24.5), the 1.5  */
/*  being the stage ratio. Nothing in the code converts between them;          */
/*  "LIDAR INCHES" everywhere means what the sensor says.                      */
/*                                                                            */
/*  Two things used to carry the height above the sensor's range, and both are */
/*  gone:                                                                      */
/*                                                                            */
/*    THE ENCODERS, with the lidar re-anchoring them wherever it could be      */
/*    trusted -- a fusion, a scale constant, a trust band and four gates       */
/*    deciding whether a reading was of the lift at all. All of it was         */
/*    machinery for manufacturing a signal the sensor could not provide.       */
/*    A timed move meets the same need without claiming to know a height.      */
/*                                                                            */
/*    THE LIMIT SWITCH was the bottom, landed on at full speed, with the       */
/*    debounce, latch, settle window and re-seat creep a landing at speed      */
/*    needs. It existed because the string could pay out its slack at the      */
/*    floor and re-wrap the other way around the spool, hauling the lift back  */
/*    up. The anti-backdrive string prevents that now, so the bottom is a      */
/*    height again -- and near the floor is where the lidar is at its best.    */
/*                                                                            */
/*  WHAT A DEAD SENSOR COSTS. Not much, which is rather the point of a timed   */
/*  move: it does not read the thing. atBottom() simply never fires, so a      */
/*  descent runs for its whole duration and the lift ends up pressed into the  */
/*  floor rather than resting on it -- unpleasant, not destructive, since the  */
/*  anti-backdrive string prevents the re-spooling that used to make it        */
/*  destructive. Raw mode (cascade_raw_mode) is the deliberate override.       */
/*                                                                            */
/*  WHO OWNS THE MOTORS: only one thing may command the cascade motors at a    */
/*  time. There are three claimants:                                          */
/*    - the move worker started by cascade::start(), running a moveTo/moveBy  */
/*    - cascade::dropToPin(), which is itself a move                          */
/*    - cascade::manualControl(), the driver's L1/L2 loop                      */
/*  Handoff goes through cascade::isPidActive() and cascade::cancelMove():     */
/*  whoever wants the motors cancels the current move first, and the loser     */
/*  abandons without issuing a final motor command. See cascade.cpp.           */
/*                                                                            */
/*  THE BOTTOM: every down command -- a move, dropToPin, or the driver's L1 -- */
/*  goes through one internal choke point that refuses it once the lift is on  */
/*  the floor. Never spin the cascade motors directly. See atBottom() below    */
/*  and driveLift() in cascade.cpp.                                            */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __CASCADE_H__
#define __CASCADE_H__

namespace cascade {

// ===== Startup =====

// Spawn the move worker thread. Safe (and a no-op) to call more than once, so
// both autonomous and driver control call it. Nothing moves until a move is
// commanded, but the worker samples the sensor on every tick from the moment it
// starts, so call it early.
//
// There is deliberately no zeroHeight() any more. Nothing is integrated and
// nothing accumulates, so the lift does not have to be resting on the floor at
// power-on and there is no reference for a bad start to corrupt.
void start();

// ===== Reading the lift =====

// Height in LIDAR INCHES, sampled every 10 ms by the worker -- but ONLY
// MEANINGFUL WHILE sensorValid(). The sensor sees the lift for the first
// cascade_lidar_max_in of travel and nothing above that, and this holds its
// last in-band value rather than jumping when the lift leaves. Check
// sensorValid() before acting on it, or use atBottom(), which does.
double height();

// Is the lift inside the sensor's range right now? Equivalently: is it within a
// few inches of the floor. False for most of the travel, BY DESIGN AND NOT BY
// FAULT -- there is nothing up there for the beam to range on.
bool sensorValid();

// The lidar's raw reading in inches, or -1 when the lift is out of its range.
// Diagnostics; atBottom() is what the control path uses.
double lidarInches();

// Average cascade motor current in amps. Diagnostics only; nothing reads it.
double motorAmps();

// ===== Commanding a move =====
//
// Both move calls are NON-BLOCKING: they record a target, wake the worker, and
// return immediately. Poll isPidActive() to wait for one to finish:
//     cascade::moveTo(6);
//     while (cascade::isPidActive()) wait(10, msec);
// A newer command supersedes an older one. Every move ends with stop(hold) so
// the lift holds its height.

// THE ONE TO USE. Drive for a TIME instead of to a height: positive raises,
// negative lowers, and the magnitude is milliseconds.
//
//     cascade::moveFor(2500);      // up,   2.5 seconds, full speed
//     cascade::moveFor(-1200);     // down, 1.2 seconds, or until it lands
//     cascade::moveFor(800, 6);    // up,   0.8 seconds at 6 V (half speed)
//
// speedVolts is in VOLTS, 0 to 12. Leave it off (or pass -1) for full speed,
// which is cascade_move_volts. Worth turning down for a gentle set-down, or for
// a raise that deliberately ends against the hard stop -- 12 V into a stop only
// heats the motors. Remember a slower move covers less ground in the same
// milliseconds: change one or the other, not both at once.
//
// A descent stops early on atBottom(), so down times can be generous --
// over-running one costs nothing, and there is nothing to gain from timing them
// exactly.
//
// WHY IT EXISTS: the sensor only sees the bottom few inches, so above that there
// is no height to aim at and a moveTo() can only end on its timeout. This is
// the same motion with the units admitted, which means the number written in
// the auton is the number that decides what happens.
//
// WHAT IT COSTS: a duration is not a position. The same 2500 ms buys less travel
// on a sagging battery, less with a goal in the claw, and more going down than
// up. Both ENDS stay repeatable -- over-run a descent and the lift sits on the
// floor, over-run a raise and it sits against the hard stop -- so prefer to end
// a cycle at an end, and re-time any mid-travel stop that starts landing wrong
// late in a match.
void moveFor(double msec, double speedVolts = -1);

// Move to an absolute height in inches. Clamped to [0, cascade_max_height_in].
//
// ONLY MEANINGFUL INSIDE THE SENSOR'S RANGE (cascade_lidar_max_in, a few inches
// off the floor). Above it there is no height feedback, so the move runs at full
// volts until timeLimitMsec expires -- a timed move with the time in the wrong
// argument. Use moveFor() there. This is kept for the bottom of the travel, for
// dropToPin(), and for routines not yet converted.
//
// NOT A PID MOVE. While cascade_pid_moves is false (the default) this is
// bang-bang on the lidar: drive at speedVolts toward the target until the height
// is inside cascade_move_tolerance_in, or until the error changes sign, then
// stop(hold). Because it stops dead rather than decelerating, the lift
// overshoots by about one tick of travel (~0.16" at 12 V).
//
//   timeLimitMsec: give up and hold after this long
//   speedVolts:    how hard to drive, in volts. Clamped to 12. Leave it at -1
//                  for cascade_move_volts (full speed). With cascade_pid_moves
//                  set this is the PID's output ceiling instead.
//
// moveTo(0) ends on atBottom() rather than on the arrival band -- the same place
// a moveFor() descent and the driver's L1 stop.
void moveTo(double heightIn, double timeLimitMsec = 3000, double speedVolts = -1);

// Move by a delta in inches, relative to the current height. Positive is up.
// Inherits moveTo()'s range caveat, and then some: the height it measures from
// is only real inside the band.
void moveBy(double deltaIn, double timeLimitMsec = 3000, double speedVolts = -1);

// Abandon the current move WITHOUT touching the motors -- whoever cancels is
// expected to command them next. The worker notices within one 10 ms tick.
void cancelMove();

// True while a move owns the motors. Also true during dropToPin().
bool isPidActive();

// True while the lift is on the floor, as the lidar reads it
// (cascade_bottom_stop_in). Every down command -- manual, a move, or dropToPin
// -- is ignored while it is, and a timed descent ends on it. THAT is what lets
// every down duration be deliberately over-long rather than exact.
//
// It is a live reading with no latch: driving up clears it, and there is
// nothing to reset. OUT OF THE SENSOR'S RANGE IS NOT THE BOTTOM -- the lift is
// out of range for most of its travel, and answering yes there would refuse
// every down command above a few inches.
bool atBottom();

// BLOCKING. Lower the claw onto the pin: an ordinary height move to
// cascade_pin_height_in (config/tuning.h). Pass a height to override it for one
// call. Returns early, without a final motor command, if something cancels or
// supersedes the move.
void dropToPin(double heightIn = -1, double timeLimitMsec = 1500,
               double speedVolts = -1);

// ===== Driver control =====

// THREAD. The driver's lift loop:
//   L2 -> cascade up at full volts, all the way to the top. No software
//         ceiling: a manual raise is never blocked at any height, because
//         driveLift() only ever refuses to go DOWN.
//   L1 -> full volts down until the lift is on the floor. The same motion an
//         auton gets from moveFor(-t) or moveTo(0). Goes dead at the bottom.
//   Y  -> A PRESS, not a hold. One press drives the lift to
//         cascade_seek_height_in (2.5") and STOPS it there; the driver's thumb
//         is off the button for all of it. It stays stopped -- the macro is
//         over on arrival and does not correct afterwards. The bumpers are what
//         move the lift next; pressing Y again while it is still on its way
//         calls it off.
//
//         THE ONE DRIVER CONTROL THAT CLOSES A LOOP ON THE SENSOR, and it only
//         works because that height is inside the few inches the lidar can see.
//         Started from higher up it feels its way down until it finds a
//         reading, capped by cascade_seek_blind_msec so a dead sensor cannot
//         turn that into a descent into the floor.
//
//         It arrives EITHER inside the band OR by stepping past the target --
//         the second is what usually ends it, because a tick of travel can be
//         wider than the band. Without that test the lift hunts around 2.5"
//         instead of stopping on it.
//
//         Once parked the idle branch below holds rather than coasts, so the
//         lift keeps the height the macro left it at. A bumper ends the park.
//   none of them -> stop, unless a move currently owns the motors
// Manual input always wins: a bumper or Y cancels an active move. Both bumpers
// are 12 V and nothing scales them -- the per-move speed on moveTo() is for
// auton moves and never reaches here.
void manualControl();

// ===== Tuning telemetry =====
//
// Live values for the TuneCascade routine and the debug screen.

double targetHeight();  // in, what the active move aims for; -1 = a timed move
double lastOutput();    // V, the most recent output

}  // namespace cascade

#endif // __CASCADE_H__
