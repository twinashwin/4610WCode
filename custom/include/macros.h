/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  macros.h                                                                  */
/*                                                                            */
/*  Driver macros: one button, one small canned action. Each is a THREAD that  */
/*  watches its own button and does nothing until pressed, so driver.cpp just  */
/*  spawns them all and forgets about them.                                    */
/*                                                                            */
/*  BUTTON MAP                                                                */
/*    B      flipToggle    turn the toggle mech to our alliance color (on/off) */
/*    X      printPoint    log the current odom pose to the console            */
/*                                                                            */
/*  The rest of the driver controls are their own subsystems, not macros:      */
/*  L1/L2 lift (subsystems/cascade.h), R2 claw (subsystems/claw.h -- each      */
/*  press alternates open and close-and-roll-in), sticks drive                 */
/*  (subsystems/chassis.h).                                                    */
/*                                                                            */
/*  A, Y, R1, Left, Right, Up and Down are unbound.                            */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __MACROS_H__
#define __MACROS_H__

namespace macros {

// THREAD. X button: print the current odom pose to the console. For writing
// down field coordinates while building an auton -- drive the robot where you
// want it, tap X, and copy the numbers out of the terminal.
void printPoint();

// THREAD. B button: the toggle macro. Each press flips the toggle ONCE -- a
// short rumble when it starts. B again while it runs stops it (long rumble).
//
// The flipper is chained to the cascade's winch: one stroke -- out to
// toggle_stroke_deg and back -- flips the toggle once. toggle_stroke_deg is
// negative: the stroke spins the winch past the floor, on purpose
// (cascade::moveToDeg()).
//
// A press drives the winch to absolute 0 (toggle_home_deg) at
// toggle_home_volts, strokes out to toggle_stroke_deg at toggle_stroke_volts,
// comes back to absolute 0 at toggle_home_volts, and is done. The numbers are
// in config/tuning.cpp.
//
// (Until 2026-12-07 two optical sensors watched the toggle and the macro
// stroked until they saw our color. The sensors came off the robot; that
// version is in logs/toggle-opticals-removed-2026-12-07/.)
//
// Every move goes through the cascade's move API, so it never fights the
// driver for the motors: L1 or L2 cancels the move in flight and turns the
// macro off, and so does B. Either way the lift holds where it is. It also
// turns itself off outside enabled driver control.
void flipToggle();

// ===== For the DEBUG tab =====

// What the macro is doing: "OFF", "HOME", "STROKE" or "RETURN".
const char* toggleState();

}  // namespace macros

#endif // __MACROS_H__
