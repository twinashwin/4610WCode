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

// THREAD. B button: the toggle macro. Each press turns it on or off -- a short
// rumble on, a long one off.
//
// The flipper is chained to the cascade's winch: one stroke -- out to
// toggle_stroke_deg and back -- flips the toggle once. Away from absolute 0
// the flipper can cover the optical sensors, so the macro only ever looks with
// the winch at 0. toggle_stroke_deg is negative: the stroke spins the winch
// past the floor, on purpose (cascade::moveToDeg()).
//
// On, it first drives the winch to absolute 0 (toggle_home_deg) at
// toggle_home_volts and looks at toggle_sensor1 and toggle_sensor2. While
// neither sees our alliance color (selector::alliance()) and at least one sees
// red, yellow or blue, it strokes -- out to toggle_stroke_deg at
// toggle_stroke_volts, back to absolute 0 at toggle_home_volts -- waits
// toggle_settle_msec, and looks again. Once either sensor sees our color it holds still at 0 until
// the color changes, then strokes again. Neither sensor seeing a color it
// knows (nothing near, or a hue in none of the bands) never starts a stroke.
// The numbers are in config/tuning.cpp.
//
// Every move goes through the cascade's move API, so it never fights the
// driver for the motors: L1 or L2 cancels the move in flight and turns the
// macro off, and so does B. Either way the lift holds where it is. It also
// turns itself off outside enabled driver control.
void flipToggle();

// ===== For the DEBUG tab =====

// What a toggle sensor can classify a hue as. None = nothing near enough to
// the sensor, or a hue that is none of the three.
enum class ToggleColor { None, Red, Yellow, Blue };

// What toggle_sensor1 (`which` = 1) or toggle_sensor2 (2) sees right now.
ToggleColor toggleSeen(int which);

// What the macro is doing: "OFF", "HOME", "WATCH", "UP", "DOWN" or "SETTLE".
const char* toggleState();

}  // namespace macros

#endif // __MACROS_H__
