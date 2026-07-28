/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  macros.h                                                                  */
/*                                                                            */
/*  Driver macros: one button press, one canned sequence of lift moves and     */
/*  piston fires. Each one is a THREAD that watches its own button and does    */
/*  nothing until pressed, so driver.cpp just spawns them all and forgets      */
/*  about them.                                                               */
/*                                                                            */
/*  BUTTON MAP                                                                */
/*    Down   flipCup           raise a little, flip the claw over              */
/*    Right  flipPinCup        raise a bit more, flip the claw over            */
/*    B      changeGrabPoint   re-grip a goal higher up, then come back down   */
/*    L2     clawToggle        open/close the claw                             */
/*    Y      toggleToggle      fire/retract the toggle piston                  */
/*    X      printPoint        log the current odom pose to the console        */
/*    (none) cupUp             automatic: keeps a held cup lifted clear        */
/*                                                                            */
/*  R1/R2 are the intake and cascade, handled by cascade::manualControl().     */
/*                                                                            */
/*  All of these give up the lift immediately if the driver grabs it with      */
/*  R1/R2 -- they raise through cascade::raiseTo(), which honors the same      */
/*  ownership handoff as everything else that drives those motors.             */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __MACROS_H__
#define __MACROS_H__

namespace macros {

// THREAD. Down button: raise the lift clear of the cup, then flip the claw
// over to dump it.
void flipCup();

// THREAD. Right button: same as flipCup, but raises higher first -- for a cup
// sitting on a pin, which needs more clearance before it can rotate.
void flipPinCup();

// THREAD. B button: change where the claw is gripping a goal. Opens the claw,
// raises to a higher grip point, closes on it, then lowers back down.
void changeGrabPoint();

// THREAD. Automatic, no button. When the claw is closed on a cup and nothing
// else is driving the lift, keeps the cup lifted clear of the floor so it does
// not drag while the robot drives.
void cupUp();

// THREAD. Y button: toggle the toggle piston on each press-and-release.
void toggleToggle();

// THREAD. L2 button: toggle the claw open/closed on each press-and-release.
void clawToggle();

// THREAD. X button: print the current odom pose to the console. For writing
// down field coordinates while building an auton -- drive the robot where you
// want it, tap X, and copy the numbers out of the terminal.
void printPoint();

}  // namespace macros

#endif // __MACROS_H__
