/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  macros.h                                                                  */
/*                                                                            */
/*  Driver macros: one button, one small canned action. Each is a THREAD that  */
/*  watches its own button and does nothing until pressed, so driver.cpp just  */
/*  spawns them all and forgets about them.                                    */
/*                                                                            */
/*  BUTTON MAP                                                                */
/*    Left   wingToggle    deploy/retract the horizontal wing                  */
/*    X      printPoint    log the current odom pose to the console            */
/*                                                                            */
/*  The rest of the driver controls are their own subsystems, not macros:      */
/*  R1/Down intake (subsystems/intake.h), L1/L2/Y lift (subsystems/cascade.h,  */
/*  where Y is a press that parks the lift at 2.5"),                           */
/*  R2/B claw (subsystems/claw.h), left stick drive (subsystems/chassis.h).    */
/*                                                                            */
/*  Right and Up are unbound.                                                  */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __MACROS_H__
#define __MACROS_H__

namespace macros {

// THREAD. Left arrow: deploy/retract the horizontal wing on each
// press-and-release.
void wingToggle();

// THREAD. X button: print the current odom pose to the console. For writing
// down field coordinates while building an auton -- drive the robot where you
// want it, tap X, and copy the numbers out of the terminal.
void printPoint();

}  // namespace macros

#endif // __MACROS_H__
