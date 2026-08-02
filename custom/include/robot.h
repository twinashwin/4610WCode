/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  robot.h                                                                   */
/*                                                                            */
/*  The three entry points the competition template calls, and nothing else.   */
/*  src/main.cpp includes only this.                                          */
/*                                                                            */
/*  WHERE THINGS LIVE                                                         */
/*    config/devices.h         ports and devices                              */
/*    config/tuning.h          every tunable number                           */
/*    config/types.h           shared enums (Alliance, Routine, PieceColor)    */
/*    subsystems/cascade.h     lift + intake                                   */
/*    subsystems/colorsort.h   game-piece color sorting                        */
/*    subsystems/claw.h        claw grab + claw position                       */
/*    subsystems/chassis.h     driver driving + odometry startup              */
/*    macros.h                 driver button macros                            */
/*    autons.h                 autonomous routines                             */
/*    selector.h               pre-match alliance + routine picker             */
/*    telemetry.h              debug screens and logging                       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __ROBOT_H__
#define __ROBOT_H__

// Called once at power-on, before either competition period. Calibrates the
// inertial, sets up sensors, starts odometry, and puts the selector (or the
// debug screen) on the brain. Must return, or the competition tasks never
// start.
void runPreAutonomous();

// Called when the autonomous period begins. Runs the selected routine.
void runAutonomous();

// Called when the driver control period begins. Never returns.
void runDriver();

#endif // __ROBOT_H__
