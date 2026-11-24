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
/*    config/types.h           shared enums (Alliance, Routine, Follower)     */
/*    subsystems/cascade.h     lift (motor-encoder height, 12 V moves)        */
/*    subsystems/claw.h        roller claw: jaw open/close, rollers in/out    */
/*    subsystems/chassis.h     driver driving + odometry startup              */
/*    macros.h                 driver button macros                            */
/*    autons.h                 autonomous routines                             */
/*    selector.h               pre-match alliance + routine picker             */
/*    telemetry.h              debug screens and logging                       */
/*    path/                    trajectory generation and following             */
/*    tuner/                   on-field characterization and gain search        */
/*                                                                            */
/*  AUTONOMOUS MOTION lives in custom/src/motion/, one file per concern:       */
/*    chassis-io.cpp  motor commands, encoders, output scaling, slew           */
/*    odometry.cpp    the four pose trackers, setPos, chassis velocity         */
/*    drive.cpp       driveTo                                                  */
/*    turn.cpp        turnToAngle, swing, turnToPoint, swingToPoint,           */
/*                    correctHeading                                           */
/*    curve.cpp       curveCircle                                              */
/*    point.cpp       moveToPoint, boomerang                                   */
/*    stall.cpp       the stall watchdog                                       */
/*    wall-reset.cpp  resetPosition* -- pose off a wall (unused since rebuild) */
/*  Its public API is include/motor-control.h; autons call that directly.      */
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
