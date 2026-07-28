/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/chassis.h                                                   */
/*                                                                            */
/*  Driver-controlled driving, plus starting the odometry tracker.            */
/*                                                                            */
/*  This is only the DRIVER side of the drivetrain. All autonomous motion --   */
/*  driveTo, turnToAngle, moveToPoint, boomerang, swing, setPos and the odom   */
/*  pose itself -- lives in the template library, declared in                  */
/*  include/motor-control.h. Autons call that directly.                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __CHASSIS_H__
#define __CHASSIS_H__

namespace chassis {

// Launch the odometry thread that integrates x_pos/y_pos. Picks the right
// tracker for whichever tracking wheels config/tuning.h says are installed.
//
// Called first from runPreAutonomous() so the pose is live for the whole
// session -- pre-auton, autonomous, and driver control. Only one tracker ever
// runs: repeat calls from runAutonomous()/runDriver() are no-ops, and act as a
// safety net if pre-auton was skipped.
void startTracking();

// Split arcade drive for one 10 ms tick: Axis3 forward/back, Axis1 turn.
// Call this from inside the driver loop.
void arcadeTick();

// THREAD. Curvature-style drive off the left stick, normalized so forward and
// turn together never exceed the larger of the two inputs -- turning at speed
// stays controllable instead of saturating one side.
//
// An alternative to arcadeTick(); see the notes in driver.cpp about which one
// is wired up.
void controlNormalized();

}  // namespace chassis

#endif // __CHASSIS_H__
