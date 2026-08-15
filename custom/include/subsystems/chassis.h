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

// Normalized drive for one 10 ms tick, off the left stick. THIS IS THE ONE
// driver.cpp RUNS.
//
// Two things it does that arcadeTick() does not:
//   - applies driver_stick_deadband, so stick drift commands nothing;
//   - normalizes, so forward and turn together never exceed the larger of the
//     two inputs. Straight arcade asks for full + full = 24 V on one side and
//     0 V on the other, the motors clamp that to 12 and 0, and the ratio the
//     driver asked for is gone -- the robot turns far harder than commanded at
//     speed, and only at speed, which is exactly the hard thing to drive around.
void normalizedTick();

// THREAD. normalizedTick() on a loop, for running the drive as its own thread
// instead of from the driver loop. Same behavior either way.
void controlNormalized();

// Split arcade drive for one 10 ms tick: Axis3 forward/back, Axis1 turn.
// No deadband, no normalization -- the alternative to normalizedTick(), kept
// for teams/drivers who prefer the rawer feel. See the notes in driver.cpp.
void arcadeTick();

}  // namespace chassis

#endif // __CHASSIS_H__
