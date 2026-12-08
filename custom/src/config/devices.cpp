/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/devices.cpp                                                        */
/*                                                                            */
/*  Constructs every device on the robot. This file is the port map: if you    */
/*  unplug something and move it, this is the only file that has to change    */
/*  (plus the DEVICES tab tables in selector.cpp, which print these ports).    */
/*                                                                            */
/*  EVERY PORT HERE IS REAL (re-motored 2026-11-19; IMU and claw motor placed  */
/*  2026-11-23). 2026-12-03: the lift's 5.5 W half motor came off port 12 and  */
/*  the claw's 5.5 W motor was swapped for a full 11 W one.                    */
/*                                                                            */
/*  Declarations and per-device documentation are in config/devices.h.         */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

using namespace vex;

brain Brain;

// ============================================================================
// Controller
// ============================================================================

controller controller_1 = controller();

// ============================================================================
// Drivetrain
// ============================================================================

// Four-motor drive: two blue (ratio6_1, 600 rpm) cartridges per side, geared
// 36:48 to 450 rpm at the wheel. Every motor is on the same gearing, so each
// group's encoder average is on a true inches scale through wheel_distance_in.
//
// FORWARD IS ONE DIRECTION FOR EVERYTHING: positive voltage drives the robot
// forward on both sides, and driveTo(+), moveToPoint(..., 1, ...), odom
// heading and the driver's stick up all mean that end. Measured 2026-11-16
// (spinning each motor forward on the brain's device screen): left 3 drives the
// robot backward and left 4 forward; right 8 forward and right 10 backward. So
// 3 and 10 are reversed. "left" and "right" are with the front ahead of you.
//
// The two motors on a side mount opposite ways, so each side has one reversed
// and one not. If the robot drives backward but turns correctly, the sides are
// swapped as well as reversed: swap the ports between left and right AND flip
// every flag. Flipping the flags alone would fix forward but reverse the
// turns. If it drives the right way but TURNS backward, swap the ports between
// left and right and keep every flag with its motor.
//
// Turning right is clockwise from above, so driver and auton turn on the same
// command (left +, right -) and are right or wrong together. Fix a driver-only
// direction in chassis.cpp, never here, or the autons change with it.
motor left_chassis1 = motor(PORT2, ratio6_1, true);
motor left_chassis2 = motor(PORT3, ratio6_1, false);

motor right_chassis1 = motor(PORT9, ratio6_1, true);
motor right_chassis2 = motor(PORT10, ratio6_1, false);

motor_group left_chassis = motor_group(left_chassis1, left_chassis2);
motor_group right_chassis = motor_group(right_chassis1, right_chassis2);

// ============================================================================
// Cascade lift
// ============================================================================

// Three blue 11 W motors (ratio6_1). The fourth, a 5.5 W half motor on port
// 12, was taken off on 2026-12-03. The reversed flags make all three raise the
// cascade on the same command. The names are labels for the ports and nothing
// more -- every command reaches all three together, through liftSpin() /
// liftStop() in subsystems/cascade.cpp.
//
// THEIR ENCODERS ARE THE HEIGHT (there is no winch sensor any more): zeroed
// in pre-auton with the lift down, and read through cascade::height() /
// cascade::heightDeg(), not directly. The reversed flags that make all three
// drive up together also make all three count the same way, so a flag that is
// right for driving is right for the height too.
motor left_cascade = motor(PORT18, ratio6_1, false);
motor mid_cascade = motor(PORT13, ratio6_1, true);
motor right_cascade = motor(PORT20, ratio6_1, true);

// ============================================================================
// Claw
// ============================================================================

// The RATCHET CLAW: one full 11 W motor on the green 18:1 cartridge (200 rpm),
// since 2026-12-03. Before that it was a 5.5 W half motor, which is also 200
// rpm, so the speed is the same and the torque about four times as much.
// spin(fwd) OPENS the claw; spin(reverse) CLOSES it, and once it is shut, more
// reverse runs the rollers. If claw::open() closes it instead, flip the
// reversed flag here, not a direction in claw.cpp.
//
// The suffix is on purpose: the bare name `claw` is the subsystem namespace in
// subsystems/claw.h, and a global of the same name will not compile.
motor claw_motor = motor(PORT5, ratio18_1, false);

// ============================================================================
// Odometry sensors
// ============================================================================

inertial inertial_sensor = inertial(PORT1);

// The odom pods. Odometry wants + for the robot moving forward (vertical) and
// right (horizontal). Measured 2026-11-16 on the brain's own device screen,
// which ignores these flags: the horizontal pod reads NEGATIVE pushed right,
// so it is reversed. Flipping a flag flips the sign of that pod's
// *_tracker_dist_from_center in config/tuning.cpp too -- both were flipped
// together that day.
//
// 2026-11-26: the vertical pod moved from 17 (bad port) to 19 and was set
// reversed (the log showed it counting backwards). Its dist_from_center was
// NOT flipped with it -- re-run Tune: Odom to confirm the sign.
rotation horizontal_tracker = rotation(PORT16, true);
rotation vertical_tracker = rotation(PORT21, true);

// The four wall distance sensors feed the library's resetPosition*() and MCL.
// Mounting offsets are in config/tuning.cpp.
distance front_sensor = distance(PORT6);
distance left_sensor = distance(PORT14);
distance right_sensor = distance(PORT7);
distance back_sensor = distance(PORT15);

// ============================================================================
// VEXcode boilerplate
// ============================================================================

bool RemoteControlCodeEnabled = true;

void vexcodeInit(void) {
  // nothing to initialize -- real startup work happens in runPreAutonomous()
  // in pre-auton.cpp
}
