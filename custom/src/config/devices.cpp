/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/devices.cpp                                                        */
/*                                                                            */
/*  Constructs every device on the robot. This file is the port map: if you    */
/*  unplug something and move it, this is the only file that has to change    */
/*  (plus the DEVICES tab tables in selector.cpp, which print these ports).    */
/*                                                                            */
/*  EVERY PORT HERE IS REAL as of 2026-11-19 (the robot was re-motored) EXCEPT */
/*  THE IMU, which the user has not placed yet. Free ports: 1, 8 and 21.       */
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

// Four motors: three blue 11 W (ratio6_1) and one 5.5 W half motor,
// half_cascade, declared with the plain `motor` class and the 18:1 gearset the
// constructor wants (same as the claw's). mid_cascade is reversed and the other
// three are not -- half_cascade matches left_cascade on port 18 -- so all four
// raise the cascade on the same command. The names are labels for the ports and
// nothing more -- every command reaches all four together, through liftSpin() /
// liftStop() in subsystems/cascade.cpp.
//
// THEIR ENCODERS ARE THE HEIGHT (there is no winch sensor any more): zeroed
// exactly once, in pre-auton, with the lift down, and read through
// cascade::height() / cascade::heightDeg(), not directly. The reversed flags
// that make all four drive up together also make all four count the same way,
// so a flag that is right for driving is right for the height too.
motor left_cascade = motor(PORT18, ratio6_1, false);
motor mid_cascade = motor(PORT13, ratio6_1, true);
motor right_cascade = motor(PORT20, ratio6_1, true);
motor half_cascade = motor(PORT12, ratio18_1, false);

// ============================================================================
// Claw
// ============================================================================

// The RATCHET CLAW: one 5.5 W motor, declared with the plain `motor` class and
// the 18:1 gearset the constructor wants. spin(fwd) OPENS the claw;
// spin(reverse) CLOSES it, and once it is shut, more reverse runs the rollers.
// If claw::open() closes it instead, flip the reversed flag here, not a
// direction in claw.cpp.
//
// The suffix is on purpose: the bare name `claw` is the subsystem namespace in
// subsystems/claw.h, and a global of the same name will not compile.
motor claw_motor = motor(PORT5, ratio18_1, false);

// The claw lidar, looking into the claw's mouth: a piece inside claw_piece_in
// stops the rollers (subsystems/claw.h).
distance claw_sensor = distance(PORT4);

// ============================================================================
// Toggle sensors
// ============================================================================

// The toggle macro's two optical sensors.
optical toggle_sensor1 = optical(PORT11);
optical toggle_sensor2 = optical(PORT19);

// ============================================================================
// Odometry sensors
// ============================================================================

// PLACEHOLDER PORT: it was on 13, which is a cascade motor since the
// 2026-11-19 re-motor, and the user has not said where it went. Until it has a
// real port, heading -- and so all of odometry and turning -- does not work.
inertial inertial_sensor = inertial(PORT21);

// The odom pods. Odometry wants + for the robot moving forward (vertical) and
// right (horizontal). Measured 2026-11-16 on the brain's own device screen,
// which ignores these flags: the horizontal pod reads NEGATIVE pushed right,
// so it is reversed; the vertical reads positive pushed forward, so it is not.
// Flipping a flag flips the sign of that pod's *_tracker_dist_from_center in
// config/tuning.cpp too -- both were flipped together that day.
rotation horizontal_tracker = rotation(PORT16, true);
rotation vertical_tracker = rotation(PORT17, false);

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
